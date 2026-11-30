#include "realtime_pgm_node.hpp"

#include <cmath>
#include <mutex>
#include <string>
#include <vector>

namespace nav
{
// 点云回调薄壳: 主流水线在 tasks/cloud_pipeline.cpp (CloudPipeline)
void RealtimePgmNode::cloudCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (cloud_pipeline_) {
    cloud_pipeline_->cloudCallback(msg);
  }
}

void RealtimePgmNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto & q = msg->pose.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    // 位姿跳变检测 (LIO 发散/重定位): 两帧里程计之间位移或偏航突变往往是
    //   "点云突然全是障碍"的根因 —— 位姿一跳, 整帧 map 系点云被搬到错误位置。
    //   检出跳变后开启"拒绝窗口" pose_jump_until_: 窗口内的点云帧被 cloudCallback
    //   整体丢弃, 防止错位点云在历史缓冲里投票形成假障碍 (只丢帧, 不清历史)。
    {
      const double new_x = msg->pose.pose.position.x;
      const double new_y = msg->pose.pose.position.y;

      if (state_.debug_prev_odom_valid_) {
        const double jump = std::hypot(
          new_x - state_.debug_prev_odom_x_, new_y - state_.debug_prev_odom_y_);

        double dyaw = yaw - state_.debug_prev_odom_yaw_;

        while (dyaw > M_PI) {
          dyaw -= 2.0 * M_PI;
        }
        while (dyaw < -M_PI) {
          dyaw += 2.0 * M_PI;
        }

        if (jump > state_.debug_odom_jump_m_ ||
          std::fabs(dyaw) > state_.debug_odom_jump_yaw_)
        {
          if (state_.pose_jump_reject_sec_ > 0.0) {
            const double stamp_sec =
              static_cast<double>(msg->header.stamp.sec) +
              static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
            state_.pose_jump_until_sec_ = stamp_sec + state_.pose_jump_reject_sec_;
            state_.pose_jump_has_until_ = true;
            RCLCPP_WARN(
              get_logger(),
              "里程计位姿跳变: 位移=%.2f m, 偏航=%.1f deg, "
              "从 (%.2f, %.2f, %.1f deg) 到 (%.2f, %.2f, %.1f deg) "
              "(疑似 LIO 发散/重定位) —— 丢弃其后 %.2f s 内的点云帧",
              jump, dyaw * 180.0 / M_PI,
              state_.debug_prev_odom_x_, state_.debug_prev_odom_y_,
              state_.debug_prev_odom_yaw_ * 180.0 / M_PI,
              new_x, new_y, yaw * 180.0 / M_PI,
              state_.pose_jump_reject_sec_);
          } else {
            RCLCPP_WARN(
              get_logger(),
              "里程计位姿跳变: 位移=%.2f m, 偏航=%.1f deg, "
              "从 (%.2f, %.2f, %.1f deg) 到 (%.2f, %.2f, %.1f deg) "
              "(疑似 LIO 发散/重定位, 可能引发假障碍; 丢弃保护已关闭)",
              jump, dyaw * 180.0 / M_PI,
              state_.debug_prev_odom_x_, state_.debug_prev_odom_y_,
              state_.debug_prev_odom_yaw_ * 180.0 / M_PI,
              new_x, new_y, yaw * 180.0 / M_PI);
          }
        }
      }

      state_.debug_prev_odom_x_ = new_x;
      state_.debug_prev_odom_y_ = new_y;
      state_.debug_prev_odom_yaw_ = yaw;
      state_.debug_prev_odom_valid_ = true;
    }

    // 位姿修正 (map->odom): 把里程计位姿变换到 map 系。
    //   统一走 SE(3) 矩阵复合: 本节点自带的 2D 栅格配准只给 (x, y, yaw),
    //   但修正量为恒等时结果与"直接用里程计"完全一致。
    const PoseCorrection correction = pose_corrector_->getPoseCorrection();
    double corrected_x = msg->pose.pose.position.x;
    double corrected_y = msg->pose.pose.position.y;
    double corrected_yaw = yaw;
    if (correction.valid) {
      const double px = msg->pose.pose.position.x;
      const double py = msg->pose.pose.position.y;
      const double pz = msg->pose.pose.position.z;
      corrected_x =
        correction.r[0] * px + correction.r[1] * py + correction.r[2] * pz +
        correction.t[0];
      corrected_y =
        correction.r[3] * px + correction.r[4] * py + correction.r[5] * pz +
        correction.t[1];

      // 偏航须按 "修正量 * 里程计姿态" 复合后取: 直接相加仅在纯 z 旋转下成立,
      // 而 3D 配准的修正量一般含有 roll/pitch。
      double r_odom[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      quaternionToMatrix(
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w, r_odom);
      double r_map[9];
      multiplyMatrix(correction.r, r_odom, r_map);
      corrected_yaw = yawFromMatrix(r_map);
    }

    std::lock_guard<std::mutex> lock(state_.motion_mutex_);
    state_.odom_x_ = corrected_x;
    state_.odom_y_ = corrected_y;
    state_.odom_yaw_ = corrected_yaw;
    state_.odom_received_ = true;
    state_.odom_stamp_ = msg->header.stamp;
    // 职责: 订阅 /Odometry: 解 yaw -> 位姿跳变检测并开启"拒绝窗口" -> 施加 map->odom 修正 -> 写车体位姿
  }
void RealtimePgmNode::planCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    std::vector<Point> plan;
    plan.reserve(msg->poses.size());

    for (const auto & pose : msg->poses) {
      plan.push_back(
        Point{
          static_cast<float>(pose.pose.position.x),
          static_cast<float>(pose.pose.position.y),
          0.0F});
    }

    if (plan.empty()) {
      return;
    }

    std::lock_guard<std::mutex> lock(state_.motion_mutex_);
    state_.motion_plan_ = std::move(plan);
    state_.motion_plan_received_ = true;
    state_.motion_plan_stamp_ = msg->header.stamp;
    // 本机到达时刻: 用于"路径新鲜度"监督 (见 motionTimerCallback 的
    // state_.motion_plan_timeout_)。用本机时钟而非 header.stamp, 避免依赖 Nav2 侧的时间基准。
    state_.motion_plan_recv_time_ = now();
    // 职责: 缓存 Nav2 全局路径点 + 本机接收时刻 (新鲜度监督)
  }
void RealtimePgmNode::localPlanCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    std::vector<Point> plan;
    plan.reserve(msg->poses.size());

    for (const auto & pose : msg->poses) {
      plan.push_back(
        Point{
          static_cast<float>(pose.pose.position.x),
          static_cast<float>(pose.pose.position.y),
          static_cast<float>(pose.pose.position.z)});
    }

    if (plan.size() < 2) {
      return;
    }

    std::lock_guard<std::mutex> lock(state_.motion_mutex_);
    state_.local_plan_ = std::move(plan);
    state_.local_plan_received_ = true;
    // 到达时间用本机时钟: /local_plan 的 header.stamp 可能为 0, 不可用于超时判断
    state_.local_plan_stamp_ = now();
    // 职责: 缓存局部路径(少于 2 点丢弃), 接收时刻用本机时钟
  }
void RealtimePgmNode::goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(state_.motion_mutex_);
    state_.goal_x_ = static_cast<float>(msg->pose.position.x);
    state_.goal_y_ = static_cast<float>(msg->pose.position.y);
    state_.goal_received_ = true;
    state_.goal_recv_time_ = now();
    // 新目标点: 清零"到达后位置校验"重试计数
    state_.motion_goal_check_retry_ = 0;
    state_.motion_goal_check_replan_ = false;
    // 职责: 存网页 A* 终点 (x,y), 清零到达校验重试计数
  }
// ==================== 代价图周期性自动清理 ====================
// obstacle_layer 是累积栅格: 旧标记只能被 raytrace 清除射线擦掉, 而 Nav2 的射线是
//   "传感器原点 -> 每个点"的直线, 打到障碍就停 -> 障碍背后的径向阴影里没有任何
//   射线经过, 那些格子就永久残留成网页上的长条红区; 而且 clear_entirely 清完之后
//   层内标记/当前观测会在下一帧(10 Hz)把红区贴回来, 于是看起来"刷新清不掉"。
// 兜底: 车静止且未导航时, 每 costmap_auto_clear_period_ 秒整体清一次局部+全局代价
//   地图, 让残留最多存活一个周期; 行驶中绝不触发, 避免打断 local_costmap 的避障
//   连续性。参数: costmap_auto_clear_enabled / _period / _move_eps。
//
// 可选模式 costmap_auto_clear_while_moving (默认关):
//   不再看"是否静止/是否导航", 每 period 秒整清一次。整清后下一帧只会重贴
//   "当前观测点 + 基准格"; 被障碍挡住的阴影格既没有观测、冻结基准里也没有它们,
//   于是变回空闲(cost 0/透明), 不会残留成长条红区。
void RealtimePgmNode::costmapAutoClearTick()
{
  if (!state_.costmap_auto_clear_enabled_ || !nav2_client_) {
    return;
  }

  const rclcpp::Time now = get_clock()->now();

  // ---- 可选: 行驶中也周期整清 ----
  //   与下方"静止兜底"是两套独立触发; 打开本开关后下方静止逻辑不再参与。
  //   清空瞬间代价图会短暂没有致命格, 但底盘运动帧由本节点自行计算
  //   (不依赖 Nav2 controller 的 cmd_vel), 影响主要在 Nav2 规划与网页显示。
  if (state_.costmap_auto_clear_while_moving_) {
    if (auto_clear_moving_last_.nanoseconds() == 0) {
      auto_clear_moving_last_ = now;   // 首次只记起点, 下个周期才清
      return;
    }

    if ((now - auto_clear_moving_last_).seconds() <
      state_.costmap_auto_clear_period_)
    {
      return;
    }

    nav2_client_->clearCostmaps();
    auto_clear_moving_last_ = now;

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000,
      "周期整清代价地图(行驶中模式, %.1f s/次): 清除障碍背后阴影残留红区",
      state_.costmap_auto_clear_period_);
    return;
  }

  bool navigating = false;
  bool odom_ok = false;
  double x = 0.0;
  double y = 0.0;

  {
    std::lock_guard<std::mutex> lock(state_.motion_mutex_);
    odom_ok = state_.odom_received_;
    x = state_.odom_x_;
    y = state_.odom_y_;
    // 导航中: 正在下发运动帧 / 仍有目标点 / Nav2 全局路径仍在刷新
    const bool plan_fresh = state_.motion_plan_received_ &&
      (now - state_.motion_plan_recv_time_).seconds() <
      state_.motion_plan_timeout_ * 2.0;
    navigating = state_.motion_active_ || state_.goal_received_ || plan_fresh;
  }

  if (!odom_ok || navigating) {
    auto_clear_pose_valid_ = false;   // 退出静止态, 下次静止重新开始计时
    return;
  }

  if (!auto_clear_pose_valid_) {
    auto_clear_pose_valid_ = true;
    auto_clear_last_x_ = x;
    auto_clear_last_y_ = y;
    auto_clear_idle_since_ = now;
    return;
  }

  // 位移超过阈值 -> 仍在移动或被推动, 重置静止计时
  if (std::hypot(x - auto_clear_last_x_, y - auto_clear_last_y_) >
    state_.costmap_auto_clear_move_eps_)
  {
    auto_clear_last_x_ = x;
    auto_clear_last_y_ = y;
    auto_clear_idle_since_ = now;
    return;
  }

  if ((now - auto_clear_idle_since_).seconds() <
    state_.costmap_auto_clear_period_)
  {
    return;
  }

  nav2_client_->clearCostmaps();
  auto_clear_idle_since_ = now;

  RCLCPP_INFO(
    get_logger(),
    "车已静止 %.1f s 且未导航: 自动清空代价地图 "
    "(清除 obstacle_layer 阴影残留红区)",
    state_.costmap_auto_clear_period_);
}

void RealtimePgmNode::renderTimerCallback()
  {
    const bool reset_history = state_.history_reset_requested_.exchange(false);
    const bool dynamic_enabled = state_.dynamic_obstacle_enabled_.load();
    const bool export_requested = state_.export_map_requested_.exchange(false);
    const bool import_requested = state_.import_map_requested_.exchange(false);

    std::vector<Point> cloud_copy;
    std::vector<Point> dynamic_copy;
    std::deque<TimedCloud> history_copy;
    Config config_copy;

    // 刷新历史累计图: 清空本节点历史缓冲 + 同步整张清空 Nav2 红区, 之后随新
    //   历史图从零重建。放在最前面 (早于 state_.received_cloud_ 检查): 清空红区不应
    //   依赖"当前是否收到点云"。异步服务调用, 不持任何互斥量。
    if (reset_history) {
      {
        std::lock_guard<std::mutex> lock(state_.cloud_mutex_);
        state_.history_.clear();
      }
      // 导入的成品图也必须一起丢弃: mergeImportedMap 每帧都把导入图的占据格
      //   叠到历史图上(仅覆盖未知格), 而它与 history_ 是两套数据。只清 history_
      //   而不清 imported_map_*, 表现就是"点了刷新累计图, 旧地图轮廓还在"。
      {
        std::lock_guard<std::mutex> lock(state_.imported_map_mutex_);
        state_.imported_map_pixels_.clear();
        state_.imported_map_width_ = 0;
        state_.imported_map_height_ = 0;
        state_.imported_map_valid_ = false;
      }
      RCLCPP_INFO(
        get_logger(),
        "历史累计图已清空 (含之前导入的成品图), 开始重新累积");
      if (nav2_client_) {
        nav2_client_->clearCostmaps();
      }
      // 立即发布一张空白历史图: 修复"点刷新累计图却看不到变化"。
      //   下面若 state_.received_cloud_ 为 false 会直接 return(点云中断/雷达未起),
      //   那样历史图一帧都不会重渲染, 网页只能继续显示上一张旧图 -> 看起来像残留。
      {
        std::lock_guard<std::mutex> lock(state_.config_mutex_);
        map_renderer_->renderHistoryPgm({}, state_.config_);
      }
    }

    // 导入 -> 导出 必须严格排在"清空"之后, 且导入早于导出:
    //   网页"导入rmul地图并锁定"会在同一渲染周期内连续置位 clear/import/export
    //   三个请求。若先导出(或导出与导入同周期但顺序在前), 导出的是清空后的空
    //   队列 -> prior_map/map_clouds.bin 只有 12 字节(0 帧), 3D 侧报
    //   "先验地图帧数异常: 0" 并退回旧图; 若清空排在导入之后, 则会把刚导入的
    //   点云再次清掉 (表现为"导入成功但地图是空的")。
    if (import_requested) {
      map_io_->importHistoryMap();

      // 导入后立即重渲染一次 (不依赖 received_cloud_): 否则雷达未起/点云中断时
      //   网页仍显示导入前的空白图, 看不到导入的墙。
      std::deque<TimedCloud> imported_history;
      {
        std::lock_guard<std::mutex> lock(state_.cloud_mutex_);
        imported_history = state_.history_;
      }
      {
        std::lock_guard<std::mutex> lock(state_.config_mutex_);
        map_renderer_->renderHistoryPgm(imported_history, state_.config_);
      }
    }

    if (export_requested) {
      map_io_->exportHistoryMap();
    }

    {
      std::lock_guard<std::mutex> lock(state_.cloud_mutex_);
      if (!state_.received_cloud_) {
        return;
      }
      cloud_copy = state_.latest_cloud_;
      cloud_pipeline_->pruneHistory(get_clock()->now());
      history_copy = state_.history_;
      dynamic_copy = state_.latest_dynamic_obstacles_;
    }

    {
      std::lock_guard<std::mutex> lock(state_.config_mutex_);
      config_copy = state_.config_;
      state_.config_changed_ = false;
    }

    map_renderer_->renderPgm(cloud_copy, config_copy);
    map_renderer_->renderHistoryPgm(history_copy, config_copy);

    // 动态障碍栅格图 (仅网页绿色层显示): 仅在锁定时发布; 解锁后发一张空图让
    // 网页绿色层立即消失。注意: 供 Nav2 避障用的动态障碍点云不在这里发 ——
    // 它已在 cloudCallback 里即时发布 (见 publishDynamicObstacleCloud), 以
    // 保证红色代价区域实时跟随绿色障碍的出现与消失。
    if (dynamic_enabled || state_.dynamic_image_published_) {
      map_renderer_->renderDynamicObstaclePgm(dynamic_copy, config_copy);
      state_.dynamic_image_published_ = dynamic_enabled;
    }
    // 职责: 渲染定时器: 消费 导出/导入/清史 请求 -> 快照点云与配置 -> 分派 renderPgm / renderHistoryPgm / renderDynamicObstaclePgm
  }
void RealtimePgmNode::motionTimerCallback()
  {
    // 网页按钮请求: 一次触发, 在这里消费
    const bool start_requested = state_.motion_start_requested_.exchange(false);
    const bool stop_requested = state_.motion_stop_requested_.exchange(false);

    if (start_requested && !stop_requested) {
      motion_controller_->startMotion();
    } else if (stop_requested) {
      motion_controller_->stopMotion("");
    }

    // ---- 运动状态回显 (5 Hz 节流) ----
    // 把"是否在运动 / 是否处于等待兜底态 / 拒绝原因"以 JSON 发给网页,
    // 让"点了开始运动却不动"的原因直接显示在页面上, 不必翻终端 WARN。
    if (motion_status_publisher_ &&
      motion_status_publisher_->get_subscription_count() > 0)
    {
      static rclcpp::Time last_status_pub(0, 0, RCL_ROS_TIME);
      const rclcpp::Time status_now = get_clock()->now();

      if ((status_now - last_status_pub).seconds() >= 0.2) {
        last_status_pub = status_now;

        bool m_active = false;
        bool m_waiting = false;

        {
          std::lock_guard<std::mutex> lock(state_.motion_mutex_);
          m_active = state_.motion_active_;
          m_waiting = state_.motion_waiting_;
        }

        std_msgs::msg::String status_msg;
        status_msg.data = "{\"active\":";
        status_msg.data += m_active ? "true" : "false";
        status_msg.data += ",\"waiting\":";
        status_msg.data += m_waiting ? "true" : "false";
        status_msg.data += ",\"status\":\"";
        status_msg.data += state_.motionStatusSnapshot();
        status_msg.data += "\"}";
        motion_status_publisher_->publish(status_msg);
      }
    }

    // -------- 追击模式优先接管 (与占点/导航互斥) --------
    //   网页"选择追击目标"并点图后 chase_enabled 为 true, 此处每帧:
    //     1) 取最新位姿与合并占据栅格 (与导航/A* 同源);
    //     2) 重新定位目标障碍簇 (搜索半径内找不到则停车等待重新出现);
    //     3) 维持约 chase_radius 的环形跟随; 连线被挡则用 A* 绕行。
    //   全程受硬性间距 (state_.astar_inflate_radius_) 约束, 保证不碰撞。
    {
      bool chase_on = false;

      {
        std::lock_guard<std::mutex> lock(state_.chase_mutex_);
        chase_on = state_.chase_enabled_;
      }

      if (chase_on) {
        bool ch_odom_ok = false;
        double ch_x = 0.0;
        double ch_y = 0.0;
        double ch_yaw = 0.0;

        {
          std::lock_guard<std::mutex> lock(state_.motion_mutex_);
          ch_odom_ok = state_.odom_received_;
          ch_x = state_.odom_x_;
          ch_y = state_.odom_y_;
          ch_yaw = state_.odom_yaw_;
        }

        if (!ch_odom_ok) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "追击模式: 未收到里程计 (/Odometry), 停车等待");
          motion_pub_->publishMotionFrame(false, 0.0, 0.0);
          return;
        }

        Config ch_config;
        int ch_width = 0;
        int ch_height = 0;

        {
          std::lock_guard<std::mutex> lock(state_.config_mutex_);
          ch_config = state_.config_;
        }

        if (!computeMapSize(ch_config, ch_width, ch_height)) {
          motion_pub_->publishMotionFrame(false, 0.0, 0.0);
          return;
        }

        double ch_vx = 0.0;
        double ch_vy = 0.0;
        chase_task_->computeChaseCommand(
          ch_config, ch_width, ch_height, ch_x, ch_y, ch_yaw, ch_vx, ch_vy);

        const bool moving = std::hypot(ch_vx, ch_vy) > 1e-3;
        motion_pub_->publishMotionFrame(moving, ch_vx, ch_vy);
        return;
      }
    }

    // -------- 占点模式优先接管 (与导航跟随互斥) --------
    //   网页"选择占点位置"并点图后 hold_point_enabled 为 true, 此处每帧:
    //     1) 取最新位姿与合并占据栅格 (与导航/A* 同源);
    //     2) 仲裁出"预测行进路线最短"的威胁障碍;
    //     3) 算出阻挡站位点并低速机动过去; 无威胁时回占点中心驻守。
    //   全程受硬性间距 (state_.astar_inflate_radius_) 约束, 保证不碰撞。
    //   占点开启时完全接管运动指令, 因此 Nav2 的 /plan 与 A* 兜底都不参与。
    {
      bool hold_enabled = false;

      {
        std::lock_guard<std::mutex> lock(state_.hold_point_mutex_);
        hold_enabled = state_.hold_point_enabled_;
      }

      if (hold_enabled) {
        bool hp_odom_ok = false;
        double hp_x = 0.0;
        double hp_y = 0.0;
        double hp_yaw = 0.0;

        {
          std::lock_guard<std::mutex> lock(state_.motion_mutex_);
          hp_odom_ok = state_.odom_received_;
          hp_x = state_.odom_x_;
          hp_y = state_.odom_y_;
          hp_yaw = state_.odom_yaw_;
        }

        if (!hp_odom_ok) {
          // 无位姿无法计算机动: 停车并保持占点态等待里程计
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "占点模式: 未收到里程计 (/Odometry), 停车等待");
          motion_pub_->publishMotionFrame(false, 0.0, 0.0);
          return;
        }

        Config hp_config;
        int hp_width = 0;
        int hp_height = 0;

        {
          std::lock_guard<std::mutex> lock(state_.config_mutex_);
          hp_config = state_.config_;
        }

        if (!computeMapSize(hp_config, hp_width, hp_height)) {
          motion_pub_->publishMotionFrame(false, 0.0, 0.0);
          return;
        }

        double hp_vx = 0.0;
        double hp_vy = 0.0;
        hold_point_task_->computeHoldPointCommand(
          hp_config, hp_width, hp_height, hp_x, hp_y, hp_yaw, hp_vx, hp_vy);

        if (path_pub_) {
          path_pub_->publishHoldPointStatus(state_.holdPointSnapshot());
        }

        // control 位: 有速度才置 1, 原地驻守时下发 0 速 + control=0 更稳妥
        const bool moving = std::hypot(hp_vx, hp_vy) > 1e-3;
        motion_pub_->publishMotionFrame(moving, hp_vx, hp_vy);
        return;
      }
    }

    bool active = false;
    bool odom_ok = false;
    bool plan_ok = false;
    bool local_plan_ok = false;
    double odom_x = 0.0;
    double odom_y = 0.0;
    double odom_yaw = 0.0;
    bool local_plan_fresh = false;
    bool plan_fresh = true;
    double plan_age = 0.0;
    double plan_timeout = 0.0;
    std::vector<Point> plan;

    {
      std::lock_guard<std::mutex> lock(state_.motion_mutex_);
      active = state_.motion_active_;
      odom_ok = state_.odom_received_;
      plan_ok = state_.motion_plan_received_;
      odom_x = state_.odom_x_;
      odom_y = state_.odom_y_;
      odom_yaw = state_.odom_yaw_;
      // 全局路径新鲜度: Nav2 导航中会以 5 Hz 重规划 -> /plan 持续刷新;
      // 停止刷新即意味着导航已结束/中止, 此时必须停车而不是继续按过期路径跑
      plan_timeout = state_.motion_plan_timeout_;
      if (plan_timeout > 0.0 && state_.motion_plan_received_) {
        plan_age = (now() - state_.motion_plan_recv_time_).seconds();
        plan_fresh = plan_age <= plan_timeout;
      }
      local_plan_ok = state_.local_plan_received_ && state_.local_plan_.size() >= 2;
      if (local_plan_ok && state_.local_plan_timeout_ > 0.0) {
        local_plan_fresh = (now() - state_.local_plan_stamp_).seconds() < state_.local_plan_timeout_;
      } else {
        local_plan_fresh = local_plan_ok;
      }
      // 局部路径 (含避障) 新鲜时优先跟随; 否则回退全局路径。
      // 注意: 两者末端都是同一最终目标点, 故到点判定不受切换影响。
      plan = (local_plan_fresh) ? state_.local_plan_ : state_.motion_plan_;

      // "校验失败已改用 A* 重导航"解除条件: 车体已驶离到达半径 (远离那个偏掉的
      //   旧 Nav2 末点) -> 交还 Nav2 路径, 恢复正常跟随 (见 have_usable_plan)。
      if (state_.motion_goal_check_replan_ && plan.size() >= 2) {
        const double c = std::cos(odom_yaw);
        const double s = std::sin(odom_yaw);
        const double bx = odom_x -
          (c * state_.motion_base_to_lidar_x_ - s * state_.motion_base_to_lidar_y_);
        const double by = odom_y -
          (s * state_.motion_base_to_lidar_x_ + c * state_.motion_base_to_lidar_y_);
        const double d_end = std::hypot(
          static_cast<double>(plan.back().x) - bx,
          static_cast<double>(plan.back().y) - by);
        if (d_end > state_.motion_goal_tolerance_ * 1.5) {
          state_.motion_goal_check_replan_ = false;
        }
      }
    }

    // 未开始运动: 持续下发 control=0 的静止帧, 保证底盘始终被明确约束
    if (!active) {
      motion_pub_->publishMotionFrame(false, 0.0, 0.0);
      return;
    }

    if (!odom_ok) {
      motion_controller_->stopMotion("未收到里程计 (/Odometry), 无法跟随路径");
      return;
    }

    // 无有效路径 (Nav2 未发 /plan, 或超时未刷新, 或点数不足):
    //   不再原地死等 —— 用自建 A* 重算一条 "当前位置 -> Web 目标点" 的兜底路径,
    //   以 astar_speed 低速跟随它逃出障碍区并继续前往目标 (这正是"从不小心进入
    //   障碍区/从障碍区开始导航"时 Nav2 /plan 会因起点落在障碍膨胀区内而规划失败、
    //   停止刷新的场景)。每帧重新规划 (按最新障碍与最新位姿), 故不会"一直沿一个
    //   方向走偏"。
    //   A* 失败 (无目标点/终点不可达/地图不可用) 时停车并保持重试: 每帧仍会重新
    //   调用 getAstarPath, 一旦障碍变化/收到 Web 目标点即可立即接管; 期间下发 0 速,
    //   由 Nav2 侧 (若已恢复) 或操作者重新下发目标兜底。
    //   一旦 Nav2 的 /plan 恢复刷新, 下一帧 have_usable_plan=true 即切回跟随 Nav2。
    //   例外: 若刚因"到达位置校验不通过"用 A* 重新导航 (state_.motion_goal_check_replan_),
    //   则暂时无视 Nav2 路径 (其末端可能就是那个偏了的旧末点), 保持被 A* 接管,
    //   待车体驶离到达半径后自动解除 (见 motionTimerCallback 的到达判定处)。
    const bool have_usable_plan =
      plan_ok && plan_fresh && plan.size() >= 2 && !state_.motion_goal_check_replan_;

    if (!have_usable_plan) {
      bool was_waiting = false;
      {
        std::lock_guard<std::mutex> lock(state_.motion_mutex_);
        was_waiting = state_.motion_waiting_;
        if (!state_.motion_waiting_) {
          state_.motion_waiting_ = true;
        }
      }

      if (!was_waiting) {
        // 进入等待态只播报一次, 避免每帧刷屏
        if (!plan_fresh) {
          RCLCPP_WARN(
            get_logger(),
            "Nav2 已 %.1f s 未更新全局路径 (/plan, 阈值 %.1f s), "
            "进入兜底态 (自建 A* 重规划, 失败则停车并保持重试)",
            plan_age,
            plan_timeout);
        } else {
          RCLCPP_WARN(
            get_logger(),
            "暂未收到有效的 Nav2 全局路径 (/plan), 进入兜底态 (等待重新规划)");
        }
      }

      // -------- 自建 A* 重规划: 当前位置 -> Web 目标点 --------
      //   每帧评估是否重算 (符合"每帧根据最新障碍重新评估"), 用最新障碍与最新
      //   位姿; 实际搜索受 state_.astar_replan_interval_ / state_.astar_replan_move_dist_ 限频,
      //   避免 100 Hz 重算阻塞运动线程 (详见 getAstarPath)。
      //   规划出的路径以 astar_speed 低速跟随 (见 computeAstarFollowCommand)。
      Config astar_config;
      {
        std::lock_guard<std::mutex> lock(state_.config_mutex_);
        astar_config = state_.config_;
      }

      int awidth = 0;
      int aheight = 0;
      std::vector<Point> astar_path;

      if (computeMapSize(astar_config, awidth, aheight) &&
        astar_planner_->getAstarPath(
          astar_config, awidth, aheight, odom_x, odom_y, odom_yaw, astar_path))
      {
        // 发布兜底路径供网页黄色显示
        path_pub_->publishAstarPlan(astar_path);

        double avx = 0.0;
        double avy = 0.0;
        if (motion_controller_->computeAstarFollowCommand(
            astar_path, odom_x, odom_y, odom_yaw, avx, avy))
        {
          // 到达兜底目标: 下发 0 速等待 Nav2 (或网页"停止运动")
          motion_pub_->publishMotionFrame(false, 0.0, 0.0);
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "A* 兜底路径已到末端, 0 速等待 Nav2 重规划 (/plan 恢复后自动跟随)");
        } else {
          motion_pub_->publishMotionFrame(true, avx, avy);
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 500,
            "A* 兜底: 跟随自建路径 (%zu 点) 驶向 Web 目标 "
            "(control=1 vx=%.3f m/s vy=%.3f m/s, 巡航 %.2f m/s)",
            astar_path.size(), avx, avy,
            nav::tools::resolveAstarSpeed(state_.astar_speed_, state_.motion_target_speed_));
        }

        return;
      }

      // A* 失败: 清空网页上的兜底路径显示, 停车并保持重试
      //   (不退出运动态; 下一帧仍会重新 getAstarPath, 障碍变化/目标点到达
      //    后 A* 一旦成立立即恢复跟随; Nav2 的 /plan 恢复也会自动切回)。
      path_pub_->publishAstarPlan(std::vector<Point>{});
      motion_pub_->publishMotionFrame(false, 0.0, 0.0);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "A* 兜底失败 (无 Web 目标点 / 终点不可达 / 地图不可用), 停车并保持重试 "
        "(Nav2 /plan 恢复或障碍消除后自动接管)");

      return;
    }

    // 有可用路径: 退出等待态, 恢复正常跟随
    {
      std::lock_guard<std::mutex> lock(state_.motion_mutex_);
      state_.motion_waiting_ = false;
      // Nav2 已恢复供路径: 失效 A* 缓存, 下次兜底时按最新障碍重新规划
      state_.astar_cache_valid_ = false;
    }

    double vx = 0.0;
    double vy = 0.0;
    const bool arrived = motion_controller_->computeFollowCommand(
      plan, odom_x, odom_y, odom_yaw, vx, vy);

    // -------- 到达后的位置校验 + 校验不通过则用自建 A* 重新导航 --------
    //   到达判定 (arrived) 只看"路径末端距离", 而 Nav2 路径末点受其 tolerance
    //   (0.5 m) 影响, 可能偏离用户点的目标点 state_.goal_x_/state_.goal_y_。故这里额外复核
    //   "车体中心 -> 用户目标点" 的距离:
    //     通过 -> 正常停车;
    //     不通过且未超重试上限 -> 用自建 A* 从当前位置重新规划到目标并跟随;
    //     不通过且已超上限 -> 彻底停车并告警 (避免终点被封死时无限循环)。
    //   仅在"准备停车"这一刻校验一次 (不持续复核)。目标点未知 (未收到
    //   /nav_goal_pose) 或校验关闭 (motion_goal_check_tolerance <= 0) 时跳过。
    if (arrived) {
      bool goal_known = false;
      float goal_x = 0.0F;
      float goal_y = 0.0F;
      {
        std::lock_guard<std::mutex> lock(state_.motion_mutex_);
        goal_known = state_.goal_received_;
        goal_x = state_.goal_x_;
        goal_y = state_.goal_y_;
      }

      // 车体中心 (雷达位姿 + 外参反推, 与 computeFollowCommand 同式)
      const double cos_yaw = std::cos(odom_yaw);
      const double sin_yaw = std::sin(odom_yaw);
      const double base_x = odom_x -
        (cos_yaw * state_.motion_base_to_lidar_x_ - sin_yaw * state_.motion_base_to_lidar_y_);
      const double base_y = odom_y -
        (sin_yaw * state_.motion_base_to_lidar_x_ + cos_yaw * state_.motion_base_to_lidar_y_);

      double goal_dist = 0.0;

      if (goal_known) {
        goal_dist = std::hypot(
          static_cast<double>(goal_x) - base_x,
          static_cast<double>(goal_y) - base_y);
      }

      const bool check_enabled =
        (goal_known && state_.motion_goal_check_tolerance_ > 0.0);

      if (!check_enabled || goal_dist <= state_.motion_goal_check_tolerance_) {
        // 校验通过 (或目标点未知 / 校验关闭): 正常停车
        if (check_enabled) {
          RCLCPP_INFO(
            get_logger(),
            "到达位置校验通过: 车体中心距目标点 %.3f m <= 阈值 %.3f m, 停车",
            goal_dist,
            state_.motion_goal_check_tolerance_);
        }

        {
          std::lock_guard<std::mutex> lock(state_.motion_mutex_);
          state_.motion_goal_check_retry_ = 0;
        }

        motion_controller_->stopMotion("");
        return;
      }

      // -------- 校验不通过 --------
      int retry_used = 0;
      {
        std::lock_guard<std::mutex> lock(state_.motion_mutex_);
        retry_used = state_.motion_goal_check_retry_;
      }

      if (retry_used < state_.motion_goal_check_max_retry_) {
        // 未超上限: 用自建 A* 从当前位置重新规划到用户目标点并继续跟随。
        //   这里不改变 state_.motion_active_ (保持运动态), A* 缓存失效以强制按最新
        //   位置/障碍重算; 下一帧起 have_usable_plan 若仍成立会优先跟随 Nav2,
        //   但 A* 兜底会在 Nav2 未给出路径时接管驶向目标。
        {
          std::lock_guard<std::mutex> lock(state_.motion_mutex_);
          state_.motion_goal_check_retry_ = retry_used + 1;
          state_.astar_cache_valid_ = false;
          state_.motion_waiting_ = true;
          // 暂时无视 Nav2 路径, 由 A* 接管驶向目标 (见 have_usable_plan 判定)
          state_.motion_goal_check_replan_ = true;
        }

        Config astar_config;
        {
          std::lock_guard<std::mutex> lock(state_.config_mutex_);
          astar_config = state_.config_;
        }

        int awidth = 0;
        int aheight = 0;
        std::vector<Point> astar_path;

        if (computeMapSize(astar_config, awidth, aheight) &&
          astar_planner_->getAstarPath(
            astar_config, awidth, aheight, odom_x, odom_y, odom_yaw, astar_path))
        {
          path_pub_->publishAstarPlan(astar_path);

          double avx = 0.0;
          double avy = 0.0;

          if (motion_controller_->computeAstarFollowCommand(
              astar_path, odom_x, odom_y, odom_yaw, avx, avy))
          {
            motion_pub_->publishMotionFrame(false, 0.0, 0.0);
          } else {
            motion_pub_->publishMotionFrame(true, avx, avy);
          }

          RCLCPP_WARN(
            get_logger(),
            "到达位置校验不通过: 车体中心距目标点 %.3f m > 阈值 %.3f m, "
            "用自建 A* 从当前位置重新导航到目标 (第 %d/%d 次重试)",
            goal_dist,
            state_.motion_goal_check_tolerance_,
            retry_used + 1,
            state_.motion_goal_check_max_retry_);

          return;
        }

        // A* 也规划不出: 保持运动态 0 速等待, 下一帧继续尝试 (与兜底态一致)
        path_pub_->publishAstarPlan(std::vector<Point>{});
        motion_pub_->publishMotionFrame(false, 0.0, 0.0);

        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "到达位置校验不通过 (距目标 %.3f m > %.3f m), 但自建 A* 无法规划出通往 "
          "目标点的路径 (第 %d/%d 次重试), 停车等待",
          goal_dist,
          state_.motion_goal_check_tolerance_,
          retry_used + 1,
          state_.motion_goal_check_max_retry_);

        return;
      }

      // 已超重试上限: 彻底停车并告警, 避免终点被封死时无限循环
      RCLCPP_ERROR(
        get_logger(),
        "到达位置校验不通过且已重试 %d 次 (距目标点 %.3f m > 阈值 %.3f m), "
        "停止运动; 请检查目标点是否被障碍封死或手动重新下发目标",
        retry_used,
        goal_dist,
        state_.motion_goal_check_tolerance_);

      {
        std::lock_guard<std::mutex> lock(state_.motion_mutex_);
        state_.motion_goal_check_retry_ = 0;
      }

      motion_controller_->stopMotion("");
      return;
    }

    motion_pub_->publishMotionFrame(true, vx, vy);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "运动帧: control=1 vx=%.3f m/s vy=%.3f m/s "
      "(vx=车头前方可负, vy=左手边可负, 路径 %zu 点, 来源=%s)",
      vx,
      vy,
      plan.size(),
      local_plan_fresh ? "局部(避障)" : "全局(回退)");
    // 职责: 运动主状态机: 按钮请求 -> 追击接管 -> 占点接管 -> 取路径(局部优先) -> A* 兜底 -> 正常跟随 -> 到点校验重试 -> 发帧
  }

}  // namespace nav
