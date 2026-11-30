#include "realtime_pgm_node.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

namespace nav
{

rcl_interfaces::msg::SetParametersResult RealtimePgmNode::parameterCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    Config new_config;
    int preview_max_points = state_.cloud_preview_max_points_;
    int new_motion_control = state_.motion_control_;
    double new_motion_vx_scale = state_.motion_vx_scale_;
    double new_motion_vy_scale = state_.motion_vy_scale_;
    double new_motion_rate_hz = state_.motion_rate_hz_;
    double new_motion_target_speed = state_.motion_target_speed_;
    double new_motion_lookahead = state_.motion_lookahead_;
    double new_motion_lookahead_speed_gain = state_.motion_lookahead_speed_gain_;
    double new_motion_lookahead_max = state_.motion_lookahead_max_;
    double new_motion_yaw_kp = state_.motion_yaw_kp_;
    double new_motion_goal_tolerance = state_.motion_goal_tolerance_;
    double new_motion_goal_check_tolerance = state_.motion_goal_check_tolerance_;
    int new_motion_goal_check_max_retry = state_.motion_goal_check_max_retry_;
    double new_motion_max_lateral = state_.motion_max_lateral_;
    double new_motion_plan_timeout = state_.motion_plan_timeout_;
    double new_motion_slow_radius = state_.motion_slow_radius_;
    double new_motion_min_speed = state_.motion_min_speed_;
    double new_motion_base_to_lidar_x = state_.motion_base_to_lidar_x_;
    double new_motion_base_to_lidar_y = state_.motion_base_to_lidar_y_;
    bool new_astar_enabled = state_.astar_enabled_;
    double new_astar_speed = state_.astar_speed_;
    double new_astar_inflate_radius = state_.astar_inflate_radius_;
    double new_astar_obstacle_penalty = state_.astar_obstacle_penalty_;
    double new_astar_cost_reach = state_.astar_cost_reach_;
    double new_astar_path_spacing = state_.astar_path_spacing_;
    double new_astar_replan_interval = state_.astar_replan_interval_;
    double new_astar_replan_move_dist = state_.astar_replan_move_dist_;
    bool new_can_enabled = state_.can_enabled_;
    double new_self_filtered_publish_rate = state_.self_filtered_publish_rate_;
    int new_self_filtered_max_points = state_.self_filtered_max_points_;
    int new_clear_ring_points = state_.clear_ring_points_;
    double new_clear_ring_radius = state_.clear_ring_radius_;
    bool new_hold_point_enabled = state_.hold_point_enabled_;
    double new_hold_point_x = state_.hold_point_x_;
    double new_hold_point_y = state_.hold_point_y_;
    double new_hold_point_radius = state_.hold_point_radius_;
    double new_hold_point_speed = state_.hold_point_speed_;
    double new_hold_point_slow_radius = state_.hold_point_slow_radius_;
    double new_hold_point_standoff_scale = state_.hold_point_standoff_scale_;
    double new_hold_point_recenter_deadband = state_.hold_point_recenter_deadband_;
    bool new_chase_enabled = state_.chase_enabled_;
    double new_chase_pick_x = state_.chase_pick_x_;
    double new_chase_pick_y = state_.chase_pick_y_;
    double new_chase_radius = state_.chase_radius_;
    double new_chase_deadband = state_.chase_deadband_;
    double new_chase_speed = state_.chase_speed_;
    double new_chase_lock_radius = state_.chase_lock_radius_;
    double new_chase_track_radius = state_.chase_track_radius_;

    {
      std::lock_guard<std::mutex> lock(state_.config_mutex_);
      new_config = state_.config_;
      preview_max_points = state_.cloud_preview_max_points_;
    }

    for (const auto & parameter : parameters) {
      const std::string & name = parameter.get_name();

      try {
        if (name == "resolution") {
          new_config.resolution = parameter.as_double();
        } else if (name == "zmin") {
          new_config.zmin = parameter.as_double();
        } else if (name == "zmax") {
          new_config.zmax = parameter.as_double();
        } else if (name == "dilate") {
          new_config.dilate = parameter.as_int();
        } else if (name == "baseline_dilate") {
          new_config.baseline_dilate = parameter.as_int();
        } else if (name == "self_filter_size") {
          new_config.self_filter_size = parameter.as_double();
        } else if (name == "xmin") {
          new_config.xmin = parameter.as_double();
        } else if (name == "ymin") {
          new_config.ymin = parameter.as_double();
        } else if (name == "xmax") {
          new_config.xmax = parameter.as_double();
        } else if (name == "ymax") {
          new_config.ymax = parameter.as_double();
        } else if (name == "output") {
          new_config.output = parameter.as_string();
        } else if (name == "cloud_preview_max_points") {
          preview_max_points = parameter.as_int();
        } else if (name == "history_output") {
          new_config.history_output = parameter.as_string();
        } else if (name == "history_duration") {
          new_config.history_duration = parameter.as_double();
        } else if (name == "history_max_points_per_frame") {
          new_config.history_max_points_per_frame = parameter.as_int();
        } else if (name == "history_min_hits") {
          new_config.history_min_hits = parameter.as_int();
        } else if (name == "clear_history") {
          // 网页"刷新累计图": 置位请求, 由渲染线程清空历史点云
          if (parameter.as_bool()) {
            state_.history_reset_requested_.store(true);
          }
        } else if (name == "costmap_auto_clear_enabled") {
          state_.costmap_auto_clear_enabled_ = parameter.as_bool();
          RCLCPP_INFO(
            get_logger(), "代价图自动清理: %s",
            state_.costmap_auto_clear_enabled_ ? "开" : "关");
        } else if (name == "costmap_auto_clear_period") {
          state_.costmap_auto_clear_period_ = parameter.as_double();
          RCLCPP_INFO(
            get_logger(), "代价图自动清理周期: %.2f s",
            state_.costmap_auto_clear_period_);
        } else if (name == "costmap_auto_clear_move_eps") {
          state_.costmap_auto_clear_move_eps_ = parameter.as_double();
          RCLCPP_INFO(
            get_logger(), "代价图自动清理的静止判定阈值: %.3f m",
            state_.costmap_auto_clear_move_eps_);
        } else if (name == "costmap_auto_clear_while_moving") {
          // 行驶中也周期整清: 整清后被遮挡的阴影格不会被重贴 -> 不残留红区。
          //   关闭时回到原行为 (仅车静止且未导航时才清)。
          state_.costmap_auto_clear_while_moving_ = parameter.as_bool();
          RCLCPP_INFO(
            get_logger(), "代价图行驶中周期整清: %s",
            state_.costmap_auto_clear_while_moving_ ? "开" : "关");
        } else if (name == "cancel_web_goal") {
          // 网页"取消导航选点"/"取消导航": 除取消 Nav2 目标外, 必须同时清掉本节点
          //   记住的目标点与全局/局部路径。否则 Nav2 目标取消了, 但 startMotion 的
          //   A* 兜底仍按 goal_received_ 朝旧目标开 -> 表现为"点了取消, 车还在走"。
          if (parameter.as_bool()) {
            {
              std::lock_guard<std::mutex> lock(state_.motion_mutex_);
              state_.goal_received_ = false;
              state_.goal_x_ = 0.0F;
              state_.goal_y_ = 0.0F;
              state_.motion_plan_.clear();
              state_.motion_plan_received_ = false;
              state_.local_plan_.clear();
              state_.local_plan_received_ = false;
            }
            state_.motion_stop_requested_.store(true);
            state_.setMotionStatus("已停止: 目标点已取消");
            RCLCPP_INFO(
              get_logger(),
              "已取消网页目标点: 目标/路径已清除, 并请求停车");
          }
        } else if (name == "costmap_auto_clear_enabled") {
          // 代价图周期性自动清理开关 (仅静止/未导航时触发)
          state_.costmap_auto_clear_enabled_ = parameter.as_bool();
        } else if (name == "costmap_auto_clear_period") {
          state_.costmap_auto_clear_period_ = parameter.as_double();
        } else if (name == "costmap_auto_clear_move_eps") {
          state_.costmap_auto_clear_move_eps_ = parameter.as_double();
        } else if (name == "export_map_dir") {
          state_.export_map_dir_ = parameter.as_string();
        } else if (name == "export_map_name") {
          state_.export_map_name_ = parameter.as_string();
        } else if (name == "export_map_request") {
          // 网页"导出地图": 置位请求, 由渲染线程写出 map.pgm/yaml/bin
          if (parameter.as_bool()) {
            state_.export_map_requested_.store(true);
          }
        } else if (name == "import_map_dir") {
          state_.import_map_dir_ = parameter.as_string();
        } else if (name == "import_map_request") {
          // 网页"导入地图": 置位请求, 由渲染线程读取导入目录恢复历史图/点云
          if (parameter.as_bool()) {
            state_.import_map_requested_.store(true);
          }
        } else if (name == "motion_control") {
          new_motion_control = parameter.as_int();
        } else if (name == "motion_vx_scale") {
          new_motion_vx_scale = parameter.as_double();
        } else if (name == "motion_vy_scale") {
          new_motion_vy_scale = parameter.as_double();
        } else if (name == "motion_rate_hz") {
          new_motion_rate_hz = parameter.as_double();
        } else if (name == "motion_target_speed") {
          new_motion_target_speed = parameter.as_double();
        } else if (name == "motion_lookahead") {
          new_motion_lookahead = parameter.as_double();
        } else if (name == "motion_lookahead_speed_gain") {
          new_motion_lookahead_speed_gain = parameter.as_double();
        } else if (name == "motion_lookahead_max") {
          new_motion_lookahead_max = parameter.as_double();
        } else if (name == "motion_yaw_kp") {
          new_motion_yaw_kp = parameter.as_double();
        } else if (name == "motion_goal_tolerance") {
          new_motion_goal_tolerance = parameter.as_double();
        } else if (name == "motion_goal_check_tolerance") {
          new_motion_goal_check_tolerance = parameter.as_double();
        } else if (name == "motion_goal_check_max_retry") {
          new_motion_goal_check_max_retry = static_cast<int>(parameter.as_int());
        } else if (name == "motion_max_lateral") {
          new_motion_max_lateral = parameter.as_double();
        } else if (name == "motion_plan_timeout") {
          new_motion_plan_timeout = parameter.as_double();
        } else if (name == "motion_slow_radius") {
          new_motion_slow_radius = parameter.as_double();
        } else if (name == "motion_min_speed") {
          new_motion_min_speed = parameter.as_double();
        } else if (name == "motion_base_to_lidar_x") {
          new_motion_base_to_lidar_x = parameter.as_double();
        } else if (name == "motion_base_to_lidar_y") {
          new_motion_base_to_lidar_y = parameter.as_double();
        } else if (name == "astar_enabled") {
          new_astar_enabled = parameter.as_bool();
        } else if (name == "astar_speed") {
          new_astar_speed = parameter.as_double();
        } else if (name == "astar_inflate_radius") {
          new_astar_inflate_radius = parameter.as_double();
        } else if (name == "astar_obstacle_penalty") {
          new_astar_obstacle_penalty = parameter.as_double();
        } else if (name == "astar_cost_reach") {
          new_astar_cost_reach = parameter.as_double();
        } else if (name == "astar_path_spacing") {
          new_astar_path_spacing = parameter.as_double();
        } else if (name == "astar_replan_interval") {
          new_astar_replan_interval = parameter.as_double();
        } else if (name == "astar_replan_move_dist") {
          new_astar_replan_move_dist = parameter.as_double();
        } else if (name == "self_filtered_publish_rate") {
          new_self_filtered_publish_rate = parameter.as_double();
        } else if (name == "self_filtered_max_points") {
          new_self_filtered_max_points = parameter.as_int();
        } else if (name == "clear_ring_points") {
          new_clear_ring_points = parameter.as_int();
        } else if (name == "clear_ring_radius") {
          new_clear_ring_radius = parameter.as_double();
        } else if (name == "start_motion") {
          // 网页"开始运动": 置位请求, 由运动线程启动路径跟随
          if (parameter.as_bool()) {
            state_.motion_start_requested_.store(true);
          }
        } else if (name == "stop_motion") {
          // 网页"停止运动": 置位请求, 由运动线程立即急停
          if (parameter.as_bool()) {
            state_.motion_stop_requested_.store(true);
          }
        } else if (name == "hold_point_enabled") {
          new_hold_point_enabled = parameter.as_bool();
        } else if (name == "hold_point_x") {
          new_hold_point_x = parameter.as_double();
        } else if (name == "hold_point_y") {
          new_hold_point_y = parameter.as_double();
        } else if (name == "hold_point_radius") {
          new_hold_point_radius = parameter.as_double();
        } else if (name == "hold_point_speed") {
          new_hold_point_speed = parameter.as_double();
        } else if (name == "hold_point_slow_radius") {
          new_hold_point_slow_radius = parameter.as_double();
        } else if (name == "hold_point_standoff_scale") {
          new_hold_point_standoff_scale = parameter.as_double();
        } else if (name == "hold_point_recenter_deadband") {
          new_hold_point_recenter_deadband = parameter.as_double();
        } else if (name == "chase_enabled") {
          new_chase_enabled = parameter.as_bool();
        } else if (name == "chase_pick_x") {
          new_chase_pick_x = parameter.as_double();
        } else if (name == "chase_pick_y") {
          new_chase_pick_y = parameter.as_double();
        } else if (name == "chase_radius") {
          new_chase_radius = parameter.as_double();
        } else if (name == "chase_deadband") {
          new_chase_deadband = parameter.as_double();
        } else if (name == "chase_speed") {
          new_chase_speed = parameter.as_double();
        } else if (name == "chase_lock_radius") {
          new_chase_lock_radius = parameter.as_double();
        } else if (name == "chase_track_radius") {
          new_chase_track_radius = parameter.as_double();
        } else if (name == "dynamic_obstacle_enabled") {
          // 网页"锁定历史累计图": 锁定瞬间用当前历史图建立静态基准,
          // 此后新出现的点被判为动态障碍 (绿色、不入历史图)。
          const bool enabled = parameter.as_bool();
          if (enabled != state_.dynamic_obstacle_enabled_.load()) {
            state_.dynamic_obstacle_enabled_.store(enabled);
            if (enabled) {
              pose_corrector_->resetPoseCorrection();
              state_.pose_correction_local_fail_count_.store(0);
              {
                std::lock_guard<std::mutex> lock(state_.motion_mutex_);
                state_.baseline_pose_x_ = state_.odom_x_;
                state_.baseline_pose_y_ = state_.odom_y_;
                state_.baseline_pose_yaw_ = state_.odom_yaw_;
                state_.baseline_pose_valid_ = state_.odom_received_;
              }
              state_.pose_correction_last_global_sec_.store(
                -std::numeric_limits<double>::infinity());
              dynamic_split_->buildStaticBaseline();
            } else {
              pose_corrector_->resetPoseCorrection();
              state_.pose_correction_local_fail_count_.store(0);
              {
                std::lock_guard<std::mutex> lock(state_.motion_mutex_);
                state_.baseline_pose_valid_ = false;
              }
              std::lock_guard<std::mutex> lock(state_.dynamic_mutex_);
              state_.static_obstacle_mask_.clear();
              state_.static_obstacle_tolerance_.clear();
              RCLCPP_INFO(
                get_logger(),
                "已解除历史累计图锁定: 恢复正常累积, 绿色动态障碍层将清空");
            }
          }
        } else if (name == "dynamic_obstacle_mark_static_baseline") {
          // 锁定后是否把冻结的静态基准一并 marking 进 Nav2:
          //   关掉可验证/规避"基准重贴 -> 障碍背后阴影残留红区"这条路径。
          state_.dynamic_obstacle_mark_static_baseline_ = parameter.as_bool();
          RCLCPP_INFO(
            get_logger(), "动态障碍点云并入静态基准: %s",
            state_.dynamic_obstacle_mark_static_baseline_ ? "开" : "关");
        } else if (name == "pose_correction_max_delta_m") {
          // 时序滤波参数: 直接更新成员 (不参与 Config 结构体)
          state_.pose_correction_max_delta_m_ = parameter.as_double();
        } else if (name == "pose_correction_ema_alpha") {
          state_.pose_correction_ema_alpha_ = parameter.as_double();
        } else if (name == "pose_correction_score_gain") {
          state_.pose_correction_score_gain_ = parameter.as_double();
        } else if (name == "pose_correction_global_trigger_fails") {
          state_.pose_correction_global_trigger_fails_ = parameter.as_int();
        } else if (name == "apply_pose_correction") {
          // 热切换: false = 修正交由外部节点 (relocalization_3d), 本节点不再
          //   估计/发布 /pose_correction, 仅订阅使用; true = 恢复内部 2D
          const bool enabled = parameter.as_bool();
          if (enabled != state_.apply_pose_correction_) {
            state_.apply_pose_correction_ = enabled;
            if (!enabled) {
              // 内部状态归零 (不发布); 下一帧外部修正量即覆盖
              pose_corrector_->resetPoseCorrection();
            }
            RCLCPP_INFO(
              get_logger(),
              "位姿修正来源已切换: %s",
              enabled ?
                "本节点 2D 栅格配准 (估计并发布 /pose_correction)" :
                "外部节点 (订阅 /pose_correction, 仅内部使用)");
          }
        } else if (name == "can_enabled") {
          // 热开关: true 时下一帧运动数据额外直发到 CAN 总线
          new_can_enabled = parameter.as_bool();
        } else if (name == "can_interface") {
          const std::string new_interface = parameter.as_string();
          if (new_interface != state_.can_interface_) {
            state_.can_interface_ = new_interface;
            if (can_bus_) {
              can_bus_->configure(
                state_.can_interface_, state_.can_id_, state_.can_send_period_ms_);
            }
            RCLCPP_INFO(
              get_logger(),
              "CAN 接口已切换为 %s, socket 将在下次发送时重连",
              state_.can_interface_.c_str());
          }
        } else if (name == "can_id") {
          // 标准帧 11 位 ID
          state_.can_id_ = static_cast<canid_t>(parameter.as_int() & 0x7FF);
        } else if (name == "can_send_period_ms") {
          state_.can_send_period_ms_ = static_cast<int>(std::clamp(parameter.as_int(), static_cast<int64_t>(1), static_cast<int64_t>(1000)));
        }
      } catch (const std::exception & e) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = e.what();
        return result;
      }
    }

    rcl_interfaces::msg::SetParametersResult result;

    if (new_config.resolution <= 0.0) {
      result.successful = false;
      result.reason = "resolution 必须大于 0";
      return result;
    }

    constexpr double kZminLimit = -10.0;
    constexpr double kZmaxLimit = 10.0;

    if (new_config.zmin < kZminLimit) {
      result.successful = false;
      result.reason = "zmin 最小支持 -10 米";
      return result;
    }

    if (new_config.zmax > kZmaxLimit) {
      result.successful = false;
      result.reason = "zmax 最大支持 10 米";
      return result;
    }

    if (new_config.zmin > new_config.zmax) {
      result.successful = false;
      result.reason = "zmin 不能大于 zmax";
      return result;
    }

    if (new_config.dilate < 0) {
      result.successful = false;
      result.reason = "dilate 不能小于 0";
      return result;
    }

    if (preview_max_points < 10) {
      result.successful = false;
      result.reason = "cloud_preview_max_points 不能小于 10";
      return result;
    }

    if (new_config.history_duration < 1.0) {
      result.successful = false;
      result.reason = "history_duration 不能小于 1 秒";
      return result;
    }

    if (new_config.history_max_points_per_frame < 100) {
      result.successful = false;
      result.reason = "history_max_points_per_frame 不能小于 100";
      return result;
    }

    if (new_config.history_min_hits < 1 ||
      new_config.history_min_hits > 255)
    {
      result.successful = false;
      result.reason = "history_min_hits 需在 1~255 之间";
      return result;
    }

    if (new_config.xmin >= new_config.xmax ||
      new_config.ymin >= new_config.ymax)
    {
      result.successful = false;
      result.reason = "地图范围必须满足 min < max";
      return result;
    }

    if (new_motion_vx_scale <= 0.0 || new_motion_vy_scale <= 0.0) {
      result.successful = false;
      result.reason = "motion_vx_scale / motion_vy_scale 必须大于 0";
      return result;
    }

    // 量化系数上限由协议量程决定 (12 位有符号量): 系数过大则 1 m/s 即溢出
    constexpr double kMotionScaleLimit = 2040.0;
    if (new_motion_vx_scale > kMotionScaleLimit ||
      new_motion_vy_scale > kMotionScaleLimit)
    {
      result.successful = false;
      result.reason = "motion_vx_scale / motion_vy_scale 不能大于 2040 "
        "(12 位有符号量程)";
      return result;
    }

    if (new_motion_rate_hz < 1.0 || new_motion_rate_hz > 200.0) {
      result.successful = false;
      result.reason = "motion_rate_hz 需在 1~200 之间";
      return result;
    }

    if (new_motion_target_speed < 0.0) {
      result.successful = false;
      result.reason = "motion_target_speed 不能为负";
      return result;
    }

    if (new_motion_lookahead <= 0.0) {
      result.successful = false;
      result.reason = "motion_lookahead 必须大于 0";
      return result;
    }

    if (new_motion_lookahead_speed_gain < 0.0) {
      result.successful = false;
      result.reason = "motion_lookahead_speed_gain 不能为负 (0 表示关闭自适应)";
      return result;
    }

    if (new_motion_goal_tolerance <= 0.0) {
      result.successful = false;
      result.reason = "motion_goal_tolerance 必须大于 0";
      return result;
    }

    // motion_goal_check_tolerance <= 0 表示关闭"到达后位置校验", 无需校验
    if (new_motion_goal_check_tolerance < 0.0 ||
      new_motion_goal_check_tolerance > 5.0)
    {
      result.successful = false;
      result.reason = "motion_goal_check_tolerance 需在 0 ~ 5 m 之间 (0 表示关闭校验)";
      return result;
    }

    if (new_motion_goal_check_max_retry < 0 ||
      new_motion_goal_check_max_retry > 100)
    {
      result.successful = false;
      result.reason = "motion_goal_check_max_retry 需在 0 ~ 100 之间 (0 表示不重试)";
      return result;
    }

    // motion_slow_radius <= 0 表示"自动 (由目标速度决定)", 此时无需校验;
    // 仅当手动指定正值时, 要求它不小于到点阈值 (否则减速段为空/反号)
    if (new_motion_slow_radius > 0.0 &&
      new_motion_slow_radius < new_motion_goal_tolerance)
    {
      result.successful = false;
      result.reason = "motion_slow_radius 需 <= 0 (自动, 由目标速度决定) "
        "或不小于 motion_goal_tolerance";
      return result;
    }

    if (new_motion_min_speed < 0.0 ||
      new_motion_min_speed > new_motion_target_speed)
    {
      result.successful = false;
      result.reason = "motion_min_speed 需在 0 ~ motion_target_speed 之间";
      return result;
    }

    // 路径新鲜度上限: <= 0 表示关闭监督, 正数上限 60 s 防止误填成毫秒
    if (new_motion_plan_timeout < 0.0 || new_motion_plan_timeout > 60.0) {
      result.successful = false;
      result.reason = "motion_plan_timeout 需在 0 ~ 60 秒之间 (0 表示关闭监督)";
      return result;
    }

    // A* 兜底规划器参数校验: <=0 合法 (表示跟随 motion_target_speed)
    if (new_astar_speed > kMotionMaxSpeed) {
      result.successful = false;
      result.reason = "astar_speed 需 <= 2 m/s (<=0 表示跟随 motion_target_speed)";
      return result;
    }

    if (new_astar_inflate_radius < 0.0 || new_astar_inflate_radius > 2.0) {
      result.successful = false;
      result.reason = "astar_inflate_radius 需在 0 ~ 2 m 之间";
      return result;
    }

    if (new_astar_obstacle_penalty < 0.0 || new_astar_obstacle_penalty > 100.0) {
      result.successful = false;
      result.reason = "astar_obstacle_penalty 需在 0 ~ 100 之间";
      return result;
    }

    if (new_astar_cost_reach < 0.0 || new_astar_cost_reach > 10.0) {
      result.successful = false;
      result.reason = "astar_cost_reach 需在 0 ~ 10 m 之间 (0 表示不产生邻近代价)";
      return result;
    }

    if (new_astar_path_spacing < 0.0 || new_astar_path_spacing > 5.0) {
      result.successful = false;
      result.reason = "astar_path_spacing 需在 0 ~ 5 m 之间 (0 表示不抽稀)";
      return result;
    }

    if (new_astar_replan_interval < 0.0 || new_astar_replan_interval > 10.0) {
      result.successful = false;
      result.reason = "astar_replan_interval 需在 0 ~ 10 秒之间 (0 表示每帧重算)";
      return result;
    }

    if (new_astar_replan_move_dist < 0.0 || new_astar_replan_move_dist > 5.0) {
      result.successful = false;
      result.reason = "astar_replan_move_dist 需在 0 ~ 5 m 之间";
      return result;
    }

    // 占点参数校验
    if (new_hold_point_radius <= 0.0 || new_hold_point_radius > 20.0) {
      result.successful = false;
      result.reason = "hold_point_radius 需在 0 ~ 20 m 之间";
      return result;
    }

    // <=0 合法: 表示跟随 motion_target_speed
    if (new_hold_point_speed > kMotionMaxSpeed) {
      result.successful = false;
      result.reason =
        "hold_point_speed 需 <= 2 m/s (<=0 表示跟随 motion_target_speed)";
      return result;
    }

    // 占点减速起始距离: <0 合法 (自动取常规的一半); =0 关闭; >0 必须 > 到点阈值
    if (new_hold_point_slow_radius > 0.0 &&
      new_hold_point_slow_radius <= state_.motion_goal_tolerance_)
    {
      result.successful = false;
      result.reason = "hold_point_slow_radius 需 <0 (自动) 或 > 到点阈值 "
        "(motion_goal_tolerance), 否则减速段为空";
      return result;
    }

    if (new_hold_point_standoff_scale < 1.0 ||
      new_hold_point_standoff_scale > 10.0)
    {
      result.successful = false;
      result.reason = "hold_point_standoff_scale 需在 1 ~ 10 之间 (>=1 保证硬性间距)";
      return result;
    }

    if (new_hold_point_recenter_deadband < 0.0 ||
      new_hold_point_recenter_deadband > 2.0)
    {
      result.successful = false;
      result.reason = "hold_point_recenter_deadband 需在 0 ~ 2 m 之间";
      return result;
    }

    const bool rate_changed =
      std::fabs(new_motion_rate_hz - state_.motion_rate_hz_) > 1e-6;

    // 基准图依赖栅格几何 (resolution/范围) 与膨胀量: 这些变了就必须重建
    int prev_baseline_dilate = 0;
    bool baseline_geometry_changed = false;
    {
      std::lock_guard<std::mutex> lock(state_.config_mutex_);
      prev_baseline_dilate = state_.config_.baseline_dilate;
      baseline_geometry_changed =
        std::fabs(new_config.resolution - state_.config_.resolution) > 1e-9 ||
        std::fabs(new_config.xmin - state_.config_.xmin) > 1e-9 ||
        std::fabs(new_config.ymin - state_.config_.ymin) > 1e-9 ||
        std::fabs(new_config.xmax - state_.config_.xmax) > 1e-9 ||
        std::fabs(new_config.ymax - state_.config_.ymax) > 1e-9;
    }

    {
      std::lock_guard<std::mutex> lock(state_.config_mutex_);
      state_.config_ = new_config;
      state_.config_changed_ = true;
      state_.cloud_preview_max_points_ = preview_max_points;
      state_.self_filtered_publish_rate_ = new_self_filtered_publish_rate;
      state_.self_filtered_max_points_ = new_self_filtered_max_points;
      state_.clear_ring_points_ = new_clear_ring_points;
      state_.clear_ring_radius_ = new_clear_ring_radius;
    }

    state_.can_enabled_ = new_can_enabled;

    {
      std::lock_guard<std::mutex> lock(state_.motion_mutex_);
      state_.motion_control_ = new_motion_control;
      state_.motion_vx_scale_ = new_motion_vx_scale;
      state_.motion_vy_scale_ = new_motion_vy_scale;
      state_.motion_rate_hz_ = new_motion_rate_hz;
      state_.motion_target_speed_ = new_motion_target_speed;
      state_.motion_lookahead_ = new_motion_lookahead;
      state_.motion_lookahead_speed_gain_ = new_motion_lookahead_speed_gain;
      state_.motion_lookahead_max_ = new_motion_lookahead_max;
      state_.motion_yaw_kp_ = new_motion_yaw_kp;
      state_.motion_goal_tolerance_ = new_motion_goal_tolerance;
      state_.motion_goal_check_tolerance_ = new_motion_goal_check_tolerance;
      state_.motion_goal_check_max_retry_ = new_motion_goal_check_max_retry;
      state_.motion_max_lateral_ = new_motion_max_lateral;
      state_.motion_plan_timeout_ = new_motion_plan_timeout;
      state_.motion_slow_radius_ = new_motion_slow_radius;
      state_.motion_min_speed_ = new_motion_min_speed;
      state_.motion_base_to_lidar_x_ = new_motion_base_to_lidar_x;
      state_.motion_base_to_lidar_y_ = new_motion_base_to_lidar_y;
      state_.astar_enabled_ = new_astar_enabled;
      state_.astar_speed_ = new_astar_speed;
      state_.astar_inflate_radius_ = new_astar_inflate_radius;
      state_.astar_obstacle_penalty_ = new_astar_obstacle_penalty;
      state_.astar_cost_reach_ = new_astar_cost_reach;
      state_.astar_path_spacing_ = new_astar_path_spacing;
      state_.astar_replan_interval_ = new_astar_replan_interval;
      state_.astar_replan_move_dist_ = new_astar_replan_move_dist;
      // 规划相关参数变化 -> 失效缓存, 下一帧按新参数重算
      state_.astar_cache_valid_ = false;
    }

    // 占点参数提交: 关闭占点时立即回到普通导航逻辑 (运动线程每帧读取该标志)
    if (new_hold_point_enabled != state_.hold_point_enabled_ ||
      std::fabs(new_hold_point_radius - state_.hold_point_radius_) > 1e-9 ||
      std::fabs(new_hold_point_speed - state_.hold_point_speed_) > 1e-9 ||
      std::fabs(new_hold_point_slow_radius - state_.hold_point_slow_radius_) > 1e-9 ||
      std::fabs(new_hold_point_standoff_scale - state_.hold_point_standoff_scale_) >
      1e-9 ||
      std::fabs(new_hold_point_recenter_deadband -
      state_.hold_point_recenter_deadband_) > 1e-9)
    {
      std::lock_guard<std::mutex> lock(state_.hold_point_mutex_);
      const bool was_enabled = state_.hold_point_enabled_;
      state_.hold_point_radius_ = new_hold_point_radius;
      state_.hold_point_speed_ = new_hold_point_speed;
      state_.hold_point_slow_radius_ = new_hold_point_slow_radius;
      state_.hold_point_standoff_scale_ = new_hold_point_standoff_scale;
      state_.hold_point_recenter_deadband_ = new_hold_point_recenter_deadband;
      state_.hold_point_enabled_ = new_hold_point_enabled;

      if (new_hold_point_enabled != was_enabled) {
        // 切换占点开关: 清空威胁记忆, 避免沿用上一段的过期仲裁结果
        state_.hold_point_threat_valid_ = false;
        RCLCPP_INFO(
          get_logger(),
          "占点模式 %s (占点中心=(%.2f, %.2f) m, 范围=%.2f m)",
          new_hold_point_enabled ? "已启用" : "已关闭",
          state_.hold_point_x_, state_.hold_point_y_, new_hold_point_radius);
      }
    }

    // 占点中心变更 (网页点击新的占点位置): 立即生效, 清空威胁记忆重新评估
    if (std::fabs(new_hold_point_x - state_.hold_point_x_) > 1e-9 ||
      std::fabs(new_hold_point_y - state_.hold_point_y_) > 1e-9)
    {
      std::lock_guard<std::mutex> lock(state_.hold_point_mutex_);
      state_.hold_point_x_ = new_hold_point_x;
      state_.hold_point_y_ = new_hold_point_y;
      state_.hold_point_threat_valid_ = false;
      RCLCPP_INFO(
        get_logger(),
        "占点中心已更新: (%.2f, %.2f) m",
        state_.hold_point_x_, state_.hold_point_y_);
    }

    // 追击参数提交: 开关/半径/速度等热更新
    if (new_chase_enabled != state_.chase_enabled_ ||
      std::fabs(new_chase_radius - state_.chase_radius_) > 1e-9 ||
      std::fabs(new_chase_deadband - state_.chase_deadband_) > 1e-9 ||
      std::fabs(new_chase_speed - state_.chase_speed_) > 1e-9 ||
      std::fabs(new_chase_lock_radius - state_.chase_lock_radius_) > 1e-9 ||
      std::fabs(new_chase_track_radius - state_.chase_track_radius_) > 1e-9)
    {
      std::lock_guard<std::mutex> lock(state_.chase_mutex_);
      const bool was_enabled = state_.chase_enabled_;
      state_.chase_radius_ = new_chase_radius;
      state_.chase_deadband_ = new_chase_deadband;
      state_.chase_speed_ = new_chase_speed;
      state_.chase_lock_radius_ = new_chase_lock_radius;
      state_.chase_track_radius_ = new_chase_track_radius;
      state_.chase_enabled_ = new_chase_enabled;

      if (new_chase_enabled != was_enabled) {
        RCLCPP_INFO(
          get_logger(),
          "追击模式 %s (环带半径=%.2f m, 锁定半径=%.2f m)",
          new_chase_enabled ? "已启用" : "已关闭",
          new_chase_radius, new_chase_lock_radius);
      }
    }

    // 追击目标点选变更 (网页点击新的目标位置): 标记需要重新锁定目标簇
    if (std::fabs(new_chase_pick_x - state_.chase_pick_x_) > 1e-9 ||
      std::fabs(new_chase_pick_y - state_.chase_pick_y_) > 1e-9)
    {
      std::lock_guard<std::mutex> lock(state_.chase_mutex_);
      state_.chase_pick_x_ = new_chase_pick_x;
      state_.chase_pick_y_ = new_chase_pick_y;
      // 重新锁定: 清空旧目标记忆与轨迹, 由追击主逻辑按新点就近锁定目标簇
      state_.chase_target_valid_ = false;
      state_.chase_track_.clear();
      RCLCPP_INFO(
        get_logger(),
        "追击目标点已更新: (%.2f, %.2f) m, 将按该点就近重新锁定目标",
        state_.chase_pick_x_, state_.chase_pick_y_);
    }

    if (rate_changed) {
      createMotionTimer();
    }

    // 锁定状态下改了影响基准的配置 (分辨率/范围/基准膨胀) 时必须重建基准,
    // 否则基准仍按旧几何索引, 判定会整体错位 -> 障碍识别失效
    if (state_.dynamic_obstacle_enabled_.load() &&
      (baseline_geometry_changed || new_config.baseline_dilate != prev_baseline_dilate))
    {
      dynamic_split_->buildStaticBaseline();
    }

    // io 层参数下发: 发布量化/开关参数统一推给 io 对象
    if (cloud_pub_) {
      nav::io::CloudPubParams cloud_params;
      cloud_params.preview_max_points = state_.cloud_preview_max_points_;
      cloud_params.self_filtered_publish_rate = state_.self_filtered_publish_rate_;
      cloud_params.self_filtered_max_points = state_.self_filtered_max_points_;
      cloud_params.clear_ring_points = state_.clear_ring_points_;
      cloud_params.clear_ring_radius = state_.clear_ring_radius_;
      cloud_params.mark_static_baseline =
        state_.dynamic_obstacle_mark_static_baseline_;
      cloud_pub_->setParams(cloud_params);
    }

    if (motion_pub_) {
      nav::io::MotionFrameParams motion_params;
      motion_params.vx_scale = state_.motion_vx_scale_;
      motion_params.vy_scale = state_.motion_vy_scale_;
      motion_params.control_value = state_.motion_control_;
      motion_params.can_enabled = state_.can_enabled_.load();
      motion_pub_->setParams(motion_params);
    }

    if (can_bus_) {
      can_bus_->configure(state_.can_interface_, state_.can_id_, state_.can_send_period_ms_);
    }

    RCLCPP_INFO(
      get_logger(),
      "参数已热更新: resolution=%.4f, zmin=%.3f, zmax=%.3f, "
      "dilate=%d, "
      "baseline_dilate=%d, self_filter_size=%.2f, "
      "history_duration=%.1f, history_min_hits=%d, "
      "motion(control=%d, speed=%.2f m/s, lookahead=%.2f m, rate=%.1f Hz)",
      new_config.resolution,
      new_config.zmin,
      new_config.zmax,
      new_config.dilate,
      new_config.baseline_dilate,
      new_config.self_filter_size,
      new_config.history_duration,
      new_config.history_min_hits,
      new_motion_control,
      new_motion_target_speed,
      new_motion_lookahead,
      new_motion_rate_hz);

    // 把最新参数推给 io 发布器: can_enabled / 速度量化系数 / 点云限流等
    //   原来只在构造时注入一次, `ros2 param set` 会返回"成功"但实际不生效
    //   (典型表现: 热打开 can_enabled 后仍然没有 CAN 报文 -> 车不动)。
    refreshPublisherParams();

    result.successful = true;
    result.reason = "参数更新成功";
    return result;
    // 职责: 参数热更新: 拷影子变量 -> 逐参数解析 -> 集中校验 -> 分锁提交 -> 按需重建定时器/静态基准 -> 汇总日志
  }

}  // namespace nav
