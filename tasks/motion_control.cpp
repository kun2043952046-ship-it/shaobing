#include "motion_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "ros_pc_utils.hpp"

// 同层类 (互相调用需要完整定义)
#include "astar_planner.hpp"
#include "chase.hpp"
#include "cloud_pipeline.hpp"
#include "debug_log.hpp"
#include "dynamic_split.hpp"
#include "hold_point.hpp"
#include "map_io.hpp"
#include "map_render.hpp"
#include "motion_control.hpp"
#include "pose_correction.hpp"

namespace nav::tasks
{

// 过渡期: 原代码直接调用纯函数, 这里引入 tools 命名空间避免逐处限定
using namespace nav::tools;

MotionController::MotionController(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, nav::io::RosMotionPublisher & motion_pub_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_)),
  motion_pub_(motion_pub_)
{
}


bool MotionController::computeFollowCommand( const std::vector<Point> & plan, double odom_x, double odom_y, double odom_yaw, double & vx, double & vy, double cruise_speed_override, double slow_radius_override)
{    // 0) 先把雷达位姿换算到车体中心: 之后所有几何量 (到达判定/最近点/
    //    前视点/速度投影) 都在同一参考点 (车体中心) 下计算, 消除雷达原点
    //    与车体中心之间约 0.29 m 外参带来的选择偏差。
    //    !!! 方向极易搞反 (历史 bug): motion_base_to_lidar_{x,y} 的语义是
    //    "车体中心 -> 雷达原点" 的平移, 表达在车体系 —— 即"从车体中心出发
    //    走到雷达"的向量。因此从雷达位姿反推车体中心必须做【减法】:
    //        base = lidar_odom - R(yaw) * motion_base_to_lidar
    //    若误写成加法, 车体中心会被镜像到雷达另一侧 (偏差约 0.57 m),
    //    表现为: 前视点明明在正侧方 (应 vx=0, vy=V), 实际却输出斜向速度。
    //    其数值恰为 lidar_to_base_{x,y} (雷达系表达) 的反向量, 两种写法
    //    结果一致: base = odom + R(yaw)*lidar_to_base = odom - R(yaw)*base_to_lidar。
    const double cos_yaw = std::cos(odom_yaw);   // 车头航向 (与雷达水平朝向一致)
    const double sin_yaw = std::sin(odom_yaw);
    const double base_x = odom_x -
      (cos_yaw * s_.motion_base_to_lidar_x_ - sin_yaw * s_.motion_base_to_lidar_y_);
    const double base_y = odom_y -
      (sin_yaw * s_.motion_base_to_lidar_x_ + cos_yaw * s_.motion_base_to_lidar_y_);

    // 1) 路径末端距离: 用于到达判定与减速
    const double dx_end = plan.back().x - base_x;
    const double dy_end = plan.back().y - base_y;
    const double dist_end = std::hypot(dx_end, dy_end);

    if (dist_end <= s_.motion_goal_tolerance_) {
      RCLCPP_INFO(
        logger_,
        "已到达目标点, 距离 %.3f m <= 阈值 %.3f m, 停车",
        dist_end,
        s_.motion_goal_tolerance_);
      return true;
    }

    // 2) 最近点: 优先在车头前方半平面 (车体系 forward >= -容差) 内搜索,
    //    避免路径折返段/起点处的杂点抢占最近点; 前方无候选时退回全局最近点
    //    注意: 最近点搜索本身与 lookahead 无关 (见 2b 的前视点推进), 因此可
    //    先做最近点 -> 再算减速后的实际速度 speed -> 再由 speed 推自适应
    //    lookahead, 从而用"实际速度"而非巡航速度计算前视距离 (更准版)。
    //    允许路径点略越过正侧线 (约 5 cm), 保证贴着车体侧面的路径点仍算"前方"
    constexpr double kFrontSectorTolerance = 0.05;

    double best_dist = std::numeric_limits<double>::max();
    std::size_t nearest_index = 0;
    double front_best_dist = std::numeric_limits<double>::max();
    std::size_t front_nearest_index = 0;
    bool has_front = false;

    for (std::size_t i = 0; i < plan.size(); ++i) {
      const double dx = plan[i].x - base_x;
      const double dy = plan[i].y - base_y;
      const double d = std::hypot(dx, dy);

      if (d < best_dist) {
        best_dist = d;
        nearest_index = i;
      }

      if (dx * cos_yaw + dy * sin_yaw >= -kFrontSectorTolerance &&
        d < front_best_dist)
      {
        front_best_dist = d;
        front_nearest_index = i;
        has_front = true;
      }
    }

    if (has_front) {
      best_dist = front_best_dist;
      nearest_index = front_nearest_index;
    }

    // 3) 横向偏差保护: 偏差过大说明路径已失效 (被顶开/卡住)
    if (s_.motion_max_lateral_ > 0.0 &&
      best_dist > s_.motion_max_lateral_)
    {
      RCLCPP_WARN_THROTTLE(
        logger_,
        *clock_,
        2000,
        "偏离全局路径 %.3f m (上限 %.3f m), 停车等待重新规划",
        best_dist,
        s_.motion_max_lateral_);
      return true;
    }

    // 4) 目标速度: 接近终点时按剩余距离线性减速
    //    减速起始距离由目标速度决定 (默认 = 目标速度 × kSlowRadiusTime, 见
    //    effectiveSlowRadius): 速度越大越早开始减速; 参数 motion_slow_radius > 0
    //    时改用手动指定值。剩余距离在 [到点阈值, 减速起点] 区间内线性降速。
    //    巡航速度: 自建 A* 兜底路径按 s_.astar_speed_ 低速跟随 (cruise_speed_override>0),
    //    否则用 Nav2 路径的 s_.motion_target_speed_。
    const double speed_cmd = std::clamp(
      cruise_speed_override > 0.0 ? cruise_speed_override : s_.motion_target_speed_,
      0.0, 5.0);

    // 减速起始距离: slow_radius_override < 0 用默认 (s_.motion_slow_radius_ /
    //   由目标速度自动决定); >= 0 时用覆盖值 (0 = 关闭减速)。
    const double slow_radius = (slow_radius_override < 0.0) ?
      effectiveSlowRadius(
      s_.motion_slow_radius_, speed_cmd, s_.motion_goal_tolerance_) :
      slow_radius_override;

    double speed = speed_cmd;

    // 梯形减速: 剩余距离在 [到点阈值, 减速起点] 区间内线性降速。
    //   占点模式传入比常规更小的 slow_radius_override, 大幅缩短减速段 ——
    //   既保留末段缓冲、避免全速硬停 (更新频率低时容易冲过站位点), 又不会像
    //   常规导航那样"早早开始磨蹭"而跟不上敌人。
    if (slow_radius > s_.motion_goal_tolerance_ && dist_end < slow_radius) {
      const double ratio =
        (dist_end - s_.motion_goal_tolerance_) /
        (slow_radius - s_.motion_goal_tolerance_);
      speed = std::max(s_.motion_min_speed_, speed * ratio);
    }

    // 4b) 前视距离速度自适应: L = L_min + k * V (V 取上一步算出的实际速度)
    //     原理: 纯方向跟踪 (vx,vy 直接指向"车体中心 -> 前视点") 下, 小横向误差
    //     e 的一阶收敛时间常数 tau = L / V。固定 L 时高速段 tau 过小, 叠加执行
    //     延迟必然过冲 -> 表现为 S 型振荡; 让 L 随 V 线性增长可使 tau 恒定,
    //     全速度段阻尼比一致 (Pure Pursuit 标准做法)。此处用实际下发速度 (含
    //     减速段) 而非巡航速度: 接近终点减速时前视距离同步收缩, 到点更贴路径。
    //     s_.motion_lookahead_speed_gain_ = 0 时退化为固定前视距离。
    double lookahead = std::max(0.05, s_.motion_lookahead_);
    if (s_.motion_lookahead_speed_gain_ > 0.0) {
      lookahead += s_.motion_lookahead_speed_gain_ * std::clamp(speed, 0.0, 5.0);
    }
    if (s_.motion_lookahead_max_ > 0.0) {
      lookahead = std::min(lookahead, s_.motion_lookahead_max_);
    }

    // 4c) 前视点: 沿路径按弧长推进 —— 从最近点的弧长 s 出发, 取 s + lookahead
    //     对应的路径点。相比旧逻辑"第一个距离超过 lookahead 的点", 弧长推进
    //     保证前视点严格沿路径向前, 路径折回/弯曲/起点偏移时不会取到绕回段点。
    //     (原步骤 2b 前移至此, 以便用自适应后的 lookahead。)
    std::vector<double> cumulative(plan.size(), 0.0);
    for (std::size_t i = 1; i < plan.size(); ++i) {
      cumulative[i] = cumulative[i - 1] +
        std::hypot(plan[i].x - plan[i - 1].x, plan[i].y - plan[i - 1].y);
    }

    const double lookahead_s = cumulative[nearest_index] + lookahead;
    std::size_t lookahead_index = plan.size() - 1;
    for (std::size_t i = nearest_index; i < plan.size(); ++i) {
      if (cumulative[i] >= lookahead_s) {
        lookahead_index = i;
        break;
      }
    }

    // 5) 前视点位移 -> 车辆坐标系 (vx, vy)
    //    全向底盘 + 车头朝向保持不动: 速度矢量直接指向"车体中心 -> 前视点",
    //    因此 (vx, vy) 就是该单位矢量在车体系下的两个分量, 不再引入任何
    //    转向增益 (s_.motion_yaw_kp_ 不再参与速度计算)。
    //    此写法下点正前/正后/正左/正右时, 必有一轴严格为 0。
    //    雷达为"头朝地面"倒装 (绕其自身 X 轴旋转 180 度), 该旋转只翻转雷达
    //    的 Y/Z 轴: 水平方向上雷达 +X 依然指向车头, 故 odom_yaw 即车头航向。
    const double dx_t = plan[lookahead_index].x - base_x;
    const double dy_t = plan[lookahead_index].y - base_y;

    // 车体系投影: forward = 车头前方分量, left = 车辆左手边分量
    //   forward 轴 = ( cos_yaw,  sin_yaw)  —— 车头前方
    //   right  轴 = ( sin_yaw, -cos_yaw)  —— 前方轴顺时针 90 度, 车辆右手边
    //   left   轴 = (-sin_yaw,  cos_yaw)  —— 前方轴逆时针 90 度, 车辆左手边
    // !!! 横向分量的符号 (历史 bug, 极易搞反):
    //   运动帧协议与网页可视化统一约定 vy 以【车辆左手边】为正
    //   (见 LookaheadView 注释与网页 drawBodyFrame 绘制的 y 轴)。
    //   但里程计来自"头朝地面"倒装的雷达 —— 雷达绕自身 X 轴转 180 度,
    //   水平方向上其 +X 仍指向车头 (故 odom_yaw 可直接当车头航向), 而 +Y
    //   轴被翻转到【车辆右手边】。所以按 (sin,-cos) 投影得到的分量其实是
    //   "右手边/雷达 +Y" 分量, 直接当作 vy 下发会导致横向整体反号
    //   (目标在左却往右走)。这里必须取反得到车辆左手边分量。
    const double forward = dx_t * cos_yaw + dy_t * sin_yaw;
    const double veh_right = dx_t * sin_yaw - dy_t * cos_yaw;
    const double left = -veh_right;   // 雷达 +Y(右手边) -> 车体系 +Y(左手边)

    const double norm = std::hypot(forward, left);
    if (norm < 1e-6) {
      // 前视点与车体中心重合: 维持静止, 避免除零
      vx = 0.0;
      vy = 0.0;
    } else {
      // vx 可为负 => 正后方目标即真正后退 (车尾方向), 而非原地横移
      // 无倒车降速保护: 倒车时同样以目标速度行驶
      vx = speed * (forward / norm);
      vy = speed * (left / norm);
    }

    // 5b) 记录可视化状态 (供网页在规划路径上叠加前视点/速度矢量/车体系)
    {
      std::lock_guard<std::mutex> lock(s_.lookahead_mutex_);
      s_.lookahead_view_.valid = true;
      s_.lookahead_view_.base_x = base_x;
      s_.lookahead_view_.base_y = base_y;
      s_.lookahead_view_.yaw = odom_yaw;
      s_.lookahead_view_.target_x = plan[lookahead_index].x;
      s_.lookahead_view_.target_y = plan[lookahead_index].y;
      s_.lookahead_view_.vx = vx;
      s_.lookahead_view_.vy = vy;
      s_.lookahead_view_.lookahead = lookahead;
      s_.lookahead_view_.dist_end = dist_end;
    }

    return false;
    // 职责: 跟随核心: 外参反推车体中心 -> 到达判定 -> 前视半平面最近点 -> 横向偏差保护 -> 梯形减速 -> 速度自适应 lookahead -> 弧长推进取前视点 -> 投影成车体系 (vx,vy) -> 写前视可视化
  }

bool MotionController::computeAstarFollowCommand( const std::vector<Point> & plan, double odom_x, double odom_y, double odom_yaw, double & vx, double & vy)
{    const double cruise = std::clamp(
      nav::tools::resolveAstarSpeed(s_.astar_speed_, s_.motion_target_speed_), 0.0, kMotionMaxSpeed);
    return computeFollowCommand(
      plan, odom_x, odom_y, odom_yaw, vx, vy, cruise);
    // 职责: A* 兜底路径跟随薄壳: 解析巡航速度后转调 computeFollowCommand
  }

void MotionController::startMotion()
{    bool odom_ok = false;
    bool plan_ok = false;
    std::size_t plan_size = 0;
    bool goal_ok = false;
    double dist_end = 0.0;

    {
      std::lock_guard<std::mutex> lock(s_.motion_mutex_);
      odom_ok = s_.odom_received_;
      plan_ok = s_.motion_plan_received_;
      plan_size = s_.motion_plan_.size();
      goal_ok = s_.goal_received_;

      if (odom_ok && plan_ok && plan_size > 0) {
        dist_end = std::hypot(
          s_.motion_plan_.back().x - s_.odom_x_,
          s_.motion_plan_.back().y - s_.odom_y_);
      } else if (odom_ok && goal_ok) {
        // 无 /plan 但有 Web 目标点: 用目标点估算距离 (A* 兜底会接管)
        dist_end = std::hypot(s_.goal_x_ - s_.odom_x_, s_.goal_y_ - s_.odom_y_);
      }
    }

    if (!odom_ok) {
      s_.setMotionStatus("未开始: 未收到里程计 (/Odometry)");
      RCLCPP_WARN(logger_, "无法开始运动: 未收到里程计 (/Odometry)");
      return;
    }

    // 允许两种情况开始运动:
    //   (a) 已有可用 /plan (正常 Nav2 路径跟随);
    //   (b) 无 /plan 但有 Web 目标点 —— 用户"从障碍区开始导航"/刚进障碍区时,
    //       Nav2 会因起点落在障碍膨胀区内而规划失败, /plan 不会到来; 此时不应
    //       拒绝启动, 否则用户根本走不了。交给自建 A* 兜底规划器接管。
    const bool have_plan = plan_ok && plan_size >= 2;

    if (!have_plan && !goal_ok) {
      s_.setMotionStatus(
        "未开始: 没有 Nav2 /plan, 也没有网页目标点 (先在地图上点目标)");
      RCLCPP_WARN(
        logger_,
        "无法开始运动: 未收到有效的 Nav2 全局路径 (/plan), 也未收到 Web 目标点, "
        "请先在地图上点击目标点");
      return;
    }

    if (have_plan && dist_end <= s_.motion_goal_tolerance_) {
      {
        char buf[160];
        std::snprintf(
          buf, sizeof(buf),
          "未开始: 距目标 %.2f m 已在阈值 %.2f m 内, 无需运动",
          dist_end, s_.motion_goal_tolerance_);
        s_.setMotionStatus(buf);
      }
      RCLCPP_INFO(
        logger_,
        "当前位置距目标 %.3f m 已在阈值 %.3f m 内, 无需运动",
        dist_end,
        s_.motion_goal_tolerance_);
      motion_pub_.publishMotionFrame(false, 0.0, 0.0);
      return;
    }

    {
      std::lock_guard<std::mutex> lock(s_.motion_mutex_);
      s_.motion_active_ = true;
      s_.motion_waiting_ = false;
      // 新一次运动: 失效 A* 缓存, 首帧按最新障碍重新规划
      s_.astar_cache_valid_ = false;
      // 新一次运动: 清零"到达后位置校验"重试计数
      s_.motion_goal_check_retry_ = 0;
      s_.motion_goal_check_replan_ = false;
    }

    if (have_plan) {
      {
        char buf[160];
        std::snprintf(
          buf, sizeof(buf),
          "进行中: 跟随 Nav2 /plan (%zu 点), 距目标 %.2f m",
          plan_size, dist_end);
        s_.setMotionStatus(buf);
      }
      RCLCPP_INFO(
        logger_,
        "开始运动: 跟随全局路径 (%zu 点), 距目标 %.2f m, 目标速度 %.2f m/s",
        plan_size,
        dist_end,
        s_.motion_target_speed_);
    } else {
      {
        char buf[160];
        std::snprintf(
          buf, sizeof(buf),
          "进行中: 无 /plan, 由 A* 兜底驶向目标 (距目标 %.2f m)", dist_end);
        s_.setMotionStatus(buf);
      }
      RCLCPP_WARN(
        logger_,
        "开始运动: 暂无可用 Nav2 全局路径 (/plan), 交由自建 A* 兜底规划器接管 "
        "(驶向 Web 目标点, 距目标 %.2f m, 巡航 %.2f m/s); "
        "/plan 恢复后自动切回跟随 Nav2",
        dist_end,
        nav::tools::resolveAstarSpeed(s_.astar_speed_, s_.motion_target_speed_));
    }
    // 职责: 开始运动: 校验里程计与 /plan (无 plan 但有目标点时允许, 交给 A* 兜底), 置运动态
  }

void MotionController::stopMotion(const char * reason)
{    bool was_active = false;
    {
      std::lock_guard<std::mutex> lock(s_.motion_mutex_);
      was_active = s_.motion_active_;
      s_.motion_active_ = false;
      s_.motion_waiting_ = false;   // 真正停车时退出等待/兜底态
      // 真正停车: 退出"校验失败已改用 A* 重导航"态, 下次开始运动重新判断
      s_.motion_goal_check_replan_ = false;
      s_.motion_goal_check_retry_ = 0;
    }

    // 停车后不再有当前前视点: 网页随之隐藏前视点/速度矢量/车体系叠加层
    {
      std::lock_guard<std::mutex> lock(s_.lookahead_mutex_);
      s_.lookahead_view_.valid = false;
    }

    motion_pub_.publishMotionFrame(false, 0.0, 0.0);

    if (was_active) {
      if (reason != nullptr && reason[0] != '\0') {
        s_.setMotionStatus(std::string("已停止: ") + reason);
        RCLCPP_WARN(logger_, "已停止运动: %s", reason);
      } else {
        s_.setMotionStatus("已停止");
        RCLCPP_INFO(logger_, "已停止运动");
      }
    }
    // 职责: 停车: 清运动/等待/重规划标志, 作废前视可视化, 下发 0 速帧
  }


}  // namespace nav::tasks
