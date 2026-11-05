#include "hold_point.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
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

HoldPointTask::HoldPointTask(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, AstarPlanner & astar_, MotionController & motion_, nav::io::RosPathPublisher & path_pub_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_)),
  astar_(astar_),
  motion_(motion_),
  path_pub_(path_pub_)
{
}


bool HoldPointTask::computeHoldPointCommand( const Config & config, int width, int height, double odom_x, double odom_y, double odom_yaw, double & vx, double & vy)
{    double center_x = 0.0;
    double center_y = 0.0;
    double radius = 1.50;
    double speed = -1.0;
    double slow_radius_cfg = -1.0;
    bool enabled = false;

    {
      std::lock_guard<std::mutex> lock(s_.hold_point_mutex_);
      enabled = s_.hold_point_enabled_;
      center_x = s_.hold_point_x_;
      center_y = s_.hold_point_y_;
      radius = s_.hold_point_radius_;
      speed = s_.hold_point_speed_;
      slow_radius_cfg = s_.hold_point_slow_radius_;
    }

    if (!enabled) {
      return false;
    }

    // 占点机动速度: s_.hold_point_speed_ <= 0 时跟随 s_.motion_target_speed_
    //   (与 Nav2 正常巡航速度保持一致), 否则用手动指定值。
    const double hold_cruise_speed =
      std::clamp((speed > 0.0) ? speed : s_.motion_target_speed_,
      0.0, kMotionMaxSpeed);

    // 占点减速起始距离: 比常规导航更短 (响应更快), 避免因控制/地图更新频率低
    //   而"刹不住"冲过站位点; 同时保留一小段缓冲, 避免全速硬停。
    //   slow_radius_cfg < 0 -> 自动: 取常规减速距离的一半 (但保证 > 到点阈值);
    //   = 0 -> 关闭; > 0 -> 手动值。
    double hold_slow_radius = slow_radius_cfg;

    if (hold_slow_radius < 0.0) {
      const double normal = effectiveSlowRadius(
        s_.motion_slow_radius_, hold_cruise_speed, s_.motion_goal_tolerance_);
      hold_slow_radius = std::max(
        s_.motion_goal_tolerance_ + 0.05, normal * 0.5);
    }

    // 车体中心 (雷达位姿 + 外参反推, 与 computeFollowCommand 同式)
    const double cos_yaw = std::cos(odom_yaw);
    const double sin_yaw = std::sin(odom_yaw);
    const double base_x = odom_x -
      (cos_yaw * s_.motion_base_to_lidar_x_ - sin_yaw * s_.motion_base_to_lidar_y_);
    const double base_y = odom_y -
      (sin_yaw * s_.motion_base_to_lidar_x_ + cos_yaw * s_.motion_base_to_lidar_y_);

    // ---- 1) 构建合并占据栅格 (与导航/A* 同源) ----
    std::vector<uint8_t> occupancy;

    astar_.buildMergedOccupancy(config, width, height, occupancy);

    // ---- 2) 提取范围内障碍簇 (不做任何速度/运动预测) ----
    std::vector<HoldObstacleCluster> obstacles =
      nav::tools::extractHoldObstacles(
      occupancy, config, width, height, center_x, center_y, radius,
      s_.astar_inflate_radius_);

    // ---- 3) 多目标仲裁: 取"到占点中心直线距离最近"的障碍优先拦截 ----
    //   完全基于当前几何位置, 不依赖任何移动预测; 距离最近的敌人威胁最大,
    //   优先抢占其与中心之间、尽可能贴近敌人的位置进行阻挡。
    bool threat_valid = false;
    HoldObstacleCluster threat;
    double threat_dist = std::numeric_limits<double>::max();

    for (const auto & cluster : obstacles) {
      const double dist = std::hypot(cluster.x - center_x, cluster.y - center_y);

      if (dist < threat_dist) {
        threat_dist = dist;
        threat = cluster;
        threat_valid = true;
      }
    }

    // ---- 4) 计算本帧期望到达点 ----
    double target_x = center_x;
    double target_y = center_y;
    bool blocking = false;
    double block_x = center_x;
    double block_y = center_y;

    if (threat_valid) {
      nav::tools::computeHoldBlockPose(
        threat.x, threat.y, center_x, center_y,
        s_.hold_point_standoff_scale_ * s_.astar_inflate_radius_,
        block_x, block_y);

      // 站位点自检: 站位点在"障碍 -> 中心"连线上、距障碍 standoff_scale * 硬性
      //   间距处。校验口径改为"点到点": 站位点到"除目标敌人以外"的最近占据格距离
      //   必须 >= 硬性间距。目标敌人本体被豁免 (它就在站位点前方 standoff 处, 若
      //   也计入判定则必然判失败 -> 与站位点定义自相矛盾)。这样既保证不撞墙/不撞
      //   其他障碍, 又能让站位点贴到硬性间距极限、尽可能顶住敌人。
      const double exempt_radius =
        s_.astar_inflate_radius_ + config.resolution * 1.5;

      if (nav::tools::isHoldPointClear(
          occupancy, config, width, height,
          block_x, block_y, s_.astar_inflate_radius_,
          threat.x, threat.y, exempt_radius))
      {
        target_x = block_x;
        target_y = block_y;
        blocking = true;
      } else {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 2000,
          "占点: 阻挡站位点 (%.2f, %.2f) 与旁观障碍间距不足 %.2f m, "
          "放弃本次阻挡, 退回占点中心驻守",
          block_x, block_y, s_.astar_inflate_radius_);
      }
    }

    // ---- 5) 前往期望到达点 (用跟随算法驱动, 复用 computeFollowCommand) ----
    //   把"期望到达点"包装成两点路径, 复用现有的前视点 + 到达判定逻辑; 但关闭
    //   接近终点的梯形减速 (见下方 disable_slowing), 全程按巡航速度顶上去。
    std::vector<Point> hold_plan;
    hold_plan.push_back(
      Point{static_cast<float>(base_x), static_cast<float>(base_y), 0.0F});
    hold_plan.push_back(
      Point{static_cast<float>(target_x), static_cast<float>(target_y), 0.0F});

    const double dist_to_target = std::hypot(
      target_x - base_x, target_y - base_y);

    // 回位死区: 无威胁且已在中心附近时不微调, 避免原地抖动
    double deadband = 0.08;

    {
      std::lock_guard<std::mutex> lock(s_.hold_point_mutex_);
      deadband = s_.hold_point_recenter_deadband_;
    }

    vx = 0.0;
    vy = 0.0;

    if (!blocking && dist_to_target <= deadband) {
      // 已在占点中心驻守且无威胁: 静止 (下发 0 速, 由调用方发帧)
      vx = 0.0;
      vy = 0.0;
    } else {
      const double cruise = hold_cruise_speed;
      // 到点为"到达期望点", 阈值取 s_.motion_goal_tolerance_ 与死区中较小者,
      //   保证阻挡能贴到站位点、回位能停进死区。
      //   第 8 参 hold_slow_radius: 占点用比常规更短的梯形减速 (默认常规的一半),
      //   既保留末段缓冲、避免因更新频率低而刹不住冲过站位点, 又不会像常规导航
      //   那样"早早开始磨蹭"而跟不上敌人。
      motion_.computeFollowCommand(
        hold_plan, odom_x, odom_y, odom_yaw, vx, vy, cruise, hold_slow_radius);
    }

    // ---- 6) 机动安全兜底: 若按此速度行进会撞上障碍, 直接急停 ----
    //   预判下一小步的位置 (按速度 * 一个控制周期), 用圆形口径检查硬性间距。
    //   这是"绝不碰撞"的最后一道保险: 上面所有几何计算若因地图更新滞后而失准,
    //   这里也会拦住。阻挡时豁免目标敌人本体 (站位点几何已保证与其保持硬性间距),
    //   否则会把"正常贴近敌人"误判为碰撞而抖动停车。
    {
      const double dt = 1.0 / std::max(1.0, s_.motion_rate_hz_);
      const double nx = base_x + (vx * cos_yaw - vy * sin_yaw) * dt;
      const double ny = base_y + (vx * sin_yaw + vy * cos_yaw) * dt;

      const double exempt_radius =
        blocking ? (s_.astar_inflate_radius_ + config.resolution * 1.5) : 0.0;
      const double obs_x = blocking ? threat.x : 0.0;
      const double obs_y = blocking ? threat.y : 0.0;

      if (!nav::tools::isHoldPointClearPath(
          occupancy, config, width, height,
          base_x, base_y, nx, ny, s_.astar_inflate_radius_,
          obs_x, obs_y, exempt_radius))
      {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 1000,
          "占点: 预判机动会侵入硬性间距 (%.2f m), 本帧停车以保证不碰撞",
          s_.astar_inflate_radius_);
        vx = 0.0;
        vy = 0.0;
      }
    }

    // ---- 7) 记录仲裁结果供网页展示 ----
    {
      std::lock_guard<std::mutex> lock(s_.hold_point_mutex_);
      s_.hold_point_threat_valid_ = threat_valid;
      s_.hold_point_threat_x_ = threat_valid ? threat.x : 0.0;
      s_.hold_point_threat_y_ = threat_valid ? threat.y : 0.0;
      s_.hold_point_threat_dist_ = threat_valid ? threat_dist : 0.0;
      s_.hold_point_block_x_ = block_x;
      s_.hold_point_block_y_ = block_y;
    }

    // ---- 8) 发布可视化 + 状态 (供网页绘制占点圈/连线/状态文字) ----
    path_pub_.publishHoldPointViz(center_x, center_y, target_x, target_y);

    return true;
  }


}  // namespace nav::tasks
