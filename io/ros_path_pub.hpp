#pragma once

// 路径 / 状态 / 轨迹发布: A* 路径、占点可视化与状态、追击可视化与状态、目标历史轨迹。
//   io 只接受"路径点列 / 数值快照", 不接收 tasks 的状态机结构;
//   语义(何时发布、状态含义)留在 tasks, 序列化(Path / JSON 拼串)留在 io。

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/publisher.hpp"
#include "std_msgs/msg/string.hpp"

#include "track_types.hpp"
#include "types.hpp"

namespace nav::io
{

// 占点状态快照 (原 hold_point_* 成员, 由 tasks 持锁拷出)
struct HoldPointStatus
{
  bool enabled{false};        // hold_point_enabled_
  double x{0.0};              // hold_point_x_
  double y{0.0};              // hold_point_y_
  double radius{0.0};         // hold_point_radius_
  bool threat_valid{false};   // hold_point_threat_valid_
  double threat_x{0.0};       // hold_point_threat_x_
  double threat_y{0.0};       // hold_point_threat_y_
  double threat_dist{0.0};    // hold_point_threat_dist_
};

// 追击状态快照 (原 chase_* 成员, 由 tasks 持锁拷出)
struct ChaseStatus
{
  bool enabled{false};        // chase_enabled_
  bool valid{false};          // chase_target_valid_
  double target_x{0.0};       // chase_target_x_
  double target_y{0.0};       // chase_target_y_
  double goal_x{0.0};         // chase_goal_x_
  double goal_y{0.0};         // chase_goal_y_
  double radius{0.0};         // chase_radius_
  double track_radius{0.0};   // chase_track_radius_
  std::size_t track_size{0};  // chase_track_.size()
};

class RosPathPublisher
{
public:
  using PathPublisher = rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr;
  using StringPublisher = rclcpp::Publisher<std_msgs::msg::String>::SharedPtr;

  RosPathPublisher(
    rclcpp::Clock::SharedPtr clock,
    PathPublisher astar_plan_publisher,
    PathPublisher hold_point_viz_publisher,
    StringPublisher hold_point_status_publisher,
    PathPublisher chase_viz_publisher,
    StringPublisher chase_status_publisher,
    PathPublisher chase_track_publisher);

  // 源码行 4672-4694 · publishAstarPlan: A* 路径 -> nav_msgs/Path (map 系)
  void publishAstarPlan(const std::vector<nav::tools::Point> & path);

  // 源码行 5221-5251 · publishHoldPointViz: "占点中心 + 本帧期望点"两点 Path
  void publishHoldPointViz(
    double center_x, double center_y, double target_x, double target_y);

  // 源码行 5254-5296 · publishHoldPointStatus: 占点状态 JSON
  void publishHoldPointStatus(const HoldPointStatus & status);

  // 源码行 5674-5710 · publishChaseViz: "目标点 + 站位点"两点 Path
  void publishChaseViz(
    bool has_target, double target_x, double target_y,
    double goal_x, double goal_y);

  // 源码行 5713-5758 · publishChaseStatus: 追击状态 JSON
  void publishChaseStatus(const ChaseStatus & status);

  // 源码行 5761-5787 · publishChaseTrack: 目标历史轨迹 Path
  void publishChaseTrack(const std::vector<ChaseTrackPoint> & track);

private:
  rclcpp::Clock::SharedPtr clock_;

  PathPublisher astar_plan_publisher_;
  PathPublisher hold_point_viz_publisher_;
  StringPublisher hold_point_status_publisher_;
  PathPublisher chase_viz_publisher_;
  StringPublisher chase_status_publisher_;
  PathPublisher chase_track_publisher_;
};

}  // namespace nav::io
