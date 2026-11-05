#include "ros_path_pub.hpp"

#include <cmath>
#include <utility>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace nav::io
{

RosPathPublisher::RosPathPublisher(
  rclcpp::Clock::SharedPtr clock,
  PathPublisher astar_plan_publisher,
  PathPublisher hold_point_viz_publisher,
  StringPublisher hold_point_status_publisher,
  PathPublisher chase_viz_publisher,
  StringPublisher chase_status_publisher,
  PathPublisher chase_track_publisher)
: clock_(std::move(clock)),
  astar_plan_publisher_(std::move(astar_plan_publisher)),
  hold_point_viz_publisher_(std::move(hold_point_viz_publisher)),
  hold_point_status_publisher_(std::move(hold_point_status_publisher)),
  chase_viz_publisher_(std::move(chase_viz_publisher)),
  chase_status_publisher_(std::move(chase_status_publisher)),
  chase_track_publisher_(std::move(chase_track_publisher))
{
}

void RosPathPublisher::publishAstarPlan(
  const std::vector<nav::tools::Point> & path)
{
  if (!astar_plan_publisher_) {
    return;
  }

  nav_msgs::msg::Path msg;
  msg.header.frame_id = "map";
  msg.header.stamp = clock_->now();
  msg.poses.reserve(path.size());

  for (const auto & point : path) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    msg.poses.push_back(pose);
  }

  astar_plan_publisher_->publish(msg);
}

void RosPathPublisher::publishHoldPointViz(
  double center_x, double center_y, double target_x, double target_y)
{
  if (!hold_point_viz_publisher_ ||
    hold_point_viz_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = "map";

  geometry_msgs::msg::PoseStamped center_pose;
  center_pose.header = path.header;
  center_pose.pose.position.x = center_x;
  center_pose.pose.position.y = center_y;
  center_pose.pose.orientation.w = 1.0;
  path.poses.push_back(center_pose);

  if (std::hypot(target_x - center_x, target_y - center_y) > 1e-3) {
    geometry_msgs::msg::PoseStamped target_pose;
    target_pose.header = path.header;
    target_pose.pose.position.x = target_x;
    target_pose.pose.position.y = target_y;
    target_pose.pose.orientation.w = 1.0;
    path.poses.push_back(target_pose);
  }

  hold_point_viz_publisher_->publish(path);
}

void RosPathPublisher::publishHoldPointStatus(const HoldPointStatus & status)
{
  if (!hold_point_status_publisher_ ||
    hold_point_status_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  const bool enabled = status.enabled;
  const double cx = status.x;
  const double cy = status.y;
  const double radius = status.radius;
  const bool threat_valid = status.threat_valid;
  const double tx = status.threat_x;
  const double ty = status.threat_y;
  const double tdist = status.threat_dist;

  std_msgs::msg::String msg;
  msg.data = "{";
  msg.data += "\"enabled\":" + std::string(enabled ? "true" : "false");
  msg.data += ",\"x\":" + std::to_string(cx);
  msg.data += ",\"y\":" + std::to_string(cy);
  msg.data += ",\"radius\":" + std::to_string(radius);
  msg.data += ",\"threat\":" + std::string(threat_valid ? "true" : "false");
  msg.data += ",\"threat_x\":" + std::to_string(tx);
  msg.data += ",\"threat_y\":" + std::to_string(ty);
  msg.data += ",\"threat_dist\":" + std::to_string(tdist);
  msg.data += "}";

  hold_point_status_publisher_->publish(msg);
}

void RosPathPublisher::publishChaseViz(
  bool has_target, double target_x, double target_y,
  double goal_x, double goal_y)
{
  if (!chase_viz_publisher_ ||
    chase_viz_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = "map";

  // 第 1 点 = 当前目标位置 (has_target=false 时跳过, 站点仍会发布)
  if (has_target) {
    geometry_msgs::msg::PoseStamped p0;
    p0.header = path.header;
    p0.pose.position.x = target_x;
    p0.pose.position.y = target_y;
    p0.pose.orientation.w = 1.0;
    path.poses.push_back(p0);
  }

  if (path.poses.empty() ||
    std::hypot(goal_x - target_x, goal_y - target_y) > 1e-3)
  {
    geometry_msgs::msg::PoseStamped p1;
    p1.header = path.header;
    p1.pose.position.x = goal_x;
    p1.pose.position.y = goal_y;
    p1.pose.orientation.w = 1.0;
    path.poses.push_back(p1);
  }

  chase_viz_publisher_->publish(path);
}

void RosPathPublisher::publishChaseStatus(const ChaseStatus & status)
{
  if (!chase_status_publisher_ ||
    chase_status_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  const bool enabled = status.enabled;
  const bool valid = status.valid;
  const double tx = status.target_x;
  const double ty = status.target_y;
  const double gx = status.goal_x;
  const double gy = status.goal_y;
  const double radius = status.radius;
  const double track_radius = status.track_radius;
  const std::size_t track_size = status.track_size;

  std_msgs::msg::String msg;
  msg.data = "{";
  msg.data += "\"enabled\":" + std::string(enabled ? "true" : "false");
  msg.data += ",\"valid\":" + std::string(valid ? "true" : "false");
  msg.data += ",\"target_x\":" + std::to_string(tx);
  msg.data += ",\"target_y\":" + std::to_string(ty);
  msg.data += ",\"goal_x\":" + std::to_string(gx);
  msg.data += ",\"goal_y\":" + std::to_string(gy);
  msg.data += ",\"radius\":" + std::to_string(radius);
  msg.data += ",\"track_radius\":" + std::to_string(track_radius);
  msg.data += ",\"track\":" + std::to_string(track_size);
  msg.data += "}";

  chase_status_publisher_->publish(msg);
}

void RosPathPublisher::publishChaseTrack(
  const std::vector<ChaseTrackPoint> & track)
{
  if (!chase_track_publisher_ ||
    chase_track_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = "map";

  for (const auto & p : track) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = p.x;
    pose.pose.position.y = p.y;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  chase_track_publisher_->publish(path);
}

}  // namespace nav::io
