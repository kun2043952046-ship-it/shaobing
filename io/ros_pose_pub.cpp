#include "ros_pose_pub.hpp"

#include <utility>

#include "tf_math.hpp"

namespace nav::io
{

RosPosePublisher::RosPosePublisher(
  rclcpp::Clock::SharedPtr clock,
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher)
: clock_(std::move(clock)),
  publisher_(std::move(publisher))
{
}

void RosPosePublisher::publishPoseCorrection(
  const nav::tools::PoseCorrection & c)
{
  geometry_msgs::msg::PoseStamped correction;
  correction.header.stamp = clock_->now();
  correction.header.frame_id = "map";
  correction.pose.position.x = c.t[0];
  correction.pose.position.y = c.t[1];
  correction.pose.position.z = c.t[2];

  double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
  nav::tools::matrixToQuaternion(c.r, qx, qy, qz, qw);
  correction.pose.orientation.x = qx;
  correction.pose.orientation.y = qy;
  correction.pose.orientation.z = qz;
  correction.pose.orientation.w = qw;

  if (publisher_) {
    publisher_->publish(correction);
  }
}

}  // namespace nav::io
