#pragma once

// map->odom 位姿修正量发布 (/pose_correction, PoseStamped)。

#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/publisher.hpp"

#include "types.hpp"

namespace nav::io
{

class RosPosePublisher
{
public:
  RosPosePublisher(
    rclcpp::Clock::SharedPtr clock,
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher);

  // 源码行 1342-1359 · publishPoseCorrection: 修正量转 PoseStamped 并发布
  void publishPoseCorrection(const nav::tools::PoseCorrection & c);

private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
};

}  // namespace nav::io
