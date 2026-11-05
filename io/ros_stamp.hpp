#pragma once

// 点云时间戳: 由里程计戳回推 (odom 戳 - 0.1 s), 避免 Nav2 TF 外推到未来导致整帧被丢。

#include "rclcpp/clock.hpp"
#include "rclcpp/time.hpp"

#include "odom_state.hpp"

namespace nav::io
{

// 源码行 2384-2409 · pointCloudStamp
//   odom.valid=false 或里程计过旧时退回 clock.now() (此时 TF 同样没有新数据)。
rclcpp::Time pointCloudStamp(
  rclcpp::Clock & clock,
  const OdomState & odom);

}  // namespace nav::io
