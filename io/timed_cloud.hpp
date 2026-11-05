#pragma once

// 带时间戳的点云缓存 (历史图滑动窗元素)。
//   含 rclcpp::Time, 故放 io 层而不放 tools (tools 必须能脱离 ROS 编译)。

#include <memory>
#include <vector>

#include "rclcpp/time.hpp"
#include "types.hpp"

namespace nav::io
{

// 源码行 109-113 · TimedCloud
struct TimedCloud
{
  rclcpp::Time stamp;
  std::shared_ptr<const std::vector<nav::tools::Point>> points;
};

}  // namespace nav::io
