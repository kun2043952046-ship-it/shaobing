#pragma once

// 带 ROS 类型的容器: 与 io/timed_cloud.hpp 同一判据——
//   只要用到 rclcpp::Time, 就放 io 层, 保证 tools 层可脱离 ROS 编译。

#include <vector>

#include "rclcpp/time.hpp"
#include "types.hpp"

namespace nav::io
{

// 追击目标轨迹条目: 时间戳 + 目标质心 + 该时刻簇的 3D 点云 (map 系)
//   源码行 7848-7854 · ChaseTrackPoint
struct ChaseTrackPoint
{
  rclcpp::Time stamp;
  double x{0.0};
  double y{0.0};
  std::vector<nav::tools::Point> cloud;   // 记录该时刻目标簇的 3D 点云 (map 系)
};

}  // namespace nav::io
