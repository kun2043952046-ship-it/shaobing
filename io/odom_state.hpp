#pragma once

// 里程计 + 雷达外参快照 (纯值类型)。
//   用途: 节点/ tasks 在持锁时把必要状态拷成一份 OdomState, 再传给 io 的发布函数;
//   这样 io 层不必反向依赖节点的成员变量与互斥量 (见 README "拆分风险点 1")。

#include "rclcpp/time.hpp"

namespace nav::io
{

struct OdomState
{
  bool valid{false};                    // odom_received_
  double x{0.0};                        // odom_x_   (雷达原点, map 系)
  double y{0.0};                        // odom_y_
  double yaw{0.0};                      // odom_yaw_
  double base_to_lidar_x{0.0};          // motion_base_to_lidar_x_
  double base_to_lidar_y{0.0};          // motion_base_to_lidar_y_
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};   // odom_stamp_
};

}  // namespace nav::io
