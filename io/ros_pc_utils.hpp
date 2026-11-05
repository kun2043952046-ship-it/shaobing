#pragma once

// ROS 消息字段查询工具: 依赖 sensor_msgs, 所以留在 io 层 (tools 不许 include ROS)。

#include <string>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace nav::io
{

// 源码行 1217-1227 · hasField: 检查 PointCloud2 是否含指定字段名
inline bool hasField(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const std::string & field_name)
{
  for (const auto & field : cloud.fields) {
    if (field.name == field_name) {
      return true;
    }
  }
  return false;
}

}  // namespace nav::io
