#pragma once

// map_server 风格 YAML 元数据落盘。

#include <string>

#include "rclcpp/logger.hpp"
#include "types.hpp"

namespace nav::io
{

// 源码行 6985-7021 · writeMapYaml
bool writeMapYaml(
  const std::string & path,
  const nav::tools::Config & config,
  const std::string & image_name,
  int width,
  int height,
  rclcpp::Logger logger);

}  // namespace nav::io
