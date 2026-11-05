#pragma once

// 异常帧 PCD 快照落盘 (ASCII, 带时间戳文件名)。

#include <cstddef>
#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "types.hpp"

namespace nav::io
{

// 由 params.yaml 的 debug_pcd_* 键填充
struct DebugPcdOptions
{
  bool enabled{false};         // debug_pcd_enabled
  std::string dir{"log"};      // debug_log_dir
  int max_files{0};            // debug_pcd_max_files
};

// 源码行 867-909 · saveCloudPcd
//   把一帧点云写成 ascii PCD 快照; saved_count 为已存快照数 (调用方持有, 落盘成功则 +1)
bool saveCloudPcd(
  const std::vector<nav::tools::Point> & cloud,
  const std::string & tag,
  const rclcpp::Time & stamp,
  const DebugPcdOptions & options,
  std::size_t & saved_count);

}  // namespace nav::io
