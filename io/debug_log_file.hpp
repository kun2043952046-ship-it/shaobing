#pragma once

// 调试日志目录与逐帧统计 CSV 的初始化 (写 CSV 的行为在 tasks/debug_log)。

#include <fstream>
#include <string>

#include "rclcpp/logger.hpp"

namespace nav::io
{

class DebugLogFile
{
public:
  explicit DebugLogFile(rclcpp::Logger logger);

  // 源码行 824-864 · initDebugLog
  //   建目录 + 打开 cloud_frames.csv 写表头;
  //   返回 false 表示调试日志不可用 (内部已置为关闭), 调用方不要再写 CSV。
  bool init(
    bool enabled,
    const std::string & dir,
    bool pcd_enabled,
    int pcd_max_files);

  bool enabled() const {return enabled_;}

  std::ofstream & stream() {return stream_;}

private:
  rclcpp::Logger logger_;
  bool enabled_{false};
  std::ofstream stream_;
};

}  // namespace nav::io
