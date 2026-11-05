#pragma once

// 历史点云队列的自有二进制格式 (magic "RPGMCLD1" + 每帧 [时间戳, 点数, float32 xyz])。

#include <deque>
#include <string>

#include "rclcpp/logger.hpp"

#include "timed_cloud.hpp"

namespace nav::io
{

// 源码行 6839-6892 · writeHistoryCloudsBin
bool writeHistoryCloudsBin(
  const std::deque<TimedCloud> & history,
  const std::string & path,
  rclcpp::Logger logger);

// 源码行 6895-6975 · readHistoryCloudsBin
bool readHistoryCloudsBin(
  const std::string & path,
  std::deque<TimedCloud> & history,
  rclcpp::Logger logger);

}  // namespace nav::io
