#include "debug_log_file.hpp"

#include <filesystem>
#include <system_error>
#include <utility>

#include "rclcpp/logging.hpp"

namespace nav::io
{

DebugLogFile::DebugLogFile(rclcpp::Logger logger)
: logger_(std::move(logger))
{
}

bool DebugLogFile::init(
  bool enabled,
  const std::string & dir,
  bool pcd_enabled,
  int pcd_max_files)
{
  enabled_ = enabled;

  if (!enabled_) {
    RCLCPP_INFO(logger_, "调试日志: 已关闭 (debug_log_enabled=false)");
    return false;
  }

  std::error_code ec;
  std::filesystem::create_directories(dir, ec);

  if (ec) {
    RCLCPP_WARN(
      logger_,
      "调试日志: 创建目录失败 %s (%s), 调试日志关闭",
      dir.c_str(), ec.message().c_str());
    enabled_ = false;
    return false;
  }

  const std::string csv_path = dir + "/cloud_frames.csv";
  stream_.open(csv_path, std::ios::out | std::ios::trunc);

  if (!stream_) {
    RCLCPP_WARN(
      logger_, "调试日志: 无法打开 %s, 调试日志关闭", csv_path.c_str());
    enabled_ = false;
    return false;
  }

  stream_ <<
    "stamp,frame,raw,valid,self_filtered,queued,"
    "cx,cy,cz,xmin,xmax,ymin,ymax,zmin,zmax,anomaly\n";
  stream_.flush();

  RCLCPP_INFO(
    logger_,
    "调试日志: 已开启, 逐帧统计 -> %s, PCD 快照=%s (上限 %d 个)",
    csv_path.c_str(),
    pcd_enabled ? "开" : "关",
    pcd_max_files);
  return true;
}

}  // namespace nav::io
