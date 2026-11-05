#include "map_io.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "ros_pc_utils.hpp"

// 同层类 (互相调用需要完整定义)
#include "astar_planner.hpp"
#include "chase.hpp"
#include "cloud_pipeline.hpp"
#include "debug_log.hpp"
#include "dynamic_split.hpp"
#include "hold_point.hpp"
#include "map_io.hpp"
#include "map_render.hpp"
#include "motion_control.hpp"
#include "pose_correction.hpp"

namespace nav::tasks
{

// 过渡期: 原代码直接调用纯函数, 这里引入 tools 命名空间避免逐处限定
using namespace nav::tools;

MapIo::MapIo(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, CloudPipeline & cloud_, DynamicSplitter & split_, nav::io::Nav2ServiceClient & nav2_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_)),
  cloud_(cloud_),
  split_(split_),
  nav2_(nav2_)
{
}


void MapIo::mergeImportedMap( std::vector<uint8_t> & pixels, int width, int height)
{    std::lock_guard<std::mutex> lock(s_.imported_map_mutex_);

    if (!s_.imported_map_valid_ ||
      s_.imported_map_width_ != width || s_.imported_map_height_ != height ||
      s_.imported_map_pixels_.size() != pixels.size())
    {
      return;
    }

    for (std::size_t index = 0; index < pixels.size(); ++index) {
      if (s_.imported_map_pixels_[index] == 0 && pixels[index] == 205) {
        pixels[index] = 0;
      }
    }
    // 职责: 导入图占据格叠加到当前像素(仅覆盖未知格)
  }

void MapIo::exportHistoryMap()
{    const std::string dir = s_.export_map_dir_;

    if (dir.empty()) {
      RCLCPP_ERROR(logger_, "导出目录为空, 请先设置 export_map_dir");
      return;
    }

    std::error_code ec;
    std::filesystem::create_directories(dir, ec);

    if (ec) {
      RCLCPP_ERROR(
        logger_, "创建导出目录失败: %s (%s)",
        dir.c_str(), ec.message().c_str());
      return;
    }

    // 拷贝历史点云队列 + 配置 (持锁), 避免边遍历边被写
    std::deque<TimedCloud> history_copy;
    Config config_copy;

    {
      std::lock_guard<std::mutex> lock(s_.cloud_mutex_);
      history_copy = s_.history_;
    }

    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      config_copy = s_.config_;
    }

    // ---- 1) 成品历史图 PGM ----
    int width = 0;
    int height = 0;

    if (!computeMapSize(config_copy, width, height)) {
      RCLCPP_ERROR(logger_, "导出失败: 地图尺寸非法");
      return;
    }

    std::vector<uint8_t> occupancy(
      static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height), 0);
    std::vector<uint8_t> hit_counts(occupancy.size(), 0);
    std::size_t filtered_points = 0;

    for (const auto & timed : history_copy) {
      if (timed.points) {
        accumulateCloud(
          *timed.points, config_copy, width, height,
          occupancy, filtered_points, &hit_counts);
      }
    }

    const uint8_t min_hits = static_cast<uint8_t>(
      std::min(255, std::max(1, config_copy.history_min_hits)));

    for (std::size_t index = 0; index < occupancy.size(); ++index) {
      occupancy[index] = hit_counts[index] >= min_hits ? 1 : 0;
    }

    applyDilate(config_copy, width, height, occupancy, filtered_points);

    std::vector<uint8_t> pixels;
    occupancyToPixels(occupancy, width, height, pixels);

    // 与网页显示保持一致: 若已导入过成品图, 一并叠加导出, 使"导出->导入"链路
    //   不丢失之前导入的静态底图。
    mergeImportedMap(pixels, width, height);

    const std::string pgm_path = dir + "/map.pgm";
    const std::string yaml_path = dir + "/map.yaml";
    const std::string bin_path = dir + "/map_clouds.bin";

    {
      std::ofstream file(pgm_path, std::ios::binary | std::ios::trunc);

      if (!file) {
        RCLCPP_ERROR(logger_, "无法创建导出 PGM: %s", pgm_path.c_str());
        return;
      }

      file << "P5\n" << width << " " << height << "\n" << "255\n";
      file.write(
        reinterpret_cast<const char *>(pixels.data()),
        static_cast<std::streamsize>(pixels.size()));

      if (!file.good()) {
        RCLCPP_ERROR(logger_, "写入导出 PGM 失败: %s", pgm_path.c_str());
        return;
      }
    }

    // ---- 2) YAML 元数据 ----
    if (!nav::io::writeMapYaml(
      yaml_path, config_copy, "map.pgm", width, height, logger_)) {
      return;
    }

    // ---- 3) 原始点云队列 ----
    if (!nav::io::writeHistoryCloudsBin(history_copy, bin_path, logger_)) {
      return;
    }

    RCLCPP_INFO(
      logger_,
      "历史累计图已导出到 %s (栅格=%dx%d, 帧数=%zu, 点数=%zu)",
      dir.c_str(), width, height, history_copy.size(), filtered_points);
    // 职责: 导出编排: 渲染历史图 + 写 PGM/YAML/BIN
  }

void MapIo::importHistoryMap()
{    const std::string dir = s_.import_map_dir_;

    if (dir.empty()) {
      RCLCPP_ERROR(logger_, "导入目录为空, 请先设置 import_map_dir");
      return;
    }

    Config config_copy;

    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      config_copy = s_.config_;
    }

    bool any_ok = false;

    // ---- 1) 成品图 PGM (作为导入底图; 尺寸若不匹配当前配置则按导入图尺寸显示) ----
    {
      const std::string pgm_path = dir + "/map.pgm";
      std::ifstream file(pgm_path, std::ios::binary);

      if (file) {
        std::string magic;
        int width = 0;
        int height = 0;
        int maxval = 0;
        file >> magic >> width >> height >> maxval;
        file.get();   // 消费头部后的单个空白字符

        if (magic == "P5" && width > 0 && height > 0 &&
          maxval > 0 && maxval <= 255)
        {
          std::vector<uint8_t> pixels(
            static_cast<std::size_t>(width) *
            static_cast<std::size_t>(height));

          file.read(
            reinterpret_cast<char *>(pixels.data()),
            static_cast<std::streamsize>(pixels.size()));

          if (file.good()) {
            std::lock_guard<std::mutex> lock(s_.imported_map_mutex_);
            s_.imported_map_pixels_ = std::move(pixels);
            s_.imported_map_width_ = width;
            s_.imported_map_height_ = height;
            s_.imported_map_valid_ = true;
            any_ok = true;

            RCLCPP_INFO(
              logger_,
              "已导入成品历史图: %s (栅格=%dx%d)",
              pgm_path.c_str(), width, height);
          } else {
            RCLCPP_ERROR(
              logger_, "导入 PGM 数据读取不完整: %s", pgm_path.c_str());
          }
        } else {
          RCLCPP_ERROR(
            logger_, "导入 PGM 头部非法: %s", pgm_path.c_str());
        }
      } else {
        RCLCPP_WARN(
          logger_, "未找到成品图 %s, 跳过 (仅导入点云队列)",
          pgm_path.c_str());
      }
    }

    // ---- 2) 原始点云队列 -> 重建 s_.history_ ----
    {
      const std::string bin_path = dir + "/map_clouds.bin";
      std::deque<TimedCloud> loaded;

      if (nav::io::readHistoryCloudsBin(bin_path, loaded, logger_)) {
        std::lock_guard<std::mutex> lock(s_.cloud_mutex_);
        s_.history_ = std::move(loaded);
        cloud_.pruneHistory(clock_->now());
        any_ok = true;

        RCLCPP_INFO(
          logger_,
          "已导入历史点云队列: %s (帧数=%zu, 后续将继续累积新点云)",
          bin_path.c_str(), s_.history_.size());
      } else {
        RCLCPP_WARN(
          logger_, "未找到/无法解析点云队列 %s, 跳过",
          bin_path.c_str());
      }
    }

    if (any_ok) {
      // 导入后重建动态障碍静态基准 (若已处于锁定态), 并清空 Nav2 红区,
      // 避免旧地图的红色代价区残留。
      if (s_.dynamic_obstacle_enabled_.load()) {
        split_.buildStaticBaseline();
      }
      nav2_.clearCostmaps();
      RCLCPP_INFO(logger_, "历史累计图导入完成");
    } else {
      RCLCPP_ERROR(logger_, "历史累计图导入失败: 目录中无有效文件 (%s)",
        dir.c_str());
    }
  }


}  // namespace nav::tasks
