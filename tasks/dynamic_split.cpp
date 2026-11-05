#include "dynamic_split.hpp"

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

DynamicSplitter::DynamicSplitter(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_))
{
}


void DynamicSplitter::splitDynamicObstacles( std::vector<Point> & cloud, std::vector<Point> & dynamic)
{    int width = 0;
    int height = 0;
    Config config;

    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      config = s_.config_;
    }

    if (!computeMapSize(config, width, height)) {
      return;
    }

    std::vector<uint8_t> baseline;
    {
      std::lock_guard<std::mutex> lock(s_.dynamic_mutex_);
      if (s_.static_obstacle_mask_.empty()) {
        return;
      }
      baseline = s_.static_obstacle_mask_;
    }

    const double resolution = config.resolution;
    const double xmin = config.xmin;
    const double ymin = config.ymin;

    const auto to_index = [&](double x, double y,
        std::size_t & index) -> bool
      {
        const int ix = static_cast<int>(std::floor((x - xmin) / resolution));
        const int iy = static_cast<int>(std::floor((y - ymin) / resolution));

        if (ix < 0 || ix >= width || iy < 0 || iy >= height) {
          return false;
        }

        index = static_cast<std::size_t>(iy) *
          static_cast<std::size_t>(width) +
          static_cast<std::size_t>(ix);
        return true;
      };

    std::size_t write = 0;
    std::size_t out_of_bounds = 0;

    for (std::size_t i = 0; i < cloud.size(); ++i) {
      const Point & point = cloud[i];
      std::size_t index = 0;

      // z 过滤与 accumulateCloud 保持一致 (高度范围外的点既不静态也不动态)
      if (point.z < config.zmin || point.z > config.zmax) {
        cloud[write++] = point;
        continue;
      }

      if (!to_index(point.x, point.y, index)) {
        // 地图范围外的点: 基准图里根本没有它的信息, 不能当作"静态环境"
        // 保留 (那会让范围外的障碍永远无法变绿), 一并判为动态障碍。
        // 注意 renderDynamicObstaclePgm 用同一套 accumulateCloud 过滤,
        // 范围外的点同样进不了动态栅格图, 故此处仍会提示用户扩大范围。
        dynamic.push_back(point);
        ++out_of_bounds;
        continue;
      }

      if (baseline[index] == 0) {
        dynamic.push_back(point);
        continue;
      }

      cloud[write++] = point;
    }

    cloud.resize(write);

    if (out_of_bounds > 0) {
      RCLCPP_WARN_THROTTLE(
        logger_,
        *clock_,
        5000,
        "动态障碍分离: %zu 个点在当前地图范围 [%.1f,%.1f]x[%.1f,%.1f] 之外, "
        "已按动态障碍处理 (请检查 xmin/xmax/ymin/ymax 设置)",
        out_of_bounds,
        config.xmin,
        config.xmax,
        config.ymin,
        config.ymax);
    }
    // 职责: 用冻结的静态基准掩码把"新出现的临时障碍点"从整帧中原地摘出
  }

void DynamicSplitter::subtractBaseline( const std::vector<Point> & cloud, std::vector<Point> & dynamic)
{    int width = 0;
    int height = 0;
    Config config;

    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      config = s_.config_;
    }

    if (!computeMapSize(config, width, height)) {
      return;
    }

    std::vector<uint8_t> baseline;
    {
      std::lock_guard<std::mutex> lock(s_.dynamic_mutex_);
      baseline = s_.static_obstacle_mask_;
    }

    if (baseline.empty()) {
      return;   // 未锁定: 不做扣除
    }

    const double resolution = config.resolution;
    const double xmin = config.xmin;
    const double ymin = config.ymin;

    const auto to_index = [&](double x, double y,
        std::size_t & index) -> bool
      {
        const int ix = static_cast<int>(std::floor((x - xmin) / resolution));
        const int iy = static_cast<int>(std::floor((y - ymin) / resolution));

        if (ix < 0 || ix >= width || iy < 0 || iy >= height) {
          return false;
        }

        index = static_cast<std::size_t>(iy) *
          static_cast<std::size_t>(width) +
          static_cast<std::size_t>(ix);
        return true;
      };

    dynamic.clear();
    dynamic.reserve(cloud.size());

    for (const auto & point : cloud) {
      // z 过滤与 accumulateCloud / splitDynamicObstacles 保持一致
      if (point.z < config.zmin || point.z > config.zmax) {
        continue;
      }

      std::size_t index = 0;

      // 地图范围外的点: 基准无信息 -> 视为动态 (与 splitDynamicObstacles 一致)
      if (!to_index(point.x, point.y, index)) {
        dynamic.push_back(point);
        continue;
      }

      // 落在基准占据格上的点 = 静态环境, 扣除; 其余即为动态障碍
      if (baseline[index] == 0) {
        dynamic.push_back(point);
      }
    }
    // 职责: 同判据但不改输入, 输出"整帧 - 基准占据"的动态点 (绿色层数据源)
  }

void DynamicSplitter::buildStaticBaseline()
{    std::deque<TimedCloud> history_copy;
    Config config;

    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      config = s_.config_;
    }

    {
      std::lock_guard<std::mutex> lock(s_.cloud_mutex_);
      history_copy = s_.history_;
    }

    int width = 0;
    int height = 0;

    if (!computeMapSize(config, width, height)) {
      return;
    }

    std::vector<uint8_t> occupancy(
      static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height), 0);
    std::vector<uint8_t> hit_counts(occupancy.size(), 0);

    std::size_t filtered_points = 0;

    for (const auto & timed_cloud : history_copy) {
      accumulateCloud(
        *timed_cloud.points, config, width, height, occupancy,
        filtered_points, &hit_counts);
    }

    const uint8_t min_hits = static_cast<uint8_t>(
      std::min(255, std::max(1, config.history_min_hits)));

    for (std::size_t index = 0; index < occupancy.size(); ++index) {
      occupancy[index] = hit_counts[index] >= min_hits ? 1 : 0;
    }

    // 若存在导入的成品图 (尺寸一致), 把其占据格并入静态基准: 这样即使只导入
    //   成品图 (没有点云队列), 锁定历史累计图后仍能正确区分静态环境与动态障碍。
    {
      std::lock_guard<std::mutex> lock(s_.imported_map_mutex_);

      if (s_.imported_map_valid_ &&
        s_.imported_map_width_ == width && s_.imported_map_height_ == height &&
        s_.imported_map_pixels_.size() == occupancy.size())
      {
        // 图像第 0 行在顶部 (y 轴翻转), 需与 occupancy 的 y 方向对齐
        for (int iy = 0; iy < height; ++iy) {
          const int image_row = height - 1 - iy;

          for (int ix = 0; ix < width; ++ix) {
            const std::size_t image_index =
              static_cast<std::size_t>(image_row) *
              static_cast<std::size_t>(width) +
              static_cast<std::size_t>(ix);
            const std::size_t occ_index =
              static_cast<std::size_t>(iy) *
              static_cast<std::size_t>(width) +
              static_cast<std::size_t>(ix);

            if (s_.imported_map_pixels_[image_index] == 0) {
              occupancy[occ_index] = 1;
            }
          }
        }
      }
    }

    // 车体自身点同样要从基准里扣除: 否则锁定瞬间车体占据的格会成为
    // 基准的"静态环境", 之后车开走、该处出现真实障碍时会被误判为静态
    clearVehicleFootprint(occupancy, config, width, height, s_.footprint(config));

    // 基准必须膨胀 (与主图/历史图渲染保持一致的保守度)。
    //   若不膨胀, 障碍靠近时其点云会落在"锁定前静态物体表面边缘处尚未被
    //   标记的空隙"上, 被误判成动态障碍是小事; 更常见的是反过来 ——
    //   障碍与静态物表面重叠/紧贴 (如推到桌边), 其点落在基准已占据格上,
    //   被判为静态 -> 近距离时绿色消失。膨胀让基准更宽, 保证"贴边障碍"
    //   仍能被识别为动态。膨胀量用 baseline_dilate (默认同 dilate)。
    const int baseline_dilate =
      config.baseline_dilate >= 0 ? config.baseline_dilate : config.dilate;

    if (baseline_dilate > 0) {
      Config baseline_config = config;
      baseline_config.dilate = baseline_dilate;
      applyDilate(
        baseline_config, width, height, occupancy, filtered_points);
      // 膨胀后补扣: 保证基准图中车体自身位置也是空的
      clearVehicleFootprint(occupancy, config, width, height, s_.footprint(config));
    }

    std::size_t baseline_hits = 0;

    for (const auto value : occupancy) {
      if (value != 0) {
        ++baseline_hits;
      }
    }

    // ---- 配准评分容差掩码 ----
    // 在原基准占据掩码上再膨胀 1 格, 得到"容差 = 基准膨胀(dilate) + 1 格"的评分掩码。
    //   原实现按"点恰好落在占据格才得分"评估, 容差只有 ±1 格 (0.03 m 网格下即
    //   ±0.03 m), 而搜索步长是 0.2 m(局部)/1.0 m(全局) —— 采样点几乎全部错过基准,
    //   最优分数退化为噪声, 修正量在粗格点间乱跳 (锁定后点云乱飘的根源之一)。
    //   这里一次性预膨胀, 评分仍是单次查表, 不增加每候选点的开销。
    std::vector<uint8_t> tolerance(occupancy.size(), 0);
    const std::size_t width_sz = static_cast<std::size_t>(width);
    const std::size_t height_sz = static_cast<std::size_t>(height);

    for (std::size_t iy = 0; iy < height_sz; ++iy) {
      for (std::size_t ix = 0; ix < width_sz; ++ix) {
        bool hit = false;

        for (int dy = -1; dy <= 1 && !hit; ++dy) {
          const long long ny = static_cast<long long>(iy) + dy;

          if (ny < 0 || ny >= static_cast<long long>(height_sz)) {
            continue;
          }

          for (int dx = -1; dx <= 1 && !hit; ++dx) {
            const long long nx = static_cast<long long>(ix) + dx;

            if (nx < 0 || nx >= static_cast<long long>(width_sz)) {
              continue;
            }

            if (occupancy[
                static_cast<std::size_t>(ny) * width_sz +
                static_cast<std::size_t>(nx)] != 0)
            {
              hit = true;
            }
          }
        }

        tolerance[iy * width_sz + ix] = hit ? 1 : 0;
      }
    }

    {
      std::lock_guard<std::mutex> lock(s_.dynamic_mutex_);
      s_.static_obstacle_mask_ = std::move(occupancy);
      s_.static_obstacle_tolerance_ = std::move(tolerance);
    }

    RCLCPP_INFO(
      logger_,
      "静态基准图已建立: %d x %d 栅格 (%.2f m/格), 历史帧 %zu, "
      "基准占据格 %zu; 此后新出现的障碍将判为动态障碍(绿色)",
      width,
      height,
      config.resolution,
      history_copy.size(),
      baseline_hits);
    // 职责: 锁定瞬间: 历史累积图按 history_min_hits 投票 + 并入成品图 + 扣车体 + baseline_dilate 膨胀 -> 基准栅格; 再膨胀 1 格得到配准评分容差掩码
  }


}  // namespace nav::tasks
