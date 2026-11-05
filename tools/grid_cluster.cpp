#include "grid_cluster.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace nav::tools
{

std::vector<HoldObstacleCluster> extractHoldObstacles(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double center_x,
  double center_y,
  double radius,
  double inflate_radius)
{
  std::vector<HoldObstacleCluster> clusters;

  if (occupancy.empty() || width <= 0 || height <= 0 ||
    config.resolution <= 0.0)
  {
    return clusters;
  }

  // 只关心"占点范围 + 硬性间距"内的障碍: 更远的障碍即使朝中心来也还有
  //   足够距离, 此刻不需要拦截, 避免无谓机动。
  const double reach = radius + std::max(0.0, inflate_radius);
  const double reach_sq = reach * reach;

  // 粗聚类: 按固定格步长扫描, 把相邻的占据格归并到同一个簇 (取质心)。
  //   采用"网格桶 + 桶内合并"的轻量做法, 复杂度 O(格数), 满足 100 Hz 线程。
  constexpr int kClusterStep = 2;   // 每隔多少格取一个样本点
  struct Bucket
  {
    double sx{0.0};
    double sy{0.0};
    double sw{0.0};
  };

  std::vector<Bucket> buckets;
  buckets.reserve(256);

  for (int iy = 0; iy < height; iy += kClusterStep) {
    for (int ix = 0; ix < width; ix += kClusterStep) {
      if (occupancy[static_cast<std::size_t>(iy) *
        static_cast<std::size_t>(width) +
        static_cast<std::size_t>(ix)] == 0)
      {
        continue;
      }

      const double wx = config.xmin + (ix + 0.5) * config.resolution;
      const double wy = config.ymin + (iy + 0.5) * config.resolution;
      const double dx = wx - center_x;
      const double dy = wy - center_y;

      if (dx * dx + dy * dy > reach_sq) {
        continue;
      }

      // 归并到最近的已有桶 (距离小于一个聚类半径即视为同一障碍)
      const double merge_r = std::max(config.resolution * kClusterStep * 1.5, 0.15);
      const double merge_r_sq = merge_r * merge_r;
      bool merged = false;

      for (auto & bucket : buckets) {
        const double cx = bucket.sx / bucket.sw;
        const double cy = bucket.sy / bucket.sw;
        const double ddx = wx - cx;
        const double ddy = wy - cy;

        if (ddx * ddx + ddy * ddy <= merge_r_sq) {
          bucket.sx += wx;
          bucket.sy += wy;
          bucket.sw += 1.0;
          merged = true;
          break;
        }
      }

      if (!merged) {
        buckets.push_back(Bucket{wx, wy, 1.0});
      }
    }
  }

  clusters.reserve(buckets.size());

  for (const auto & bucket : buckets) {
    if (bucket.sw <= 0.0) {
      continue;
    }
    HoldObstacleCluster cluster;
    cluster.x = bucket.sx / bucket.sw;
    cluster.y = bucket.sy / bucket.sw;
    clusters.push_back(cluster);
  }

  return clusters;
}

bool findNearestObstacleCluster(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double ref_x,
  double ref_y,
  double radius,
  double inflate_radius,
  double & out_x,
  double & out_y)
{
  std::vector<HoldObstacleCluster> clusters =
    extractHoldObstacles(
    occupancy, config, width, height, ref_x, ref_y, radius, inflate_radius);

  bool found = false;
  double best = std::numeric_limits<double>::max();

  for (const auto & cluster : clusters) {
    const double d = std::hypot(cluster.x - ref_x, cluster.y - ref_y);

    if (d <= radius && d < best) {
      best = d;
      out_x = cluster.x;
      out_y = cluster.y;
      found = true;
    }
  }

  return found;
}

}  // namespace nav::tools
