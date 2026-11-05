#include "grid_geom.hpp"

#include <cmath>
#include <cstddef>
#include <vector>

namespace nav::tools
{

bool computeMapSize(const Config & config, int & width, int & height)
{
  if (config.resolution <= 0.0) {
    return false;
  }

  const double width_f = (config.xmax - config.xmin) / config.resolution;
  const double height_f = (config.ymax - config.ymin) / config.resolution;

  width = static_cast<int>(std::ceil(width_f));
  height = static_cast<int>(std::ceil(height_f));

  if (width <= 0 || height <= 0) {
    return false;
  }

  const std::size_t pixel_count =
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height);

  constexpr std::size_t kMaxPixels = 200000000ULL;

  return pixel_count <= kMaxPixels;
}

FootprintBounds computeVehicleFootprint(
  const Config & config,
  bool odom_ok,
  double odom_x, double odom_y, double odom_yaw,
  double base_to_lidar_x, double base_to_lidar_y)
{
  FootprintBounds bounds;

  const double footprint_size = config.self_filter_size;

  if (!odom_ok || footprint_size <= 0.0) {
    return bounds;   // 无里程计 / <=0 表示关闭自过滤
  }

  const double cos_yaw = std::cos(odom_yaw);
  const double sin_yaw = std::sin(odom_yaw);
  const double base_x = odom_x -
    (cos_yaw * base_to_lidar_x - sin_yaw * base_to_lidar_y);
  const double base_y = odom_y -
    (sin_yaw * base_to_lidar_x + cos_yaw * base_to_lidar_y);

  // 车体为全向底盘, 车头朝向不影响车身方形包络, 故用世界系轴对齐正方形
  const double half = footprint_size * 0.5;

  bounds.valid = true;
  bounds.xmin = base_x - half;
  bounds.xmax = base_x + half;
  bounds.ymin = base_y - half;
  bounds.ymax = base_y + half;
  return bounds;
}

std::size_t clipCloudToMapBounds(std::vector<Point> & cloud, const Config & config)
{
  std::size_t write = 0;

  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const Point & point = cloud[i];

    const bool inside =
      point.x >= config.xmin && point.x < config.xmax &&
      point.y >= config.ymin && point.y < config.ymax;

    if (inside) {
      cloud[write++] = point;
    }
  }

  const std::size_t removed = cloud.size() - write;
  cloud.resize(write);
  return removed;
}

std::size_t filterVehicleFootprintPoints(
  std::vector<Point> & cloud, const FootprintBounds & bounds)
{
  if (!bounds.valid) {
    return 0;   // 无里程计/关闭自过滤: 不过滤
  }

  std::size_t write = 0;

  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const Point & point = cloud[i];

    const bool inside =
      point.x >= bounds.xmin && point.x <= bounds.xmax &&
      point.y >= bounds.ymin && point.y <= bounds.ymax;

    if (!inside) {
      cloud[write++] = point;
    }
  }

  const std::size_t removed = cloud.size() - write;
  cloud.resize(write);
  return removed;
}

void computeHoldBlockPose(
  double obs_x, double obs_y,
  double center_x, double center_y,
  double standoff,
  double & block_x, double & block_y)
{
  const double dx = center_x - obs_x;
  const double dy = center_y - obs_y;
  const double dist = std::hypot(dx, dy);

  if (dist <= 1e-6) {
    // 障碍与中心重合 (异常): 站位点退化为障碍所在处外侧
    block_x = obs_x + standoff;
    block_y = obs_y;
    return;
  }

  // 距障碍 standoff 处、朝中心方向
  const double ux = dx / dist;
  const double uy = dy / dist;
  // 若障碍离中心比站位间距还近, 则退到障碍"外侧" (背离中心) 避免与障碍重叠
  const double t = (dist > standoff) ? standoff : -standoff;

  block_x = obs_x + ux * t;
  block_y = obs_y + uy * t;
}

}  // namespace nav::tools
