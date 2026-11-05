#include "grid_clearance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nav::tools
{

bool isHoldPointClear(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double x, double y,
  double safe_dist,
  double obs_x, double obs_y, double exempt_radius)
{
  if (occupancy.empty() || width <= 0 || height <= 0 ||
    config.resolution <= 0.0)
  {
    return false;
  }

  const int cx = static_cast<int>(
    std::floor((x - config.xmin) / config.resolution));
  const int cy = static_cast<int>(
    std::floor((y - config.ymin) / config.resolution));

  if (cx < 0 || cx >= width || cy < 0 || cy >= height) {
    return false;
  }

  const int radius_cells = static_cast<int>(
    std::ceil(std::max(0.0, safe_dist) / config.resolution));
  const double exempt_sq = exempt_radius * exempt_radius;

  const int x0c = std::max(0, cx - radius_cells);
  const int x1c = std::min(width - 1, cx + radius_cells);
  const int y0c = std::max(0, cy - radius_cells);
  const int y1c = std::min(height - 1, cy + radius_cells);
  const int r_sq = radius_cells * radius_cells;

  for (int jy = y0c; jy <= y1c; ++jy) {
    for (int jx = x0c; jx <= x1c; ++jx) {
      const int ddx = jx - cx;
      const int ddy = jy - cy;

      if (ddx * ddx + ddy * ddy > r_sq) {
        continue;
      }

      if (occupancy[static_cast<std::size_t>(jy) *
        static_cast<std::size_t>(width) +
        static_cast<std::size_t>(jx)] == 0)
      {
        continue;
      }

      // 该占据格若属于被豁免的目标敌人 (落在障碍质心 exempt_radius 内), 跳过
      const double wx = config.xmin + (jx + 0.5) * config.resolution;
      const double wy = config.ymin + (jy + 0.5) * config.resolution;
      const double odx = wx - obs_x;
      const double ody = wy - obs_y;

      if (exempt_radius > 0.0 && odx * odx + ody * ody <= exempt_sq) {
        continue;
      }

      return false;
    }
  }

  return true;
}

bool isHoldPointClearPath(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double x0, double y0, double x1, double y1,
  double safe_dist,
  double obs_x, double obs_y, double exempt_radius)
{
  if (occupancy.empty() || width <= 0 || height <= 0 ||
    config.resolution <= 0.0)
  {
    return false;
  }

  const double length = std::hypot(x1 - x0, y1 - y0);
  const double step = std::max(config.resolution, std::max(0.0, safe_dist) * 0.5);
  const int samples = static_cast<int>(std::ceil(length / step)) + 1;
  const int max_samples = 4000;
  const int radius_cells = static_cast<int>(
    std::ceil(std::max(0.0, safe_dist) / config.resolution));
  const double exempt_sq = exempt_radius * exempt_radius;

  for (int s = 0; s < std::min(samples, max_samples); ++s) {
    const double t = (samples <= 1) ? 0.0 :
      static_cast<double>(s) / static_cast<double>(samples - 1);
    const double wx = x0 + (x1 - x0) * t;
    const double wy = y0 + (y1 - y0) * t;

    const int cx = static_cast<int>(
      std::floor((wx - config.xmin) / config.resolution));
    const int cy = static_cast<int>(
      std::floor((wy - config.ymin) / config.resolution));

    if (cx < 0 || cx >= width || cy < 0 || cy >= height) {
      return false;
    }

    const int x0c = std::max(0, cx - radius_cells);
    const int x1c = std::min(width - 1, cx + radius_cells);
    const int y0c = std::max(0, cy - radius_cells);
    const int y1c = std::min(height - 1, cy + radius_cells);
    const int r_sq = radius_cells * radius_cells;

    for (int jy = y0c; jy <= y1c; ++jy) {
      for (int jx = x0c; jx <= x1c; ++jx) {
        const int ddx = jx - cx;
        const int ddy = jy - cy;

        if (ddx * ddx + ddy * ddy > r_sq) {
          continue;
        }

        if (occupancy[static_cast<std::size_t>(jy) *
          static_cast<std::size_t>(width) +
          static_cast<std::size_t>(jx)] == 0)
        {
          continue;
        }

        if (exempt_radius > 0.0) {
          const double ox = config.xmin + (jx + 0.5) * config.resolution;
          const double oy = config.ymin + (jy + 0.5) * config.resolution;
          const double odx = ox - obs_x;
          const double ody = oy - obs_y;

          if (odx * odx + ody * ody <= exempt_sq) {
            continue;
          }
        }

        return false;
      }
    }
  }

  return true;
}

bool chaseLineClear(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double x0, double y0, double x1, double y1,
  double target_x, double target_y,
  double inflate_radius)
{
  const double exempt_radius = inflate_radius + config.resolution * 1.5;

  return isHoldPointClearPath(
    occupancy, config, width, height,
    x0, y0, x1, y1, inflate_radius,
    target_x, target_y, exempt_radius);
}

}  // namespace nav::tools
