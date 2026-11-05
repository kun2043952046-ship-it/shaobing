#include "grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace nav::tools
{

void accumulateCloud(
  const std::vector<Point> & cloud,
  const Config & config,
  int width,
  int height,
  std::vector<uint8_t> & occupancy,
  std::size_t & filtered_points,
  std::vector<uint8_t> * hit_counts)
{
  std::vector<std::size_t> frame_cells;
  if (hit_counts != nullptr) {
    frame_cells.reserve(cloud.size());
  }

  for (const auto & point : cloud) {
    if (point.z < config.zmin || point.z > config.zmax) {
      continue;
    }

    const int ix = static_cast<int>(
      std::floor(
        (static_cast<double>(point.x) - config.xmin) / config.resolution));
    const int iy = static_cast<int>(
      std::floor(
        (static_cast<double>(point.y) - config.ymin) / config.resolution));

    if (ix < 0 || ix >= width || iy < 0 || iy >= height) {
      continue;
    }

    const std::size_t index =
      static_cast<std::size_t>(iy) *
      static_cast<std::size_t>(width) +
      static_cast<std::size_t>(ix);

    ++filtered_points;

    if (hit_counts == nullptr) {
      occupancy[index] = 1;
      continue;
    }

    if (occupancy[index] == 0) {
      occupancy[index] = 1;
      frame_cells.push_back(index);
    }
  }

  if (hit_counts != nullptr) {
    for (const std::size_t index : frame_cells) {
      occupancy[index] = 0;

      if ((*hit_counts)[index] != 255U) {
        ++(*hit_counts)[index];
      }
    }
  }
}

void applyDilate(
  const Config & config,
  int width,
  int height,
  std::vector<uint8_t> & occupancy,
  std::size_t filtered_points)
{
  if (config.dilate <= 0) {
    return;
  }

  const int radius = config.dilate;
  const int radius_squared = radius * radius;

  std::vector<std::pair<int, int>> occupied_cells;
  // 统计滤波后真实占据格通常远少于累计命中点数, 预留量按栅格总数封顶
  occupied_cells.reserve(
    std::min<std::size_t>(
      filtered_points,
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height)));

  for (int iy = 0; iy < height; ++iy) {
    for (int ix = 0; ix < width; ++ix) {
      const std::size_t index =
        static_cast<std::size_t>(iy) *
        static_cast<std::size_t>(width) +
        static_cast<std::size_t>(ix);

      if (occupancy[index] != 0) {
        occupied_cells.emplace_back(ix, iy);
      }
    }
  }

  for (const auto & cell : occupied_cells) {
    const int sx = cell.first;
    const int sy = cell.second;

    const int x0 = std::max(0, sx - radius);
    const int x1 = std::min(width - 1, sx + radius);
    const int y0 = std::max(0, sy - radius);
    const int y1 = std::min(height - 1, sy + radius);

    for (int iy = y0; iy <= y1; ++iy) {
      for (int ix = x0; ix <= x1; ++ix) {
        const int dx = ix - sx;
        const int dy = iy - sy;

        if (dx * dx + dy * dy <= radius_squared) {
          occupancy[
            static_cast<std::size_t>(iy) *
            static_cast<std::size_t>(width) +
            static_cast<std::size_t>(ix)] = 1;
        }
      }
    }
  }
}

void occupancyToPixels(
  const std::vector<uint8_t> & occupancy,
  int width,
  int height,
  std::vector<uint8_t> & pixels)
{
  const std::size_t pixel_count =
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height);

  pixels.assign(pixel_count, 205);

  for (int iy = 0; iy < height; ++iy) {
    const int image_row = height - 1 - iy;

    for (int ix = 0; ix < width; ++ix) {
      const std::size_t source_index =
        static_cast<std::size_t>(iy) *
        static_cast<std::size_t>(width) +
        static_cast<std::size_t>(ix);

      const std::size_t target_index =
        static_cast<std::size_t>(image_row) *
        static_cast<std::size_t>(width) +
        static_cast<std::size_t>(ix);

      pixels[target_index] = occupancy[source_index] != 0 ? 0 : 205;
    }
  }
}

std::size_t clearVehicleFootprint(
  std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  const FootprintBounds & bounds)
{
  if (!bounds.valid) {
    return 0;
  }

  const int ix0 = static_cast<int>(
    std::floor((bounds.xmin - config.xmin) / config.resolution));
  const int ix1 = static_cast<int>(
    std::floor((bounds.xmax - config.xmin) / config.resolution));
  const int iy0 = static_cast<int>(
    std::floor((bounds.ymin - config.ymin) / config.resolution));
  const int iy1 = static_cast<int>(
    std::floor((bounds.ymax - config.ymin) / config.resolution));

  const int cx0 = std::max(0, std::min(ix0, ix1));
  const int cx1 = std::min(width - 1, std::max(ix0, ix1));
  const int cy0 = std::max(0, std::min(iy0, iy1));
  const int cy1 = std::min(height - 1, std::max(iy0, iy1));

  std::size_t cleared = 0;

  for (int iy = cy0; iy <= cy1; ++iy) {
    for (int ix = cx0; ix <= cx1; ++ix) {
      const std::size_t index =
        static_cast<std::size_t>(iy) *
        static_cast<std::size_t>(width) +
        static_cast<std::size_t>(ix);

      if (occupancy[index] != 0) {
        occupancy[index] = 0;
        ++cleared;
      }
    }
  }

  return cleared;
}

}  // namespace nav::tools
