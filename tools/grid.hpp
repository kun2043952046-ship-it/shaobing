#pragma once

// 占据栅格基础运算: 点云入栅格 / 膨胀 / 转像素 / 清除车体方框。

#include <cstddef>
#include <cstdint>
#include <vector>

#include "types.hpp"

namespace nav::tools
{

// 单帧点云投影入占据栅格 (z 过滤), 支持"同帧只计一次"的命中计数模式
void accumulateCloud(
  const std::vector<Point> & cloud,
  const Config & config,
  int width,
  int height,
  std::vector<uint8_t> & occupancy,
  std::size_t & filtered_points,
  std::vector<uint8_t> * hit_counts = nullptr);

// 占据栅格圆形(方形核)膨胀指定格数
void applyDilate(
  const Config & config,
  int width,
  int height,
  std::vector<uint8_t> & occupancy,
  std::size_t filtered_points);

// 占据栅格 -> mono8 像素 (0=占据, 205=未知), 行序按 PGM 约定翻转
void occupancyToPixels(
  const std::vector<uint8_t> & occupancy,
  int width,
  int height,
  std::vector<uint8_t> & pixels);

// 栅格级清除: 车体方框内占据格一律置空, 返回清除的格数
std::size_t clearVehicleFootprint(
  std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  const FootprintBounds & bounds);

}  // namespace nav::tools
