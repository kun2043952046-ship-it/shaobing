#pragma once

// 占据栅格上的障碍聚类 (加权桶合并)。

#include <cstdint>
#include <vector>

#include "types.hpp"

namespace nav::tools
{

// 按固定步长扫描占据栅格, 在线聚类(加权桶)求障碍簇质心,
//   只保留 reach = radius + inflate_radius 范围内、且间距达标的簇
std::vector<HoldObstacleCluster> extractHoldObstacles(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double center_x,
  double center_y,
  double radius,
  double inflate_radius);

// 在 (ref_x,ref_y) 为圆心、radius 为半径内取最近障碍簇质心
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
  double & out_y);

}  // namespace nav::tools
