#pragma once

// 硬性间距自检: 点 / 线段与障碍栅格的最小净空判断。

#include <cstdint>
#include <vector>

#include "types.hpp"

namespace nav::tools
{

// 点级: 圆盘邻域 (半径 safe_dist) 内不得有未豁免的占据格
//   exempt_radius > 0 时, 落在 (obs_x,obs_y) 该半径内的占据格视为目标本体而跳过
bool isHoldPointClear(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double x, double y,
  double safe_dist,
  double obs_x, double obs_y, double exempt_radius);

// 线段级: 等间隔采样 (上限 4000 点) 后逐点判定
bool isHoldPointClearPath(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double x0, double y0, double x1, double y1,
  double safe_dist,
  double obs_x, double obs_y, double exempt_radius);

// 车体 -> 目标连线是否通畅 (豁免目标本体), 决定直连还是 A* 绕行
bool chaseLineClear(
  const std::vector<uint8_t> & occupancy,
  const Config & config,
  int width,
  int height,
  double x0, double y0, double x1, double y1,
  double target_x, double target_y,
  double inflate_radius);

}  // namespace nav::tools
