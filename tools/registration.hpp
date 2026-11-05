#pragma once

// 2D 栅格配准打分 (原 estimatePoseCorrection 内部的 score_at lambda)。
//   只做"把采样点按 (x,y,yaw) 变换后查栅格, 统计命中率", 不含搜索策略。

#include <cstdint>
#include <vector>

#include "types.hpp"

namespace nav::tools
{

// 返回 true 表示样本量足够且 out_score 有效; considered < 40 时返回 false
bool scorePose(
  const std::vector<Point> & samples,
  const std::vector<uint8_t> & score_mask,
  const Config & config,
  int width,
  int height,
  double x, double y, double yaw,
  double & out_score);

}  // namespace nav::tools
