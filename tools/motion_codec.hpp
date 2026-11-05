#pragma once

// 运动指令编解码: 速度限幅 / 减速距离解析 / 12 位有符号量量化 / A* 速度解析。
//   与 CAN 帧打包(8 字节协议)分离: 协议位运算留在 io/can_bus 或 ros_motion_pub。

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "constants.hpp"

namespace nav::tools
{

// 速度保方向等比限幅: 峰值超 kMotionMaxSpeed 时两轴同比缩放
inline void limitMotionSpeed(double & vx, double & vy)
{
  const double peak = std::max(std::fabs(vx), std::fabs(vy));

  if (peak <= kMotionMaxSpeed || peak <= 0.0) {
    return;
  }

  const double ratio = kMotionMaxSpeed / peak;
  vx *= ratio;
  vy *= ratio;
}

// 减速起始距离: 手动值优先, 否则 max(阈值+0.05, kSlowRadiusTime*目标速度)
inline double effectiveSlowRadius(
  double slow_radius, double target_speed, double goal_tolerance)
{
  if (slow_radius > 0.0) {
    return slow_radius;
  }

  const double speed = std::clamp(target_speed, 0.0, 5.0);
  return std::max(goal_tolerance + 0.05, kSlowRadiusTime * speed);
}

// m/s -> 12 位有符号原始量: 就近量化 + ±2040 饱和 + &0x0FFF
inline uint16_t encodeMotionRaw(double value, double scale)
{
  const double s = (scale > 0.0) ? scale : kMotionSpeedScale;
  const double step = 1.0 / s;
  // 就近量化, 保证静止(0 m/s)时原始量严格为 0
  const long scaled = std::lround(value / step);
  // 兜底饱和: 防止 scale 参数被改小后原始量溢出 12 位
  const long raw = std::clamp(scaled, -kMotionRawLimit, kMotionRawLimit);
  return static_cast<uint16_t>(static_cast<int16_t>(raw) & 0x0FFF);
}

// A* 兜底速度解析: astar_speed <= 0 时回落到巡航速度, 并夹到 kMotionMaxSpeed
inline double resolveAstarSpeed(double astar_speed, double motion_target_speed)
{
  const double base = (astar_speed > 0.0) ? astar_speed : motion_target_speed;
  return std::clamp(base, 0.0, kMotionMaxSpeed);
}

}  // namespace nav::tools
