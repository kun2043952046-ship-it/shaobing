#pragma once

// 坐标变换 / 旋转表示相关纯函数。
//   本文件不含运动帧编解码(见 motion_codec.hpp)、不含配准打分(见 registration.hpp)。

#include <algorithm>
#include <cmath>
#include <vector>

#include "types.hpp"

namespace nav::tools
{

// 四元数 -> 行主序 3x3 旋转矩阵, 含归一化与退化时取单位阵
inline void quaternionToMatrix(
  double qx, double qy, double qz, double qw, double r[9])
{
  const double n = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);

  if (n < 1e-12) {
    const double identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::copy(identity, identity + 9, r);
    return;
  }

  const double x = qx / n;
  const double y = qy / n;
  const double z = qz / n;
  const double w = qw / n;

  r[0] = 1.0 - 2.0 * (y * y + z * z);
  r[1] = 2.0 * (x * y - w * z);
  r[2] = 2.0 * (x * z + w * y);
  r[3] = 2.0 * (x * y + w * z);
  r[4] = 1.0 - 2.0 * (x * x + z * z);
  r[5] = 2.0 * (y * z - w * x);
  r[6] = 2.0 * (x * z - w * y);
  r[7] = 2.0 * (y * z + w * x);
  r[8] = 1.0 - 2.0 * (x * x + y * y);
}

// 3x3 旋转矩阵 -> 四元数 (trace 分支法, 数值稳定)
inline void matrixToQuaternion(
  const double r[9],
  double & qx, double & qy, double & qz, double & qw)
{
  const double trace = r[0] + r[4] + r[8];

  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    qw = 0.25 * s;
    qx = (r[7] - r[5]) / s;
    qy = (r[2] - r[6]) / s;
    qz = (r[3] - r[1]) / s;
  } else if (r[0] > r[4] && r[0] > r[8]) {
    const double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
    qw = (r[7] - r[5]) / s;
    qx = 0.25 * s;
    qy = (r[1] + r[3]) / s;
    qz = (r[2] + r[6]) / s;
  } else if (r[4] > r[8]) {
    const double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
    qw = (r[2] - r[6]) / s;
    qx = (r[1] + r[3]) / s;
    qy = 0.25 * s;
    qz = (r[5] + r[7]) / s;
  } else {
    const double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
    qw = (r[3] - r[1]) / s;
    qx = (r[2] + r[6]) / s;
    qy = (r[5] + r[7]) / s;
    qz = 0.25 * s;
  }
}

// 从行主序 3x3 取纯 z 旋转偏航角
inline double yawFromMatrix(const double r[9])
{
  return std::atan2(r[3], r[0]);
}

// 角度归一化到 (-pi, pi]
inline double wrapAngle(double a)
{
  constexpr double kPi = 3.14159265358979323846;

  while (a > kPi) {
    a -= 2.0 * kPi;
  }

  while (a < -kPi) {
    a += 2.0 * kPi;
  }

  return a;
}

// 3x3 行主序矩阵相乘
inline void multiplyMatrix(
  const double a[9], const double b[9], double out[9])
{
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) {
        sum += a[i * 3 + k] * b[k * 3 + j];
      }
      out[i * 3 + j] = sum;
    }
  }
}

// 单点刚体变换 p_map = R * p + t (原地)
void transformPointByCorrection(Point & point, const PoseCorrection & c);

// map -> base_link: 先用里程计 + 外参反推车体中心, 再 R(-yaw) * (p - base)
//   全部依赖入参, 不再读节点成员; odom_ok=false 时返回 false 且不改 base_points。
bool transformToBaseLink(
  const std::vector<Point> & map_points,
  std::vector<Point> & base_points,
  bool odom_ok,
  double odom_x, double odom_y, double odom_yaw,
  double base_to_lidar_x, double base_to_lidar_y);

}  // namespace nav::tools
