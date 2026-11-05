#include "tf_math.hpp"

#include <cmath>
#include <cstddef>
#include <vector>

namespace nav::tools
{

void transformPointByCorrection(Point & point, const PoseCorrection & c)
{
  const double x = point.x;
  const double y = point.y;
  const double z = point.z;
  point.x = static_cast<float>(
    c.r[0] * x + c.r[1] * y + c.r[2] * z + c.t[0]);
  point.y = static_cast<float>(
    c.r[3] * x + c.r[4] * y + c.r[5] * z + c.t[1]);
  point.z = static_cast<float>(
    c.r[6] * x + c.r[7] * y + c.r[8] * z + c.t[2]);
}

bool transformToBaseLink(
  const std::vector<Point> & map_points,
  std::vector<Point> & base_points,
  bool odom_ok,
  double odom_x, double odom_y, double odom_yaw,
  double base_to_lidar_x, double base_to_lidar_y)
{
  if (!odom_ok) {
    return false;
  }

  const double cos_yaw = std::cos(odom_yaw);
  const double sin_yaw = std::sin(odom_yaw);
  const double base_x = odom_x -
    (cos_yaw * base_to_lidar_x - sin_yaw * base_to_lidar_y);
  const double base_y = odom_y -
    (sin_yaw * base_to_lidar_x + cos_yaw * base_to_lidar_y);

  base_points.resize(map_points.size());
  for (std::size_t i = 0; i < map_points.size(); ++i) {
    const double dx = map_points[i].x - base_x;
    const double dy = map_points[i].y - base_y;
    base_points[i].x = static_cast<float>(cos_yaw * dx + sin_yaw * dy);
    base_points[i].y = static_cast<float>(-sin_yaw * dx + cos_yaw * dy);
    base_points[i].z = map_points[i].z;
  }
  return true;
}

}  // namespace nav::tools
