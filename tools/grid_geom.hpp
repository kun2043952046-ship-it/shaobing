#pragma once

// 栅格的几何运算: 尺寸推导 / 车体方框 / 范围裁剪 / 点级自过滤 / 站位点。
//   全部通过入参获取里程计与配置, 不再读取节点成员。

#include <cstddef>
#include <vector>

#include "types.hpp"

namespace nav::tools
{

// 由 Config 的地图范围/分辨率算 width/height, 并校验像素总数上限
//   (失败原因由调用方记录日志, 本函数只返回 false)
bool computeMapSize(const Config & config, int & width, int & height);

// 由里程计位姿 + 外参 + self_filter_size 算出世界系轴对齐车体方框
//   odom_ok=false 或 self_filter_size<=0 时返回 valid=false
FootprintBounds computeVehicleFootprint(
  const Config & config,
  bool odom_ok,
  double odom_x, double odom_y, double odom_yaw,
  double base_to_lidar_x, double base_to_lidar_y);

// 按半开区间 [xmin,xmax) x [ymin,ymax) 就地裁剪点云, 返回丢弃点数
std::size_t clipCloudToMapBounds(std::vector<Point> & cloud, const Config & config);

// 点级自过滤: 丢弃落在车体方框(闭区间)内的本体点, 返回丢弃点数
std::size_t filterVehicleFootprintPoints(
  std::vector<Point> & cloud, const FootprintBounds & bounds);

// 沿"障碍 -> 中心"连线取距障碍 standoff 的阻挡站位点
void computeHoldBlockPose(
  double obs_x, double obs_y,
  double center_x, double center_y,
  double standoff,
  double & block_x, double & block_y);

}  // namespace nav::tools
