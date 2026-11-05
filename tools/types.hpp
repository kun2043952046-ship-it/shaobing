#pragma once

// 纯数据类型: 不依赖 ROS / 不依赖 io, 供 tools / io / tasks 共用。
//   ChaseTrackPoint(含 rclcpp::Time) 不在此处, 见 io/track_types.hpp

#include <string>
#include <vector>

namespace nav::tools
{

// 点云基本单元
struct Point
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
};

// 路径跟随可视化快照 (原 lookahead_view_)
struct LookaheadView
{
  bool valid{false};
  double base_x{0.0};
  double base_y{0.0};
  double yaw{0.0};
  double target_x{0.0};
  double target_y{0.0};
  double vx{0.0};
  double vy{0.0};
  double lookahead{0.0};
  double dist_end{0.0};
};

// 建图配置 (原 struct Config)
struct Config
{
  double resolution{0.05};
  double zmin{-0.2};
  double zmax{0.5};
  int dilate{1};
  // 静态基准图膨胀量: 只在动态障碍模式用于生成 static_obstacle_mask_。
  //   <0 表示沿用 dilate; 正值可单独放大基准, 避免"障碍贴住静态物表面"
  //   时被误判为静态 (表现为近距离绿色消失)。
  int baseline_dilate{-1};
  // 车体自身自过滤正方形边长 (m): 以车体中心为中心, 该边长正方形内的
  //   已占据格一律视为车体本身并清除。<=0 关闭。
  double self_filter_size{1.0};
  double xmin{-20.0};
  double ymin{-20.0};
  double xmax{20.0};
  double ymax{20.0};
  std::string output;
  std::string history_output;
  double history_duration{300.0};
  int history_max_points_per_frame{5000};
  int history_min_hits{2};
};

// map -> odom 位姿修正 (刚体变换)
struct PoseCorrection
{
  double r[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};   // 行主序旋转
  double t[3] = {0.0, 0.0, 0.0};
  bool valid{false};
};

// 障碍簇世界系质心
struct HoldObstacleCluster
{
  double x{0.0};
  double y{0.0};
};

// 车体自过滤 AABB: valid / xmin / xmax / ymin / ymax
struct FootprintBounds
{
  bool valid{false};      // false: 无里程计或已关闭自过滤, 不做任何过滤
  double xmin{0.0};
  double xmax{0.0};
  double ymin{0.0};
  double ymax{0.0};
};

}  // namespace nav::tools
