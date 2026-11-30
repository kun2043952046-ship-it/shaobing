#pragma once

// 点云发布: 预览 / 自过滤(Nav2 clearing 源) / 动态障碍层 / 清除环。
//   发布器由节点装配区创建后传入, io 只负责打包与发布 (见 05_node.md 装配区)。
//   抽稀/限频/坐标变换后的发布动作, 对上只暴露 publish(points, ...)。

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/clock.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "odom_state.hpp"
#include "types.hpp"

namespace nav::io
{

// 由 params.yaml 的点云发布相关键填充
struct CloudPubParams
{
  int preview_max_points{2000};          // cloud_preview_max_points
  double self_filtered_publish_rate{0.0};  // self_filtered_publish_rate
  int self_filtered_max_points{0};       // self_filtered_max_points
  int clear_ring_points{0};              // clear_ring_points
  double clear_ring_radius{0.0};         // clear_ring_radius
  // 发布避障点云时是否并入"冻结的静态基准障碍" (dynamic_obstacle_mark_static_baseline)
  bool mark_static_baseline{true};
};

class RosCloudPublisher
{
public:
  using Publisher =
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;

  RosCloudPublisher(
    rclcpp::Clock::SharedPtr clock,
    Publisher preview_publisher,
    Publisher self_filtered_publisher,
    Publisher dynamic_obstacle_publisher,
    Publisher clear_ring_publisher);

  // 参数热更新 (parameterCallback 调用)
  void setParams(const CloudPubParams & params);

  CloudPubParams params() const;

  // 源码行 2323-2369 · publishCloudPreview: 等步长抽稀后发布预览 PointCloud2
  void publishCloudPreview(const std::vector<nav::tools::Point> & points);

  // 源码行 2412-2445 · publishPointCloud: 把点列打包成 PointCloud2 并发布
  void publishPointCloud(
    const Publisher & publisher,
    const std::vector<nav::tools::Point> & points,
    const std::string & frame_id,
    const OdomState & odom);

  // 源码行 2510-2578 · publishSelfFilteredCloud: 限频 + 抽稀 + 转 base_link 后发布
  void publishSelfFilteredCloud(
    const std::vector<nav::tools::Point> & points,
    const OdomState & odom);

  // 源码行 7346-7418 · publishDynamicObstacleCloud: 整帧 + 基准栅格取点 -> 避障点云
  void publishDynamicObstacleCloud(
    const std::vector<nav::tools::Point> & frame_points,
    const nav::tools::Config & config,
    const std::vector<std::uint8_t> & static_baseline,
    const OdomState & odom);

  // 源码行 7432-7469 · publishClearRingCloud: base_link 系环点, 让代价图沿射线清除旧红区
  //   (环点本身不需要变换, 仅时间戳沿用 pointCloudStamp 的 odom 口径)
  void publishClearRingCloud(const OdomState & odom);

private:
  rclcpp::Clock::SharedPtr clock_;

  Publisher preview_publisher_;
  Publisher self_filtered_publisher_;
  Publisher dynamic_obstacle_publisher_;
  Publisher clear_ring_publisher_;

  mutable std::mutex params_mutex_;
  CloudPubParams params_;

  rclcpp::Time self_filtered_last_publish_{0, 0, RCL_ROS_TIME};
};

}  // namespace nav::io
