#include "ros_cloud_pub.hpp"

#include <cmath>
#include <cstddef>
#include <utility>

#include "rclcpp/clock.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "grid_geom.hpp"
#include "ros_stamp.hpp"
#include "tf_math.hpp"

namespace nav::io
{

RosCloudPublisher::RosCloudPublisher(
  rclcpp::Clock::SharedPtr clock,
  Publisher preview_publisher,
  Publisher self_filtered_publisher,
  Publisher dynamic_obstacle_publisher,
  Publisher clear_ring_publisher)
: clock_(std::move(clock)),
  preview_publisher_(std::move(preview_publisher)),
  self_filtered_publisher_(std::move(self_filtered_publisher)),
  dynamic_obstacle_publisher_(std::move(dynamic_obstacle_publisher)),
  clear_ring_publisher_(std::move(clear_ring_publisher))
{
}

void RosCloudPublisher::setParams(const CloudPubParams & params)
{
  std::lock_guard<std::mutex> lock(params_mutex_);
  params_ = params;
}

CloudPubParams RosCloudPublisher::params() const
{
  std::lock_guard<std::mutex> lock(params_mutex_);
  return params_;
}

void RosCloudPublisher::publishCloudPreview(
  const std::vector<nav::tools::Point> & points)
{
  if (!preview_publisher_ ||
    preview_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  const std::size_t total = points.size();

  if (total == 0) {
    return;
  }

  const std::size_t max_points = static_cast<std::size_t>(
    std::max(1, params().preview_max_points));

  const std::size_t stride =
    (total + max_points - 1) / max_points;

  const std::size_t count =
    (total + stride - 1) / stride;

  sensor_msgs::msg::PointCloud2 preview_msg;
  preview_msg.header.stamp = clock_->now();
  preview_msg.header.frame_id = "map";
  preview_msg.height = 1;

  sensor_msgs::PointCloud2Modifier modifier(preview_msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(count);

  sensor_msgs::PointCloud2Iterator<float> iter_x(preview_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(preview_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(preview_msg, "z");

  for (std::size_t i = 0; i < total; i += stride) {
    *iter_x = points[i].x;
    *iter_y = points[i].y;
    *iter_z = points[i].z;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  preview_publisher_->publish(preview_msg);
}

void RosCloudPublisher::publishPointCloud(
  const Publisher & publisher,
  const std::vector<nav::tools::Point> & points,
  const std::string & frame_id,
  const OdomState & odom)
{
  if (!publisher || publisher->get_subscription_count() == 0) {
    return;
  }

  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = pointCloudStamp(*clock_, odom);
  msg.header.frame_id = frame_id;
  msg.height = 1;
  msg.is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());

  sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");

  for (const auto & point : points) {
    *iter_x = point.x;
    *iter_y = point.y;
    *iter_z = point.z;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  publisher->publish(msg);
}

void RosCloudPublisher::publishSelfFilteredCloud(
  const std::vector<nav::tools::Point> & points,
  const OdomState & odom)
{
  if (!self_filtered_publisher_ ||
    self_filtered_publisher_->get_subscription_count() == 0)
  {
    return;   // 无人订阅 (Nav2 未启动): 不做任何抽稀/打包开销
  }

  const CloudPubParams params = this->params();

  // 限频: <=0 表示不限频
  if (params.self_filtered_publish_rate > 0.0) {
    const rclcpp::Time now = clock_->now();
    const double min_period = 1.0 / params.self_filtered_publish_rate;

    if (self_filtered_last_publish_.nanoseconds() != 0 &&
      (now - self_filtered_last_publish_).seconds() < min_period)
    {
      return;
    }
    self_filtered_last_publish_ = now;
  }

  // 等间隔抽稀: 保留整帧的空间分布特征, 又控制单帧点数
  const int max_points = params.self_filtered_max_points;

  std::vector<nav::tools::Point> base_points;

  // 先把 map 系点云真实变换到 base_link 系 (Nav2 会把坐标当作 base_link 系数值,
  // 否则机器人位姿被施加两次, 整张点云搬到车体上并随航向旋转)。变换与抽稀同循环完成。
  if (nav::tools::transformToBaseLink(
      points, base_points,
      odom.valid, odom.x, odom.y, odom.yaw,
      odom.base_to_lidar_x, odom.base_to_lidar_y))
  {
    const std::size_t cap =
      max_points > 0 ? static_cast<std::size_t>(max_points) : 0;

    if (cap > 0 && base_points.size() > cap) {
      const std::size_t stride = (base_points.size() + cap - 1) / cap;
      std::vector<nav::tools::Point> sampled;
      sampled.reserve(cap + 1);

      for (std::size_t i = 0; i < base_points.size(); i += stride) {
        sampled.push_back(base_points[i]);
      }
      base_points.swap(sampled);
    }

    // 坐标与 frame_id 一致, Nav2 再做一次 TF 即回到 map 系正确位置
    publishPointCloud(self_filtered_publisher_, base_points, "base_link", odom);
    return;
  }

  // 无里程计: 无法反推车体中心, 退回 map 帧 (marking 仍正确, 仅 clearing 退化)
  const std::size_t cap =
    max_points > 0 ? static_cast<std::size_t>(max_points) : 0;

  if (cap > 0 && points.size() > cap) {
    const std::size_t stride = (points.size() + cap - 1) / cap;
    base_points.reserve(cap + 1);

    for (std::size_t i = 0; i < points.size(); i += stride) {
      base_points.push_back(points[i]);
    }
  } else {
    base_points = points;
  }

  publishPointCloud(self_filtered_publisher_, base_points, "map", odom);
}

void RosCloudPublisher::publishDynamicObstacleCloud(
  const std::vector<nav::tools::Point> & frame_points,
  const nav::tools::Config & config,
  const std::vector<std::uint8_t> & static_baseline,
  const OdomState & odom)
{
  if (!dynamic_obstacle_publisher_ ||
    dynamic_obstacle_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  const CloudPubParams params = this->params();
  // 冻结的静态基准 (历史累计图障碍) 是否并入 marking:
  //   true(默认) 保持原行为; false 时只发当帧动态点, 不再每帧重贴静态基准,
  //   可避免"基准重贴 + 射线打不到障碍背后 -> 阴影格永久残留成红区"。
  const bool mark_baseline = params.mark_static_baseline;
  const std::vector<std::uint8_t> & baseline = static_baseline;

  std::vector<nav::tools::Point> marking_points;
  marking_points.reserve(frame_points.size());

  for (const auto & point : frame_points) {
    if (point.z < config.zmin || point.z > config.zmax) {
      continue;
    }
    marking_points.push_back(point);
  }

  // 把锁定的累计历史图障碍 (冻结的静态基准) 也并入避障点云:
  //   baseline 与该帧点云同为 map 系、同一栅格几何, 直接按格中心取点。
  //   可由 dynamic_obstacle_mark_static_baseline=false 关闭 (见参数说明)。
  if (mark_baseline && !baseline.empty()) {
    int width = 0;
    int height = 0;

    if (nav::tools::computeMapSize(config, width, height) &&
      baseline.size() ==
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
    {
      for (int iy = 0; iy < height; ++iy) {
        for (int ix = 0; ix < width; ++ix) {
          const std::size_t index =
            static_cast<std::size_t>(iy) *
            static_cast<std::size_t>(width) +
            static_cast<std::size_t>(ix);

          if (baseline[index] == 0) {
            continue;
          }

          marking_points.push_back(
            nav::tools::Point{
              static_cast<float>(config.xmin +
              (static_cast<double>(ix) + 0.5) * config.resolution),
              static_cast<float>(config.ymin +
              (static_cast<double>(iy) + 0.5) * config.resolution),
              0.0F});
        }
      }
    }
  }

  if (marking_points.empty()) {
    return;
  }

  std::vector<nav::tools::Point> base_points;
  if (nav::tools::transformToBaseLink(
      marking_points, base_points,
      odom.valid, odom.x, odom.y, odom.yaw,
      odom.base_to_lidar_x, odom.base_to_lidar_y))
  {
    publishPointCloud(
      dynamic_obstacle_publisher_, base_points, "base_link", odom);
  } else {
    publishPointCloud(
      dynamic_obstacle_publisher_, marking_points, "map", odom);
  }
}

void RosCloudPublisher::publishClearRingCloud(const OdomState & odom)
{
  if (!clear_ring_publisher_ ||
    clear_ring_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  const CloudPubParams params = this->params();

  const int ring_points = params.clear_ring_points;
  const double radius = params.clear_ring_radius;

  if (ring_points <= 0 || radius <= 0.0) {
    return;   // 关闭该机制
  }

  std::vector<nav::tools::Point> ring;
  ring.reserve(static_cast<std::size_t>(ring_points));

  constexpr double kPi = 3.14159265358979323846;
  const double step = 2.0 * kPi / static_cast<double>(ring_points);

  for (int i = 0; i < ring_points; ++i) {
    const double angle = step * static_cast<double>(i);
    // Point 的字段是 float, 这里显式窄化避免 -Wnarrowing 警告
    ring.push_back(
      nav::tools::Point{
        static_cast<float>(radius * std::cos(angle)),
        static_cast<float>(radius * std::sin(angle)),
        0.0F});
  }

  publishPointCloud(clear_ring_publisher_, ring, "base_link", odom);
}

}  // namespace nav::io
