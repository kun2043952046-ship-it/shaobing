#include "ros_stamp.hpp"

namespace nav::io
{

rclcpp::Time pointCloudStamp(
  rclcpp::Clock & clock,
  const OdomState & odom)
{
  constexpr double kTfStampMargin = 0.1;
  constexpr double kMaxOdomAge = 1.0;

  const bool odom_ok = odom.valid;
  const rclcpp::Time odom_stamp = odom.stamp;

  const rclcpp::Time now = clock.now();

  // 里程计掉线/长时间未更新: TF 同样不会有新数据, 退回 now() 并交给 Nav2 按现状丢弃
  if (!odom_ok || (now - odom_stamp).seconds() > kMaxOdomAge) {
    return now;
  }

  const rclcpp::Time stamp =
    odom_stamp - rclcpp::Duration::from_seconds(kTfStampMargin);

  // 里程计戳异常跳到未来时兜底, 绝不发出比 now() 更晚的戳
  return stamp < now ? stamp : now;
}

}  // namespace nav::io
