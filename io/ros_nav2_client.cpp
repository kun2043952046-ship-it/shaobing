#include "ros_nav2_client.hpp"

#include <utility>

namespace nav::io
{

Nav2ServiceClient::Nav2ServiceClient(
  rclcpp::Node & node,
  bool enabled,
  const std::string & local_service,
  const std::string & global_service)
: logger_(node.get_logger()),
  enabled_(enabled),
  local_service_(local_service),
  global_service_(global_service)
{
  if (!enabled_) {
    return;
  }

  local_client_ = node.create_client<nav2_msgs::srv::ClearEntireCostmap>(
    local_service_);
  global_client_ = node.create_client<nav2_msgs::srv::ClearEntireCostmap>(
    global_service_);
}

void Nav2ServiceClient::tryClear(
  const Client & client,
  const std::string & name)
{
  if (!client) {
    return;
  }

  if (!client->service_is_ready()) {
    RCLCPP_WARN(
      logger_,
      "刷新历史图: 代价地图清空服务 %s 未就绪, 本次跳过 (红区可能残留)",
      name.c_str());
    return;
  }

  auto request =
    std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();

  client->async_send_request(
    request,
    [this, name](
      rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedFuture future)
    {
      if (future.valid()) {
        RCLCPP_INFO(
          logger_,
          "刷新历史图: 已清空代价地图 %s", name.c_str());
      } else {
        RCLCPP_WARN(
          logger_,
          "刷新历史图: 清空代价地图 %s 调用失败", name.c_str());
      }
    });
}

void Nav2ServiceClient::clearCostmaps()
{
  if (!enabled_) {
    return;
  }

  tryClear(local_client_, local_service_);
  tryClear(global_client_, global_service_);
}

}  // namespace nav::io
