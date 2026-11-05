#pragma once

// Nav2 ClearEntireCostmap 服务客户端: 异步清空局部/全局代价地图, 不阻塞渲染线程。

#include <memory>
#include <string>

#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "rclcpp/client.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node.hpp"

namespace nav::io
{

class Nav2ServiceClient
{
public:
  // enabled=false 时不创建客户端, clearCostmaps() 直接返回
  Nav2ServiceClient(
    rclcpp::Node & node,
    bool enabled,
    const std::string & local_service,
    const std::string & global_service);

  // 源码行 3317-3361 · clearCostmaps
  void clearCostmaps();

  bool enabled() const {return enabled_;}

private:
  using Client =
    rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr;

  void tryClear(const Client & client, const std::string & name);

  rclcpp::Logger logger_;
  bool enabled_{false};
  std::string local_service_;
  std::string global_service_;
  Client local_client_;
  Client global_client_;
};

}  // namespace nav::io
