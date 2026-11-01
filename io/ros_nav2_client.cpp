 void clearCostmaps()
  {
    if (!clear_costmap_on_history_reset_) {
      return;
    }

    const auto try_clear =
      [this](const rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr & client,
        const std::string & name)
      {
        if (!client) {
          return;
        }

        if (!client->service_is_ready()) {
          RCLCPP_WARN(
            get_logger(),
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
                get_logger(),
                "刷新历史图: 已清空代价地图 %s", name.c_str());
            } else {
              RCLCPP_WARN(
                get_logger(),
                "刷新历史图: 清空代价地图 %s 调用失败", name.c_str());
            }
          });
      };

    try_clear(clear_local_costmap_client_, clear_local_costmap_service_);
    try_clear(clear_global_costmap_client_, clear_global_costmap_service_);
    // 职责: 异步调用 Nav2 ClearEntireCostmap 清空局部/全局代价地图, 不阻塞渲染线程
  }