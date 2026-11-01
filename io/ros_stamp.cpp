 rclcpp::Time pointCloudStamp()
  {
    constexpr double kTfStampMargin = 0.1;
    constexpr double kMaxOdomAge = 1.0;

    bool odom_ok = false;
    rclcpp::Time odom_stamp(0, 0, RCL_ROS_TIME);
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      odom_ok = odom_received_;
      odom_stamp = odom_stamp_;
    }

    const rclcpp::Time now = get_clock()->now();

    // 里程计掉线/长时间未更新: TF 同样不会有新数据, 退回 now() 并交给 Nav2 按现状丢弃
    if (!odom_ok || (now - odom_stamp).seconds() > kMaxOdomAge) {
      return now;
    }

    const rclcpp::Time stamp =
      odom_stamp - rclcpp::Duration::from_seconds(kTfStampMargin);

    // 里程计戳异常跳到未来时兜底, 绝不发出比 now() 更晚的戳
    return stamp < now ? stamp : now;
    // 职责: 生成 Nav2 安全时间戳: 最新里程计戳 - 0.1 s (避免 TF 外推到未来导致整帧被丢)
  }