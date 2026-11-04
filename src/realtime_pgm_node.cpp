 RealtimePgmNode()
  : Node("")
  {
    odom_subscription_ =

odom_subscription_ =
      create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(
        &RealtimePgmNode::odomCallback,
        this,
        std::placeholders::_1));

    plan_subscription_ =
      create_subscription<nav_msgs::msg::Path>(
      global_plan_topic_,
      10,
      std::bind(
        &RealtimePgmNode::planCallback,
        this,
        std::placeholders::_1));

    local_plan_subscription_ =
      create_subscription<nav_msgs::msg::Path>(
      local_plan_topic_,
      10,
      std::bind(
        &RealtimePgmNode::localPlanCallback,
        this,
        std::placeholders::_1));

    // Web 目标点: 网页点击目标时同时向该话题发一帧 map 系 PoseStamped,
    //   供自建 A* 兜底规划器作为终点 (Nav2 的 NavigateToPose 动作不暴露话题,
    //   本节点无法直接订阅, 故由网页额外发布一份)。
    if (!goal_pose_topic_.empty()) {
      goal_pose_subscription_ =
        create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_pose_topic_,
        10,
        std::bind(
          &RealtimePgmNode::goalPoseCallback,
          this,
          std::placeholders::_1));
    }

    // 自建 A* 路径发布 (供网页黄色叠加显示)
    if (!astar_plan_topic_.empty()) {
      astar_plan_publisher_ =
        create_publisher<nav_msgs::msg::Path>(astar_plan_topic_, 1);
    }

    // 占点可视化 (nav_msgs/Path, map 系): 供网页画占点圈/中心/拦截连线
    if (!hold_point_viz_topic_.empty()) {
      hold_point_viz_publisher_ =
        create_publisher<nav_msgs::msg::Path>(hold_point_viz_topic_, 1);
    }

    // 占点状态发布 (JSON, std_msgs/String): 供网页展示当前威胁/拦截状态
    if (!hold_point_status_topic_.empty()) {
      hold_point_status_publisher_ =
        create_publisher<std_msgs::msg::String>(hold_point_status_topic_, 1);
    }

    // 追击可视化 (nav_msgs/Path, map 系): 第 1 点=当前目标, 第 2 点=期望站位点
    if (!chase_viz_topic_.empty()) {
      chase_viz_publisher_ =
        create_publisher<nav_msgs::msg::Path>(chase_viz_topic_, 1);
    }

    // 追击状态发布 (JSON, std_msgs/String): 供网页展示目标/丢失/搜索状态
    if (!chase_status_topic_.empty()) {
      chase_status_publisher_ =
        create_publisher<std_msgs::msg::String>(chase_status_topic_, 1);
    }

    // 目标历史轨迹发布 (nav_msgs/Path, map 系): 供网页画目标运动轨迹线
    if (!chase_track_topic_.empty()) {
      chase_track_publisher_ =
        create_publisher<nav_msgs::msg::Path>(chase_track_topic_, 1);
    }

    createMotionTimer();

    // 降采样点云预览, 供网页查看器绘制可交互点云侧视图
    cloud_preview_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      cloud_preview_topic_, rclcpp::SensorDataQoS());

    // 持久化历史地图图像 (最近 history_duration 秒点云按帧投票累积)
    history_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>(history_image_topic_, 1);

    // 动态障碍 (可变障碍): 点云给 Nav2 obstacle_layer, 栅格图给网页绿色叠加
    dynamic_obstacle_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      dynamic_obstacle_topic_, rclcpp::SensorDataQoS());
    dynamic_obstacle_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>(
      dynamic_obstacle_image_topic_, 1);
    pose_correction_publisher_ =
      create_publisher<geometry_msgs::msg::PoseStamped>(
      pose_correction_topic_, rclcpp::QoS(10));

    // 外部修正输入 (apply_pose_correction=false 时生效): 订阅外部重定位节点
    //   (如 reloc_3d GICP) 发布的 map->odom 修正量, 仅内部使用 (不转发/不发布)。
    //   内部 2D 模式下本节点是该话题的发布者, 回调直接 return 忽略回环消息。
    pose_correction_sub_ =
      create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_correction_topic_, rclcpp::QoS(10),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        if (apply_pose_correction_) {
          return;
        }
        PoseCorrection c;
        quaternionToMatrix(
          msg->pose.orientation.x, msg->pose.orientation.y,
          msg->pose.orientation.z, msg->pose.orientation.w, c.r);
        c.t[0] = msg->pose.position.x;
        c.t[1] = msg->pose.position.y;
        c.t[2] = msg->pose.position.z;
        c.valid = true;
        std::lock_guard<std::mutex> lock(pose_correction_mutex_);
        pose_correction_ = c;
      });

    // 自过滤点云: 车体自过滤后的当前帧完整点云 (静态+动态), frame=base_link。
    // 供 Nav2 obstacle_layer 的 pointcloud 源开启 clearing 后做射线清除, 把旧红色
    // 残留格清成空闲 (动态障碍源只含"新出现的临时障碍", 点太少, 射线覆盖不足)。
    self_filtered_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      self_filtered_topic_, rclcpp::SensorDataQoS());
    self_filtered_last_publish_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

    // 清除射线点云: base_link 系一圈稀疏点, 供 nav2_params.yaml 里只开 clearing
    // 的 clear_ring 源做射线清除 (见 publishClearRingCloud)。
    clear_ring_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      clear_ring_topic_, rclcpp::SensorDataQoS());

    // Nav2 代价地图清空服务客户端: 刷新历史累计图时整张清空红区 (见
    // clearCostmaps)。服务端为同步实现, 故用异步调用 + 回调, 不阻塞渲染线程。
    clear_local_costmap_client_ =
      create_client<nav2_msgs::srv::ClearEntireCostmap>(
      clear_local_costmap_service_);
    clear_global_costmap_client_ =
      create_client<nav2_msgs::srv::ClearEntireCostmap>(
      clear_global_costmap_service_);

    cloud_subscription_ =
      create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(
        &RealtimePgmNode::cloudCallback,
        this,
        std::placeholders::_1));

    render_timer_ =
      create_wall_timer(
      std::chrono::milliseconds(render_period_ms_),
      std::bind(
        &RealtimePgmNode::renderTimerCallback,
        this));

    warn_timer_ =
      create_wall_timer(
      std::chrono::seconds(5),
      [this]() {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        if (!received_cloud_) {
          RCLCPP_WARN(
            get_logger(),
            "尚未收到点云，请检查话题: %s",
            cloud_topic_.c_str());
        }
      });

    RCLCPP_INFO(
      get_logger(),
      "实时 PGM 节点启动: topic=%s, output=%s, render_period=%d ms, "
      "cloud_preview=%s (max %d pts), history_image=%s (keep %.0f s, "
      "self_filtered=%s @%.1f Hz/max %d pts, CAN 直发=%s)",
      cloud_topic_.c_str(),
      initial_config.output.c_str(),
      render_period_ms_,
      cloud_preview_topic_.c_str(),
      cloud_preview_max_points_,
      history_image_topic_.c_str(),
      initial_config.history_duration,
      self_filtered_topic_.c_str(),
      self_filtered_publish_rate_,
      self_filtered_max_points_,
      can_enabled_.load() ? "开" : "关");

    RCLCPP_INFO(
      get_logger(),
      "清除射线点云: topic=%s, 环点数=%d (每 %.0f° 一个), 半径=%.2f m%s",
      clear_ring_topic_.c_str(),
      clear_ring_points_,
      clear_ring_points_ > 0 ? 360.0 / clear_ring_points_ : 0.0,
      clear_ring_radius_,
      (clear_ring_points_ > 0 && clear_ring_radius_ > 0.0) ?
      "" : " [已关闭]");

    RCLCPP_INFO(
      get_logger(),
      "刷新历史图清空代价区: %s, local=%s, global=%s",
      clear_costmap_on_history_reset_ ? "开" : "关",
      clear_local_costmap_service_.c_str(),
      clear_global_costmap_service_.c_str());

    printConfig(initial_config);

    initDebugLog();
    // 职责: 构造函数装配区: 创建 6 个订阅 / 12 个发布器 / 2 个定时器 / 2 个服务客户端 / 参数回调句柄
  }
  void printConfig(const Config & config)
  {
    RCLCPP_INFO(
      get_logger(),
      "当前配置: resolution=%.4f, zmin=%.3f, zmax=%.3f, dilate=%d, "
      "baseline_dilate=%d, self_filter_size=%.2f m",
      config.resolution,
      config.zmin,
      config.zmax,
      config.dilate,
      config.baseline_dilate,
      config.self_filter_size);

    RCLCPP_INFO(
      get_logger(),
      "地图范围: x=[%.2f, %.2f], y=[%.2f, %.2f]",
      config.xmin,
      config.xmax,
      config.ymin,
      config.ymax);

    RCLCPP_INFO(
      get_logger(),
      "历史地图: 保留 %.1f s, 最低命中帧数=%d, 每帧上限=%d, "
      "image=%s, 输出=%s",
      config.history_duration,
      config.history_min_hits,
      config.history_max_points_per_frame,
      history_image_topic_.c_str(),
      config.history_output.c_str());

    RCLCPP_INFO(
      get_logger(),
      "位姿修正 (锁定历史图后生效): 来源=%s, topic=%s, 评分容差=基准膨胀+1 格, "
      "局部搜索 ±%.1f m / ±15° (步长 0.2 m) + 格级细化, "
      "全局兜底 ±%.1f m / ±180° (连续失败 %d 帧后触发, 最少间隔 %.1f s), "
      "分数阈值=%.2f, 单帧上限=%.2f m, EMA alpha=%.2f, 滞回增益=%.2f",
      apply_pose_correction_ ?
        "本节点 2D 栅格配准 (估计并发布)" : "外部节点 (订阅 /pose_correction)",
      pose_correction_topic_.c_str(),
      pose_correction_local_range_m_,
      pose_correction_global_range_m_,
      pose_correction_global_trigger_fails_,
      pose_correction_global_period_sec_,
      pose_correction_score_min_,
      pose_correction_max_delta_m_,
      pose_correction_ema_alpha_,
      pose_correction_score_gain_);

    RCLCPP_INFO(
      get_logger(),
      "导航运动控制: 下发话题=%s (CAN 0xFF 对应 8 字节: "
      "bit0=control/bit1=shoot/tar_yaw/tar_pitch/vx12/vy12), "
      "里程计=%s, 全局路径=%s (%.1f s 未更新即进入等待态%s), "
      "局部路径=%s (超时 %.2f s 后回退全局), "
      "目标速度=%.2f m/s, 前视距离=%.2f m "
      "(自适应增益=%.2f, 上限=%.2f m), "
      "到点阈值=%.2f m, 减速起始距离=%.2f m%s, 下发频率=%.1f Hz, "
      "到达校验=%s (阈值=%.2f m, 最多重试=%d 次), "
      "A*兜底=%s (跟随速度=%.2f m/s, 硬性间距=%.2f m, 软性避让范围=%.2f m, "
      "失败则停车并保持重试)",
      motion_topic_.c_str(),
      odom_topic_.c_str(),
      global_plan_topic_.c_str(),
      motion_plan_timeout_,
      motion_plan_timeout_ > 0.0 ? "" : " [监督已关闭]",
      local_plan_topic_.c_str(),
      local_plan_timeout_,
      motion_target_speed_,
      motion_lookahead_,
      motion_lookahead_speed_gain_,
      motion_lookahead_max_,
      motion_goal_tolerance_,
      effectiveSlowRadius(
        motion_slow_radius_, motion_target_speed_, motion_goal_tolerance_),
      (motion_slow_radius_ > 0.0) ? " (手动指定)" : " (由目标速度自动决定)",
      motion_rate_hz_,
      (motion_goal_check_tolerance_ > 0.0) ? "已开启" :
      "未开启 (motion_goal_check_tolerance<=0)",
      motion_goal_check_tolerance_,
      motion_goal_check_max_retry_,
      astar_enabled_ ? "已开启" : "未开启 (astar_enabled=false)",
      resolveAstarSpeed(),
      astar_inflate_radius_,
      astar_cost_reach_);

    RCLCPP_INFO(
      get_logger(),
      "SocketCAN 直发: %s, 接口=%s, ID=0x%03X, 限频周期=%d ms "
      "(candump -t d %s,%03X:7FF 查看)",
      can_enabled_.load() ? "已开启" : "未开启 (can_enabled=false)",
      can_interface_.c_str(),
      can_id_,
      can_send_period_ms_,
      can_interface_.c_str(),
      can_id_);
    // 职责: 把全部生效配置打印到日志 (含话题名与 CAN 状态)
  }
  void createMotionTimer()
  {
    if (motion_timer_) {
      motion_timer_->cancel();
    }

    double rate = 100.0;
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      rate = motion_rate_hz_;
    }

    const double period_ms = 1000.0 / std::max(1.0, rate);

    motion_timer_ = create_wall_timer(
      std::chrono::milliseconds(
        std::max(1, static_cast<int>(std::lround(period_ms)))),
      std::bind(&RealtimePgmNode::motionTimerCallback, this));
    // 职责: 按 motion_rate_hz_ 取消并重建 wall timer (频率热改)
  }