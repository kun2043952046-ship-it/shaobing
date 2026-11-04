 bool computeChaseCommand(
    const Config & config,
    int width,
    int height,
    double odom_x, double odom_y, double odom_yaw,
    double & vx, double & vy)
  {
    bool enabled = false;
    double radius = 1.0;
    double deadband = 0.15;
    double speed = -1.0;
    double lock_radius = 1.0;
    double track_radius = 1.0;
    double pick_x = 0.0;
    double pick_y = 0.0;

    {
      std::lock_guard<std::mutex> lock(chase_mutex_);
      enabled = chase_enabled_;
      radius = chase_radius_;
      deadband = chase_deadband_;
      speed = chase_speed_;
      lock_radius = chase_lock_radius_;
      track_radius = chase_track_radius_;
      pick_x = chase_pick_x_;
      pick_y = chase_pick_y_;
    }

    if (!enabled) {
      return false;
    }

    // 追击巡航速度: chase_speed_ <= 0 时跟随 motion_target_speed_
    const double chase_cruise_speed =
      std::clamp((speed > 0.0) ? speed : motion_target_speed_,
      0.0, kMotionMaxSpeed);

    // 减速起始距离: 沿用占点口径 (常规的一半), 便于贴住环带
    const double chase_slow_radius = std::max(
      motion_goal_tolerance_ + 0.05,
      effectiveSlowRadius(
        motion_slow_radius_, chase_cruise_speed, motion_goal_tolerance_) * 0.5);

    // 车体中心 (雷达位姿 + 外参反推, 与 computeFollowCommand/占点同式)
    const double cos_yaw = std::cos(odom_yaw);
    const double sin_yaw = std::sin(odom_yaw);
    const double base_x = odom_x -
      (cos_yaw * motion_base_to_lidar_x_ - sin_yaw * motion_base_to_lidar_y_);
    const double base_y = odom_y -
      (sin_yaw * motion_base_to_lidar_x_ + cos_yaw * motion_base_to_lidar_y_);

    // ---- 1) 构建合并占据栅格 (与导航/A*/占点同源) ----
    std::vector<uint8_t> occupancy;
    buildMergedOccupancy(config, width, height, occupancy);

    // ---- 2) 目标定位 / 跟踪 ----
    bool target_valid = false;
    double target_x = 0.0;
    double target_y = 0.0;

    {
      std::lock_guard<std::mutex> lock(chase_mutex_);
      target_valid = chase_target_valid_;
      target_x = chase_target_x_;
      target_y = chase_target_y_;
    }

    if (!target_valid) {
      // 尚未锁定: 以点选点为中心就近锁定一个障碍簇
      double fx = 0.0;
      double fy = 0.0;

      if (findNearestObstacleCluster(
          occupancy, config, width, height, pick_x, pick_y, lock_radius, fx, fy))
      {
        target_valid = true;
        target_x = fx;
        target_y = fy;
        RCLCPP_INFO(
          get_logger(),
          "追击: 已锁定目标 (%.2f, %.2f) m (点选 (%.2f, %.2f) 附近 %.2f m 内最近障碍簇)",
          target_x, target_y, pick_x, pick_y, lock_radius);
      }
    } else {
      // 已锁定: 以上一帧位置为中心, 在搜索半径内重新定位最近障碍簇。
      //   本帧若在搜索半径内找不到目标簇, 视为"当前无目标": 直接停车等待其
      //   重新出现 (丢失后的重寻/搜索点逻辑已移除, 以后再实现)。
      double fx = 0.0;
      double fy = 0.0;

      if (findNearestObstacleCluster(
          occupancy, config, width, height, target_x, target_y,
          track_radius, fx, fy))
      {
        target_x = fx;
        target_y = fy;
      } else {
        target_valid = false;
      }
    }

    // ---- 3) 记录目标轨迹 (节流) + 3D 点云 ----
    if (target_valid) {
      bool do_record = false;
      {
        std::lock_guard<std::mutex> lock(chase_mutex_);
        if (chase_last_record_time_.nanoseconds() == 0 ||
          (now() - chase_last_record_time_).seconds() >=
          chase_track_record_interval_)
        {
          chase_last_record_time_ = now();
          do_record = true;
        }
      }

      if (do_record) {
        // 采集目标簇附近的 3D 点云: 用当前完整点云 (含静态+动态) 抽取落在目标
        //   邻域的点, 记录其真实 z 值, 供丢失后回溯/网页展示目标 3D 信息。
        recordTargetCloud(target_x, target_y, radius);
      }
    }

    // ---- 4) 计算本帧期望到达点 ----
    //   目标可见: 计算"环形站位点" -> 距目标 radius 处; 若连线被挡, 用 A* 绕行。
    //   当前无目标 (本帧搜索半径内找不到): 直接停车等待其重新出现。
    double goal_x = target_x;
    double goal_y = target_y;
    bool use_astar = false;

    vx = 0.0;
    vy = 0.0;

    if (!target_valid) {
      // 当前无目标: 停车 (丢失后的重寻/搜索点逻辑已移除, 以后再实现)
      publishChaseViz(false, target_x, target_y, target_x, target_y);
      {
        std::lock_guard<std::mutex> lock(chase_mutex_);
        chase_target_valid_ = false;
        chase_target_x_ = target_x;
        chase_target_y_ = target_y;
        chase_goal_x_ = target_x;
        chase_goal_y_ = target_y;
      }
      publishChaseStatus();
      publishChaseTrack();
      return true;
    }

    {
      // 站位点: 目标 -> 车体方向上, 距目标 radius 处 (即车体朝目标方向保持环带)
      double ux = base_x - target_x;
      double uy = base_y - target_y;
      const double dist = std::hypot(ux, uy);

      if (dist < 1e-6) {
        // 与目标重合 (异常): 站位点退化为目标外侧一个环带半径处
        ux = -cos_yaw;
        uy = -sin_yaw;
        goal_x = target_x + ux * radius;
        goal_y = target_y + uy * radius;
      } else {
        ux /= dist;
        uy /= dist;
        goal_x = target_x + ux * radius;
        goal_y = target_y + uy * radius;
      }

      // 连线检查: 车体中心 -> 站位点 若被障碍挡住, 改用 A* 绕行到站位点
      if (!chaseLineClear(
          occupancy, config, width, height,
          base_x, base_y, goal_x, goal_y, target_x, target_y))
      {
        use_astar = true;

        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "追击: 车体与目标连线间存在障碍, 改用 A* 绕行到站位点 (%.2f, %.2f)",
          goal_x, goal_y);
      }
    }

    if (use_astar) {
      // 用 A* 规划到站位点的绕障路径并跟随
      std::vector<Point> astar_path;

      if (planAstarToGoal(
          config, width, height, base_x, base_y, goal_x, goal_y, astar_path))
      {
        publishChaseViz(true, target_x, target_y, goal_x, goal_y);
        computeFollowCommand(
          astar_path, odom_x, odom_y, odom_yaw, vx, vy,
          chase_cruise_speed, chase_slow_radius);
      } else {
        // A* 失败: 停车, 保持追击态重试
        vx = 0.0;
        vy = 0.0;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "追击: A* 规划失败 (站位点不可达), 本帧停车重试");
      }
    } else {
      // 直连站位点: 两点路径复用跟随算法
      std::vector<Point> chase_plan;
      chase_plan.push_back(
        Point{static_cast<float>(base_x), static_cast<float>(base_y), 0.0F});
      chase_plan.push_back(
        Point{static_cast<float>(goal_x), static_cast<float>(goal_y), 0.0F});

      // 已进入环带死区: 不再前后微调 (仅当站位点与当前位置接近时)
      const double d_goal = std::hypot(goal_x - base_x, goal_y - base_y);

      if (d_goal <= deadband) {
        vx = 0.0;
        vy = 0.0;
      } else {
        computeFollowCommand(
          chase_plan, odom_x, odom_y, odom_yaw, vx, vy,
          chase_cruise_speed, chase_slow_radius);
      }

      publishChaseViz(true, target_x, target_y, goal_x, goal_y);
    }

    // ---- 5) 机动安全兜底: 若按此速度行进会侵入硬性间距, 直接急停 ----
    {
      const double dt = 1.0 / std::max(1.0, motion_rate_hz_);
      const double nx = base_x + (vx * cos_yaw - vy * sin_yaw) * dt;
      const double ny = base_y + (vx * sin_yaw + vy * cos_yaw) * dt;

      // 目标可见时豁免目标本体 (站位点几何已保证与其保持环带/硬性间距)
      const double exempt_radius =
        astar_inflate_radius_ + config.resolution * 1.5;

      if (!isHoldPointClearPath(
          occupancy, config, width, height,
          base_x, base_y, nx, ny, astar_inflate_radius_,
          target_x, target_y, exempt_radius))
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "追击: 预判机动会侵入硬性间距 (%.2f m), 本帧停车以保证不碰撞",
          astar_inflate_radius_);
        vx = 0.0;
        vy = 0.0;
      }
    }

    // ---- 6) 记录仲裁结果供网页展示 ----
    {
      std::lock_guard<std::mutex> lock(chase_mutex_);
      chase_target_valid_ = target_valid;
      chase_target_x_ = target_x;
      chase_target_y_ = target_y;
      chase_goal_x_ = goal_x;
      chase_goal_y_ = goal_y;
    }

    // ---- 7) 发布状态与轨迹 (供网页绘制) ----
    publishChaseStatus();
    publishChaseTrack();

    return true;
    // 职责: 追击主流程: 锁定/跟踪目标 -> 节流记录轨迹 -> 算环带站位点 -> 连线检查 -> A* 或直连跟随 -> 安全兜底 -> 记录 + 发布
  }
   void recordTargetCloud(double target_x, double target_y, double radius)
  {
    std::vector<Point> nearby;

    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      const double r = std::max(0.2, radius * 1.5);
      const double r_sq = r * r;

      for (const auto & point : latest_cloud_) {
        const double dx = static_cast<double>(point.x) - target_x;
        const double dy = static_cast<double>(point.y) - target_y;

        if (dx * dx + dy * dy <= r_sq) {
          nearby.push_back(point);
        }
      }
    }

    std::lock_guard<std::mutex> lock(chase_mutex_);
    ChaseTrackPoint entry;
    entry.stamp = now();
    entry.x = target_x;
    entry.y = target_y;
    entry.cloud = std::move(nearby);
    chase_track_.push_back(std::move(entry));

    // 按时长淘汰: 保留 chase_track_history_sec_ 内的记录
    while (!chase_track_.empty() &&
      (now() - chase_track_.front().stamp).seconds() > chase_track_history_sec_)
    {
      chase_track_.pop_front();
    }
    // 职责: 把目标邻域(半径约 radius*1.5)内的 3D 点云连同时间戳追加到 chase_track_, 按时长淘汰
  }