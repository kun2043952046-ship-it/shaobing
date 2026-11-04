void logCloudFrame(
    const rclcpp::Time & stamp,
    std::size_t raw_points,
    std::size_t valid_points,
    std::size_t self_filtered,
    std::size_t queued,
    const std::vector<Point> & cloud)
  {
    if (!debug_log_enabled_) {
      return;
    }

    ++debug_frame_index_;

    // ---- 统计: 质心 / 包围盒 / 越界 z 探测 ----
    double cx = 0.0;
    double cy = 0.0;
    double cz = 0.0;
    double xmin = 0.0;
    double xmax = 0.0;
    double ymin = 0.0;
    double ymax = 0.0;
    double zmin = 0.0;
    double zmax = 0.0;

    if (!cloud.empty()) {
      xmin = xmax = static_cast<double>(cloud.front().x);
      ymin = ymax = static_cast<double>(cloud.front().y);
      zmin = zmax = static_cast<double>(cloud.front().z);

      for (const auto & point : cloud) {
        cx += point.x;
        cy += point.y;
        cz += point.z;
        xmin = std::min(xmin, static_cast<double>(point.x));
        xmax = std::max(xmax, static_cast<double>(point.x));
        ymin = std::min(ymin, static_cast<double>(point.y));
        ymax = std::max(ymax, static_cast<double>(point.y));
        zmin = std::min(zmin, static_cast<double>(point.z));
        zmax = std::max(zmax, static_cast<double>(point.z));
      }

      const double inv = 1.0 / static_cast<double>(cloud.size());
      cx *= inv;
      cy *= inv;
      cz *= inv;
    }

    // ---- 异常判定 ----
    //   1) 点数突增: 本帧 > 上帧 * ratio 且 差值 > delta
    //   2) 质心跳变: 与上帧质心距离 > 阈值 (典型表现为 LIO 位姿跳变 -> 整帧点云
    //      整体位移, 在历史图上"烧"出一大片假障碍)
    bool anomaly = false;
    std::string anomaly_reason;

    if (debug_prev_valid_ && !cloud.empty()) {
      const double delta_points =
        static_cast<double>(cloud.size()) -
        static_cast<double>(debug_prev_points_);

      if (static_cast<double>(cloud.size()) >
        static_cast<double>(debug_prev_points_) *
        debug_cloud_count_jump_ratio_ &&
        delta_points >
        static_cast<double>(debug_cloud_count_jump_delta_))
      {
        anomaly = true;
        anomaly_reason = "点数突增";
      }

      const double centroid_jump =
        std::hypot(
        cx - debug_prev_cx_, cy - debug_prev_cy_);

      if (centroid_jump > debug_centroid_jump_m_) {
        anomaly = true;
        if (!anomaly_reason.empty()) {
          anomaly_reason += "+";
        }
        anomaly_reason += "质心跳变";
      }
    }

    debug_prev_valid_ = !cloud.empty();
    debug_prev_points_ = cloud.size();
    debug_prev_cx_ = cx;
    debug_prev_cy_ = cy;
    debug_prev_cz_ = cz;

    // ---- 写 CSV ----
    {
      std::lock_guard<std::mutex> lock(debug_log_mutex_);

      if (debug_cloud_log_) {
        debug_cloud_log_ << stamp.seconds() << ','
                         << debug_frame_index_ << ','
                         << raw_points << ','
                         << valid_points << ','
                         << self_filtered << ','
                         << queued << ','
                         << cx << ',' << cy << ',' << cz << ','
                         << xmin << ',' << xmax << ','
                         << ymin << ',' << ymax << ','
                         << zmin << ',' << zmax << ','
                         << (anomaly ? anomaly_reason : "-") << '\n';
        debug_cloud_log_.flush();
      }
    }

    // ---- 异常: WARN + PCD 快照 ----
    if (anomaly) {
      const bool saved = saveCloudPcd(cloud, "anomaly", stamp);

      RCLCPP_WARN(
        get_logger(),
        "点云异常帧 [%s]: 点数=%zu (上帧=%zu), 质心=(%.2f, %.2f, %.2f) m, "
        "包围盒 x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f], 自过滤=%zu, "
        "PCD快照=%s",
        anomaly_reason.c_str(),
        cloud.size(), debug_prev_points_,
        cx, cy, cz,
        xmin, xmax, ymin, ymax, zmin, zmax,
        self_filtered,
        saved ? "已保存" : "未保存(关闭或达上限)");
    }
    // 职责: 逐帧统计质心/包围盒, 判定点数突增与质心跳变, 写 CSV, 异常时落 PCD 快照
  }
  