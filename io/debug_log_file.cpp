 void initDebugLog()
  {
    if (!debug_log_enabled_) {
      RCLCPP_INFO(get_logger(), "调试日志: 已关闭 (debug_log_enabled=false)");
      return;
    }

    std::error_code ec;
    std::filesystem::create_directories(debug_log_dir_, ec);

    if (ec) {
      RCLCPP_WARN(
        get_logger(),
        "调试日志: 创建目录失败 %s (%s), 调试日志关闭",
        debug_log_dir_.c_str(), ec.message().c_str());
      debug_log_enabled_ = false;
      return;
    }

    const std::string csv_path = debug_log_dir_ + "/cloud_frames.csv";
    debug_cloud_log_.open(csv_path, std::ios::out | std::ios::trunc);

    if (!debug_cloud_log_) {
      RCLCPP_WARN(
        get_logger(), "调试日志: 无法打开 %s, 调试日志关闭", csv_path.c_str());
      debug_log_enabled_ = false;
      return;
    }

    debug_cloud_log_ <<
      "stamp,frame,raw,valid,self_filtered,queued,"
      "cx,cy,cz,xmin,xmax,ymin,ymax,zmin,zmax,anomaly\n";
    debug_cloud_log_.flush();

    RCLCPP_INFO(
      get_logger(),
      "调试日志: 已开启, 逐帧统计 -> %s, PCD 快照=%s (上限 %d 个)",
      csv_path.c_str(),
      debug_pcd_enabled_ ? "开" : "关",
      debug_pcd_max_files_);
    // 职责: 启动期一次性初始化: 建 debug_log_dir_ 目录, 打开 cloud_frames.csv 写表头
  }