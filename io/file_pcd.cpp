 bool saveCloudPcd(
    const std::vector<Point> & cloud,
    const std::string & tag,
    const rclcpp::Time & stamp)
  {
    if (!debug_pcd_enabled_ ||
      debug_pcd_saved_ >= static_cast<std::size_t>(
        std::max(0, debug_pcd_max_files_)))
    {
      return false;
    }

    // 文件名: cloud_<tag>_<sec>_<nanosec>.pcd
    const std::string path =
      debug_log_dir_ + "/cloud_" + tag + "_" +
      std::to_string(stamp.nanoseconds()) + ".pcd";

    std::ofstream file(path, std::ios::out | std::ios::trunc);

    if (!file) {
      return false;
    }

    file << "# .PCD v0.7 - Point Cloud Data file format\n";
    file << "VERSION 0.7\n";
    file << "FIELDS x y z\n";
    file << "SIZE 4 4 4\n";
    file << "TYPE F F F\n";
    file << "COUNT 1 1 1\n";
    file << "WIDTH " << cloud.size() << "\n";
    file << "HEIGHT 1\n";
    file << "VIEWPOINT 0 0 0 1 0 0 0\n";
    file << "POINTS " << cloud.size() << "\n";
    file << "DATA ascii\n";

    for (const auto & point : cloud) {
      file << point.x << ' ' << point.y << ' ' << point.z << '\n';
    }

    file.flush();
    ++debug_pcd_saved_;
    return true;
    // 职责: 把一帧点云写成 ascii PCD 快照 (ASCII, 带时间戳文件名)
  }