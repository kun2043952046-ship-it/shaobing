bool writeHistoryCloudsBin(
    const std::deque<TimedCloud> & history,
    const std::string & path)
  {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);

    if (!file) {
      RCLCPP_ERROR(get_logger(), "无法创建点云导出文件: %s", path.c_str());
      return false;
    }

    const char magic[8] = {'R', 'P', 'G', 'M', 'C', 'L', 'D', '1'};
    file.write(magic, 8);

    const uint32_t frame_count =
      static_cast<uint32_t>(history.size());
    file.write(
      reinterpret_cast<const char *>(&frame_count), sizeof(frame_count));

    for (const auto & timed : history) {
      const double stamp = timed.stamp.seconds();
      file.write(reinterpret_cast<const char *>(&stamp), sizeof(stamp));

      const uint32_t point_count = timed.points ?
        static_cast<uint32_t>(timed.points->size()) : 0u;
      file.write(
        reinterpret_cast<const char *>(&point_count), sizeof(point_count));

      if (point_count == 0) {
        continue;
      }

      // 逐点写 float32 xyz, 避免结构体对齐/填充差异导致的跨平台不一致
      std::vector<float> buffer;
      buffer.reserve(static_cast<std::size_t>(point_count) * 3);

      for (const auto & point : *timed.points) {
        buffer.push_back(static_cast<float>(point.x));
        buffer.push_back(static_cast<float>(point.y));
        buffer.push_back(static_cast<float>(point.z));
      }

      file.write(
        reinterpret_cast<const char *>(buffer.data()),
        static_cast<std::streamsize>(buffer.size() * sizeof(float)));
    }

    if (!file.good()) {
      RCLCPP_ERROR(get_logger(), "写入点云导出文件失败: %s", path.c_str());
      return false;
    }

    return true;
    // 职责: 历史点云队列 -> 自有二进制 (magic + 每帧时间戳 + float32 xyz)
  }
   bool readHistoryCloudsBin(
    const std::string & path,
    std::deque<TimedCloud> & history)
  {
    std::ifstream file(path, std::ios::binary);

    if (!file) {
      RCLCPP_ERROR(get_logger(), "无法打开点云导入文件: %s", path.c_str());
      return false;
    }

    char magic[8] = {0};
    file.read(magic, 8);

    if (!file.good() ||
      std::memcmp(magic, "RPGMCLD1", 8) != 0)
    {
      RCLCPP_ERROR(get_logger(), "点云导入文件格式不匹配: %s", path.c_str());
      return false;
    }

    uint32_t frame_count = 0;
    file.read(reinterpret_cast<char *>(&frame_count), sizeof(frame_count));

    if (!file.good() || frame_count > 100000u) {
      RCLCPP_ERROR(get_logger(), "点云导入文件帧数异常: %s", path.c_str());
      return false;
    }

    std::deque<TimedCloud> loaded;

    for (uint32_t frame = 0; frame < frame_count; ++frame) {
      double stamp = 0.0;
      file.read(reinterpret_cast<char *>(&stamp), sizeof(stamp));

      uint32_t point_count = 0;
      file.read(reinterpret_cast<char *>(&point_count), sizeof(point_count));

      if (!file.good() || point_count > 10000000u) {
        RCLCPP_ERROR(
          get_logger(), "点云导入文件第 %u 帧异常: %s", frame, path.c_str());
        return false;
      }

      auto points = std::make_shared<std::vector<Point>>();
      points->reserve(point_count);

      std::vector<float> buffer(
        static_cast<std::size_t>(point_count) * 3);

      if (point_count > 0) {
        file.read(
          reinterpret_cast<char *>(buffer.data()),
          static_cast<std::streamsize>(buffer.size() * sizeof(float)));

        if (!file.good()) {
          RCLCPP_ERROR(
            get_logger(), "点云导入文件第 %u 帧数据截断: %s",
            frame, path.c_str());
          return false;
        }

        for (uint32_t index = 0; index < point_count; ++index) {
          Point point;
          point.x = buffer[index * 3 + 0];
          point.y = buffer[index * 3 + 1];
          point.z = buffer[index * 3 + 2];
          points->push_back(point);
        }
      }

      TimedCloud timed;
      timed.stamp = rclcpp::Time(
        static_cast<int64_t>(stamp * 1e9), RCL_ROS_TIME);
      timed.points = points;
      loaded.push_back(timed);
    }

    history = std::move(loaded);
    return true;
    // 职责: 自有二进制 -> 历史点云队列 (反序列化, 校验 magic/长度)
  }