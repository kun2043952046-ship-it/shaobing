void renderPgm(
    const std::vector<Point> & cloud,
    const Config & config)
  {
    int width = 0;
    int height = 0;

    if (!computeMapSize(config, width, height)) {
      return;
    }

    std::vector<uint8_t> occupancy(
      static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height), 0);

    std::size_t filtered_points = 0;

    accumulateCloud(cloud, config, width, height, occupancy, filtered_points);
    clearVehicleFootprint(occupancy, config, width, height);
    applyDilate(config, width, height, occupancy, filtered_points);
    // 膨胀会让方框外的障碍反向盖回方框内部边缘, 故膨胀后再扣除一次,
    // 保证车体自身位置在实时图上也是绝对干净的
    clearVehicleFootprint(occupancy, config, width, height);

    std::vector<uint8_t> pixels;

    occupancyToPixels(occupancy, width, height, pixels);

    // 有订阅者时发布图像（mono8: 0=占据, 205=未知）
    if (image_publisher_ &&
      image_publisher_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::Image image_msg;
      image_msg.header.stamp = get_clock()->now();
      image_msg.header.frame_id = "map";
      image_msg.height = static_cast<uint32_t>(height);
      image_msg.width = static_cast<uint32_t>(width);
      image_msg.encoding = "mono8";
      image_msg.is_bigendian = 0;
      image_msg.step = static_cast<uint32_t>(width);
      image_msg.data = pixels;
      image_publisher_->publish(image_msg);
    }

    const std::string temporary_file =
      config.output + ".tmp";

    {
      std::ofstream file(
        temporary_file,
        std::ios::binary | std::ios::trunc);

      if (!file) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "无法创建 PGM 临时文件: %s",
          temporary_file.c_str());
        return;
      }

      file << "P5\n"
           << width << " " << height << "\n"
           << "255\n";

      file.write(
        reinterpret_cast<const char *>(pixels.data()),
        static_cast<std::streamsize>(pixels.size()));

      if (!file.good()) {
        RCLCPP_ERROR(
          get_logger(),
          "写入 PGM 失败: %s",
          temporary_file.c_str());
        return;
      }
    }

    if (std::rename(
        temporary_file.c_str(),
        config.output.c_str()) != 0)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "无法替换 PGM 文件: %s",
        config.output.c_str());
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "PGM 已更新: %s, 点数=%zu, 栅格=%dx%d",
      config.output.c_str(),
      filtered_points,
      width,
      height);
    // 职责: 单帧建图流程: 算尺寸 -> 累积点云 -> 扣车体 -> 膨胀 -> 转像素 -> 发 Image -> 写 PGM 文件
  }
   void renderHistoryPgm(
    const std::deque<TimedCloud> & history,
    const Config & config)
  {
    // 清空历史(重建)后 history 为空: 仍渲染并发布一张"全未知"的空白图,
    // 让网页刷新按钮的效果立即可见, 随后随新点云逐帧重新累积。
    std::vector<const std::vector<Point> *> clouds;
    clouds.reserve(history.size());

    for (const auto & timed_cloud : history) {
      clouds.push_back(timed_cloud.points.get());
    }

    int width = 0;
    int height = 0;

    if (!computeMapSize(config, width, height)) {
      return;
    }

    std::vector<uint8_t> occupancy(
      static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height), 0);
    // 命中帧数计数器: uint8 饱和计数(单帧每格最多计一次),
    // 历史窗口内的命中次数上限远小于 255
    std::vector<uint8_t> hit_counts(occupancy.size(), 0);

    std::size_t filtered_points = 0;

    for (const auto * cloud : clouds) {
      accumulateCloud(
        *cloud, config, width, height, occupancy, filtered_points, &hit_counts);
    }

    const uint8_t min_hits = static_cast<uint8_t>(
      std::min(255, std::max(1, config.history_min_hits)));

    for (std::size_t index = 0; index < occupancy.size(); ++index) {
      occupancy[index] = hit_counts[index] >= min_hits ? 1 : 0;
    }

    // 车体自身点自过滤: 按当前车体中心位置扣除 self_filter_size 见方内的占据格。
    //   必须放在"投票判定"之后: 投票判定会用 hit_counts 覆写 occupancy, 若在
    //   此之前扣除会被整体冲掉 (车体曾经过的格子票数早已累积, 历史图上残留)。
    clearVehicleFootprint(occupancy, config, width, height);

    // 膨胀: 会把方框四周的障碍向外扩散, 也会反向盖回方框内部边缘。
    //   方框内是"车体自身位置", 无论任何情况下都不应有障碍, 故膨胀之后再扣除
    //   一次, 保证方框内绝对干净 (对历史累计图尤其重要: 否则残留会永久烧进地图)。
    applyDilate(config, width, height, occupancy, filtered_points);
    clearVehicleFootprint(occupancy, config, width, height);

    // ---- 建图统计: 占据格占比 ----
    //   "雷达脑乱"时最直观的表现就是占据格占比突然暴涨; 这里每帧统计, 占比相对
    //   上帧暴涨时打 WARN, 便于事后把时间点与逐帧日志/PCD 快照对上。
    {
      const std::size_t occupied = static_cast<std::size_t>(
        std::count(occupancy.begin(), occupancy.end(), uint8_t{1}));
      const double ratio =
        occupancy.empty() ? 0.0 :
        static_cast<double>(occupied) /
        static_cast<double>(occupancy.size());

      if (debug_log_enabled_ && debug_prev_occ_valid_ &&
        ratio - debug_prev_occ_ratio_ > debug_occ_ratio_jump_)
      {
        RCLCPP_WARN(
          get_logger(),
          "历史图占据比例暴涨: %.1f%% -> %.1f%% (帧数=%zu, 点数=%zu, "
          "栅格=%dx%d, 疑似雷达/LIO 异常)",
          debug_prev_occ_ratio_ * 100.0, ratio * 100.0,
          history.size(), filtered_points, width, height);
      }

      debug_prev_occ_ratio_ = ratio;
      debug_prev_occ_valid_ = true;

      RCLCPP_DEBUG(
        get_logger(),
        "历史图占据统计: %.2f%% (%zu/%zu 格), 帧数=%zu, 点数=%zu",
        ratio * 100.0, occupied, occupancy.size(),
        history.size(), filtered_points);
    }

    std::vector<uint8_t> pixels;

    occupancyToPixels(occupancy, width, height, pixels);

    // 若存在导入的成品图, 把它的占据格叠加到底图上 (两者尺寸一致时), 使导入的
    //   静态环境与当前实时累积历史图共存: 导入图不会随新点云消失, 实时点云
    //   继续在其上累积。尺寸不一致时仅发布实时历史图, 避免错位。
    mergeImportedMap(pixels, width, height);

    // 有订阅者时发布历史地图图像（mono8: 0=占据, 205=未知）
    if (history_image_publisher_ &&
      history_image_publisher_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::Image image_msg;
      image_msg.header.stamp = get_clock()->now();
      image_msg.header.frame_id = "map";
      image_msg.height = static_cast<uint32_t>(height);
      image_msg.width = static_cast<uint32_t>(width);
      image_msg.encoding = "mono8";
      image_msg.is_bigendian = 0;
      image_msg.step = static_cast<uint32_t>(width);
      image_msg.data = pixels;
      history_image_publisher_->publish(image_msg);
    }

    const std::string temporary_file =
      config.history_output + ".tmp";

    {
      std::ofstream file(
        temporary_file,
        std::ios::binary | std::ios::trunc);

      if (!file) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "无法创建历史 PGM 临时文件: %s",
          temporary_file.c_str());
        return;
      }

      file << "P5\n"
           << width << " " << height << "\n"
           << "255\n";

      file.write(
        reinterpret_cast<const char *>(pixels.data()),
        static_cast<std::streamsize>(pixels.size()));

      if (!file.good()) {
        RCLCPP_ERROR(
          get_logger(),
          "写入历史 PGM 失败: %s",
          temporary_file.c_str());
        return;
      }
    }

    if (std::rename(
        temporary_file.c_str(),
        config.history_output.c_str()) != 0)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "无法替换历史 PGM 文件: %s",
        config.history_output.c_str());
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "历史地图已更新: %s, 保留 %.1f s, 帧数=%zu, 点数=%zu, 栅格=%dx%d",
      config.history_output.c_str(),
      config.history_duration,
      history.size(),
      filtered_points,
      width,
      height);
    // 职责: 历史多帧投票累积渲染 -> 占据比例暴涨检测(WARN) -> 发 Image -> 写 PGM
  }
   void renderDynamicObstaclePgm(
    const std::vector<Point> & dynamic_points,
    const Config & config)
  {
    int width = 0;
    int height = 0;

    if (!computeMapSize(config, width, height)) {
      return;
    }

    std::vector<uint8_t> occupancy(
      static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height), 0);

    std::size_t filtered_points = 0;

    accumulateCloud(
      dynamic_points, config, width, height, occupancy, filtered_points);
    // 膨胀量沿用主图设置: 让动态障碍在网页上可见、且给 Nav2 留出安全余量
    applyDilate(config, width, height, occupancy, filtered_points);
    // 车体方框扣除: 清除车体当前位置方框内的绿色格 (车下地面/自身残留)。
    //   放在膨胀之后: 膨胀会把方框外障碍反向盖回方框边缘, 后扣除可保证方框内绝对干净。
    clearVehicleFootprint(occupancy, config, width, height);

    std::vector<uint8_t> pixels;

    occupancyToPixels(occupancy, width, height, pixels);

    if (dynamic_obstacle_image_publisher_ &&
      dynamic_obstacle_image_publisher_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::Image image_msg;
      image_msg.header.stamp = get_clock()->now();
      image_msg.header.frame_id = "map";
      image_msg.height = static_cast<uint32_t>(height);
      image_msg.width = static_cast<uint32_t>(width);
      image_msg.encoding = "mono8";
      image_msg.is_bigendian = 0;
      image_msg.step = static_cast<uint32_t>(width);
      image_msg.data = pixels;
      dynamic_obstacle_image_publisher_->publish(image_msg);
    }
    // 职责: 动态障碍栅格 -> 绿色层 Image 发布
  }
  void exportHistoryMap()
  {
    const std::string dir = export_map_dir_;

    if (dir.empty()) {
      RCLCPP_ERROR(get_logger(), "导出目录为空, 请先设置 export_map_dir");
      return;
    }

    std::error_code ec;
    std::filesystem::create_directories(dir, ec);

    if (ec) {
      RCLCPP_ERROR(
        get_logger(), "创建导出目录失败: %s (%s)",
        dir.c_str(), ec.message().c_str());
      return;
    }

    // 拷贝历史点云队列 + 配置 (持锁), 避免边遍历边被写
    std::deque<TimedCloud> history_copy;
    Config config_copy;

    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      history_copy = history_;
    }

    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      config_copy = config_;
    }

    // ---- 1) 成品历史图 PGM ----
    int width = 0;
    int height = 0;

    if (!computeMapSize(config_copy, width, height)) {
      RCLCPP_ERROR(get_logger(), "导出失败: 地图尺寸非法");
      return;
    }

    std::vector<uint8_t> occupancy(
      static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height), 0);
    std::vector<uint8_t> hit_counts(occupancy.size(), 0);
    std::size_t filtered_points = 0;

    for (const auto & timed : history_copy) {
      if (timed.points) {
        accumulateCloud(
          *timed.points, config_copy, width, height,
          occupancy, filtered_points, &hit_counts);
      }
    }

    const uint8_t min_hits = static_cast<uint8_t>(
      std::min(255, std::max(1, config_copy.history_min_hits)));

    for (std::size_t index = 0; index < occupancy.size(); ++index) {
      occupancy[index] = hit_counts[index] >= min_hits ? 1 : 0;
    }

    applyDilate(config_copy, width, height, occupancy, filtered_points);

    std::vector<uint8_t> pixels;
    occupancyToPixels(occupancy, width, height, pixels);

    // 与网页显示保持一致: 若已导入过成品图, 一并叠加导出, 使"导出->导入"链路
    //   不丢失之前导入的静态底图。
    mergeImportedMap(pixels, width, height);

    const std::string pgm_path = dir + "/map.pgm";
    const std::string yaml_path = dir + "/map.yaml";
    const std::string bin_path = dir + "/map_clouds.bin";

    {
      std::ofstream file(pgm_path, std::ios::binary | std::ios::trunc);

      if (!file) {
        RCLCPP_ERROR(get_logger(), "无法创建导出 PGM: %s", pgm_path.c_str());
        return;
      }

      file << "P5\n" << width << " " << height << "\n" << "255\n";
      file.write(
        reinterpret_cast<const char *>(pixels.data()),
        static_cast<std::streamsize>(pixels.size()));

      if (!file.good()) {
        RCLCPP_ERROR(get_logger(), "写入导出 PGM 失败: %s", pgm_path.c_str());
        return;
      }
    }

    // ---- 2) YAML 元数据 ----
    if (!writeMapYaml(yaml_path, config_copy, "map.pgm", width, height)) {
      return;
    }

    // ---- 3) 原始点云队列 ----
    if (!writeHistoryCloudsBin(history_copy, bin_path)) {
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "历史累计图已导出到 %s (栅格=%dx%d, 帧数=%zu, 点数=%zu)",
      dir.c_str(), width, height, history_copy.size(), filtered_points);
    // 职责: 导出编排: 渲染历史图 + 写 PGM/YAML/BIN
  }