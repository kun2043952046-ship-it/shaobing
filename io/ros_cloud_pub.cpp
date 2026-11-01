void publishCloudPreview(const std::vector<Point> & points)
  {
    if (!cloud_preview_publisher_ ||
      cloud_preview_publisher_->get_subscription_count() == 0)
    {
      return;
    }

    const std::size_t total = points.size();

    if (total == 0) {
      return;
    }

    const std::size_t max_points =
      static_cast<std::size_t>(cloud_preview_max_points_);

    const std::size_t stride =
      (total + max_points - 1) / max_points;

    const std::size_t count =
      (total + stride - 1) / stride;

    sensor_msgs::msg::PointCloud2 preview_msg;
    preview_msg.header.stamp = get_clock()->now();
    preview_msg.header.frame_id = "map";
    preview_msg.height = 1;

    sensor_msgs::PointCloud2Modifier modifier(preview_msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(count);

    sensor_msgs::PointCloud2Iterator<float> iter_x(preview_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(preview_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(preview_msg, "z");

    for (std::size_t i = 0; i < total; i += stride) {
      *iter_x = points[i].x;
      *iter_y = points[i].y;
      *iter_z = points[i].z;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    cloud_preview_publisher_->publish(preview_msg);
  }//按 cloud_preview_max_points_ 等步长抽稀后发布预览 PointCloud2; 无订阅者直接返回
  void publishPointCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher,
    const std::vector<Point> & points,
    const std::string & frame_id)
  {
    if (!publisher || publisher->get_subscription_count() == 0) {
      return;
    }

    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = pointCloudStamp();
    msg.header.frame_id = frame_id;
    msg.height = 1;
    msg.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");

    for (const auto & point : points) {
      *iter_x = point.x;
      *iter_y = point.y;
      *iter_z = point.z;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    publisher->publish(msg);
  }//把点列打包成 PointCloud2 (frame_id 入参) 并发布
   void publishSelfFilteredCloud(const std::vector<Point> & points)
  {
    if (!self_filtered_publisher_ ||
      self_filtered_publisher_->get_subscription_count() == 0)
    {
      return;   // 无人订阅 (Nav2 未启动): 不做任何抽稀/打包开销
    }

    // 限频: <=0 表示不限频
    if (self_filtered_publish_rate_ > 0.0) {
      const rclcpp::Time now = get_clock()->now();
      const double min_period = 1.0 / self_filtered_publish_rate_;

      if (self_filtered_last_publish_.nanoseconds() != 0 &&
        (now - self_filtered_last_publish_).seconds() < min_period)
      {
        return;
      }
      self_filtered_last_publish_ = now;
    }

    // 等间隔抽稀: 保留整帧的空间分布特征, 又控制单帧点数
    int max_points = 0;
    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      max_points = self_filtered_max_points_;
    }

    std::vector<Point> base_points;

    // 先把 map 系点云真实变换到 base_link 系 (Nav2 会把坐标当作 base_link 系数值,
    // 否则机器人位姿被施加两次, 整张点云搬到车体上并随航向旋转)。变换与抽稀同循环完成。
    if (transformToBaseLink(points, base_points)) {
      const std::size_t cap =
        max_points > 0 ? static_cast<std::size_t>(max_points) : 0;

      if (cap > 0 && base_points.size() > cap) {
        const std::size_t stride = (base_points.size() + cap - 1) / cap;
        std::vector<Point> sampled;
        sampled.reserve(cap + 1);

        for (std::size_t i = 0; i < base_points.size(); i += stride) {
          sampled.push_back(base_points[i]);
        }
        base_points.swap(sampled);
      }

      // 坐标与 frame_id 一致, Nav2 再做一次 TF 即回到 map 系正确位置
      publishPointCloud(self_filtered_publisher_, base_points, "base_link");
      return;
    }

    // 无里程计: 无法反推车体中心, 退回 map 帧 (marking 仍正确, 仅 clearing 退化)
    const std::size_t cap =
      max_points > 0 ? static_cast<std::size_t>(max_points) : 0;

    if (cap > 0 && points.size() > cap) {
      const std::size_t stride = (points.size() + cap - 1) / cap;
      base_points.reserve(cap + 1);

      for (std::size_t i = 0; i < points.size(); i += stride) {
        base_points.push_back(points[i]);
      }
    } else {
      base_points = points;
    }

    publishPointCloud(self_filtered_publisher_, base_points, "map");
  }//限频 + 抽稀 + 转 base_link 后发布 (Nav2 obstacle_layer 的 clearing 源)
   void publishDynamicObstacleCloud(const std::vector<Point> & frame_points)
  {
    if (!dynamic_obstacle_publisher_ ||
      dynamic_obstacle_publisher_->get_subscription_count() == 0)
    {
      return;
    }

    Config config;
    std::vector<uint8_t> baseline;
    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      config = config_;
    }
    {
      std::lock_guard<std::mutex> lock(dynamic_mutex_);
      baseline = static_obstacle_mask_;
    }

    std::vector<Point> marking_points;
    marking_points.reserve(frame_points.size());

    for (const auto & point : frame_points) {
      if (point.z < config.zmin || point.z > config.zmax) {
        continue;
      }
      marking_points.push_back(point);
    }

    // 把锁定的累计历史图障碍 (冻结的静态基准) 也并入避障点云:
    //   baseline 与该帧点云同为 map 系、同一栅格几何, 直接按格中心取点。
    if (!baseline.empty()) {
      int width = 0;
      int height = 0;

      if (computeMapSize(config, width, height) &&
        baseline.size() ==
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
      {
        for (int iy = 0; iy < height; ++iy) {
          for (int ix = 0; ix < width; ++ix) {
            const std::size_t index =
              static_cast<std::size_t>(iy) *
              static_cast<std::size_t>(width) +
              static_cast<std::size_t>(ix);

            if (baseline[index] == 0) {
              continue;
            }

            marking_points.push_back(
              Point{
                static_cast<float>(config.xmin +
                (static_cast<double>(ix) + 0.5) * config.resolution),
                static_cast<float>(config.ymin +
                (static_cast<double>(iy) + 0.5) * config.resolution),
                0.0F});
          }
        }
      }
    }

    if (marking_points.empty()) {
      return;
    }

    std::vector<Point> base_points;
    if (transformToBaseLink(marking_points, base_points)) {
      publishPointCloud(dynamic_obstacle_publisher_, base_points, "base_link");
    } else {
      publishPointCloud(dynamic_obstacle_publisher_, marking_points, "map");
    }
  }//组避障点云(整帧 + 基准栅格取点) 发 Nav2
   void publishClearRingCloud()
  {
    if (!clear_ring_publisher_ ||
      clear_ring_publisher_->get_subscription_count() == 0)
    {
      return;
    }

    int ring_points = 0;
    double radius = 0.0;

    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      ring_points = clear_ring_points_;
      radius = clear_ring_radius_;
    }

    if (ring_points <= 0 || radius <= 0.0) {
      return;   // 关闭该机制
    }

    std::vector<Point> ring;
    ring.reserve(static_cast<std::size_t>(ring_points));

    const double step = 2.0 * M_PI / static_cast<double>(ring_points);

    for (int i = 0; i < ring_points; ++i) {
      const double angle = step * static_cast<double>(i);
      // Point 的字段是 float, 这里显式窄化避免 -Wnarrowing 警告
      ring.push_back(
        Point{
          static_cast<float>(radius * std::cos(angle)),
          static_cast<float>(radius * std::sin(angle)),
          0.0F});
    }

    publishPointCloud(clear_ring_publisher_, ring, "base_link");
  }//生成 base_link 系环点并发布, 让代价图沿射线清除旧红色区域
