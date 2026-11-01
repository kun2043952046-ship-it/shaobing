 static bool hasField(
    const sensor_msgs::msg::PointCloud2 & cloud,
    const std::string & field_name)
  {
    for (const auto & field : cloud.fields) {
      if (field.name == field_name) {
        return true;
      }
    }
    return false;
    // 职责: 检查 PointCloud2 是否含指定字段名 (static, 无成员访问)
  }