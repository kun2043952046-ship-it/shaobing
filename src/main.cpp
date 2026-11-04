int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<RealtimePgmNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
  // 职责: rclcpp::init -> 构造 RealtimePgmNode -> spin -> shutdown
}