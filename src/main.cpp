#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "realtime_pgm_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  int code = 0;

  try {
    auto node = std::make_shared<nav::RealtimePgmNode>(rclcpp::NodeOptions{});
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("main"), "节点异常退出: %s", e.what());
    code = 1;
  }

  rclcpp::shutdown();
  return code;
}
