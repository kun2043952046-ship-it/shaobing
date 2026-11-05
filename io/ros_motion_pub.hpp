#pragma once

// 8 字节运动帧打包与下发 (/motion, 可选 SocketCAN 直发)。
//   业务侧只给 (control, vx, vy); 量化系数与 control 位由参数决定。

#include <memory>
#include <mutex>

#include "rclcpp/publisher.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

#include "can_bus.hpp"

namespace nav::io
{

// 由 params.yaml 的 motion_* / can_* 键填充
struct MotionFrameParams
{
  double vx_scale{200.0};      // motion_vx_scale
  double vy_scale{200.0};      // motion_vy_scale
  int control_value{1};        // motion_control
  bool can_enabled{false};     // can_enabled
};

class RosMotionPublisher
{
public:
  RosMotionPublisher(
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr publisher,
    CanBus * can);

  // 参数热更新 (parameterCallback 调用)
  void setParams(const MotionFrameParams & params);

  MotionFrameParams params() const;

  // 源码行 3432-3474 · publishMotionFrame
  //   组装 8 字节运动帧(control 位 + vx/vy 各 12 位, vy 下发取反) -> 发 /motion -> 可选 CAN 直发
  void publishMotionFrame(bool control, double vx, double vy);

private:
  mutable std::mutex params_mutex_;
  MotionFrameParams params_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr publisher_;
  CanBus * can_{nullptr};
};

}  // namespace nav::io
