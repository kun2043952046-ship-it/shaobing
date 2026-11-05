#include "ros_motion_pub.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>

#include "constants.hpp"
#include "motion_codec.hpp"

namespace nav::io
{

RosMotionPublisher::RosMotionPublisher(
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr publisher,
  CanBus * can)
: publisher_(std::move(publisher)),
  can_(can)
{
}

void RosMotionPublisher::setParams(const MotionFrameParams & params)
{
  std::lock_guard<std::mutex> lock(params_mutex_);
  params_ = params;
}

MotionFrameParams RosMotionPublisher::params() const
{
  std::lock_guard<std::mutex> lock(params_mutex_);
  return params_;
}

void RosMotionPublisher::publishMotionFrame(
  bool control, double vx, double vy)
{
  MotionFrameParams params;

  {
    std::lock_guard<std::mutex> lock(params_mutex_);
    params = params_;
  }

  // 先做保方向限幅: 任一轴超过单轴上限时, 两轴按同一比例等比缩小
  nav::tools::limitMotionSpeed(vx, vy);

  // 12 位有符号速度量: 低 12 位为有效数据, 负数为补码
  // 下发前对 vy 取反: 下位机对 vy 的符号约定与导航侧相反 (横向分量整体反号)
  const uint16_t vx_raw = nav::tools::encodeMotionRaw(vx, params.vx_scale);
  const uint16_t vy_raw = nav::tools::encodeMotionRaw(-vy, params.vy_scale);

  std_msgs::msg::UInt8MultiArray msg;
  msg.data.resize(8);
  // control 位: 运动时取参数 motion_control (默认 1), 停车时恒为 0
  const uint8_t control_bit = control ? static_cast<uint8_t>(
    (std::clamp(params.control_value, 0, 255) != 0) ? 1 : 0) : 0U;
  msg.data[0] = static_cast<uint8_t>(control_bit & 0x01U);  // bit0=control, bit1=shoot(0)
  msg.data[1] = 0U;                 // tar_yaw    高 8 位 (导航不涉及)
  msg.data[2] = 0U;                 // tar_yaw    低 8 位
  msg.data[3] = 0U;                 // tar_pitch  高 8 位 (导航不涉及)
  msg.data[4] = 0U;                 // tar_pitch  低 8 位
  msg.data[5] = static_cast<uint8_t>((vx_raw >> 4) & 0xFF);       // vx 高 8 位
  msg.data[6] = static_cast<uint8_t>(((vx_raw & 0x0F) << 4) |    // vx 低 4 位
    ((vy_raw >> 8) & 0x0F));                                     // vy 高 4 位
  msg.data[7] = static_cast<uint8_t>(vy_raw & 0xFF);              // vy 低 8 位

  if (publisher_) {
    publisher_->publish(msg);
  }

  // 同一份 8 字节直接写进 CAN 总线 (开启 can_enabled 时)
  // 这样即使没有任何桥接节点, candump 也能看到 0xFF 报文
  if (params.can_enabled && can_ != nullptr) {
    can_->sendFrame(msg.data.data());
  }
}

}  // namespace nav::io
