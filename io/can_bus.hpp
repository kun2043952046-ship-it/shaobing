#pragma once

// SocketCAN 直发: 系统调用层 (建链 / 关链 / 限频发送)。
//   业务侧只提供 8 字节运动帧 (见 ros_motion_pub), 本类负责把它写到总线上。

#include <linux/can.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>

#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

namespace nav::io
{

class CanBus
{
public:
  CanBus(
    rclcpp::Logger logger,
    rclcpp::Clock::SharedPtr clock,
    std::string interface_name,
    canid_t can_id,
    int send_period_ms);

  ~CanBus();

  CanBus(const CanBus &) = delete;
  CanBus & operator=(const CanBus &) = delete;

  // 源码行 3487-3536 · openCanSocket
  //   socket / ioctl(SIOCGIFINDEX) / bind 建 SocketCAN 链路, 失败打错并返回 false (下次重试)
  bool open();

  // 源码行 3478-3484 · closeCanSocket
  void close();

  // 参数热更新 (can_interface / can_id / can_send_period_ms 变更时调用)
  //   接口变更后关闭 socket, 由下次发送时自动重连
  void configure(
    const std::string & interface_name, canid_t can_id, int send_period_ms);

  bool isOpen() const {return can_socket_fd_ >= 0;}

  // 源码行 3540-3586 · canFrameFromMotion
  //   按 can_send_period_ms_ 节流组 can_frame 直写总线; 失败关 socket 待重连, 成功累加计数
  void sendFrame(const std::uint8_t * data);

  std::uint64_t sentFrames() const {return can_sent_frames_.load();}

  const std::string & interfaceName() const {return interface_name_;}

  canid_t canId() const {return can_id_;}

private:
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  std::string interface_name_;
  canid_t can_id_{0xFF};
  int send_period_ms_{10};

  int can_socket_fd_{-1};
  std::chrono::steady_clock::time_point can_last_send_{};
  std::atomic<std::uint64_t> can_sent_frames_{0};
};

}  // namespace nav::io
