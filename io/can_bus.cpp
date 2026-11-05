#include "can_bus.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <utility>

namespace nav::io
{

CanBus::CanBus(
  rclcpp::Logger logger,
  rclcpp::Clock::SharedPtr clock,
  std::string interface_name,
  canid_t can_id,
  int send_period_ms)
: logger_(std::move(logger)),
  clock_(std::move(clock)),
  interface_name_(std::move(interface_name)),
  can_id_(can_id),
  send_period_ms_(std::max(1, send_period_ms))
{
}

CanBus::~CanBus()
{
  close();
}

bool CanBus::open()
{
  close();

  can_socket_fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  if (can_socket_fd_ < 0) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 2000,
      "创建 CAN socket 失败: %s", std::strerror(errno));
    return false;
  }

  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, interface_name_.c_str(), IFNAMSIZ - 1);
  ifr.ifr_name[IFNAMSIZ - 1] = '\0';

  if (::ioctl(can_socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 2000,
      "找不到 CAN 接口 %s: %s (请先执行 ip link set %s up)",
      interface_name_.c_str(), std::strerror(errno),
      interface_name_.c_str());
    close();
    return false;
  }

  struct sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (::bind(
      can_socket_fd_, reinterpret_cast<struct sockaddr *>(&addr),
      sizeof(addr)) < 0)
  {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 2000,
      "绑定 CAN 接口 %s 失败: %s",
      interface_name_.c_str(), std::strerror(errno));
    close();
    return false;
  }

  RCLCPP_INFO(
    logger_,
    "SocketCAN 已就绪: %s, 帧 ID=0x%03X, 直发周期 %d ms",
    interface_name_.c_str(), can_id_, send_period_ms_);
  return true;
}

void CanBus::close()
{
  if (can_socket_fd_ >= 0) {
    ::close(can_socket_fd_);
    can_socket_fd_ = -1;
  }
}

void CanBus::configure(
  const std::string & interface_name, canid_t can_id, int send_period_ms)
{
  const bool interface_changed = (interface_name != interface_name_);

  interface_name_ = interface_name;
  can_id_ = can_id;
  send_period_ms_ = std::max(1, send_period_ms);

  if (interface_changed) {
    close();
  }
}

void CanBus::sendFrame(const std::uint8_t * data)
{
  const auto now = std::chrono::steady_clock::now();
  const auto period = std::chrono::milliseconds(send_period_ms_);

  if (can_last_send_.time_since_epoch().count() != 0 &&
    now - can_last_send_ < period)
  {
    return;
  }
  can_last_send_ = now;

  if (can_socket_fd_ < 0) {
    if (!open()) {
      return;
    }
  }

  struct can_frame frame;
  std::memset(&frame, 0, sizeof(frame));
  frame.can_id = can_id_;
  frame.can_dlc = 8;
  for (std::size_t i = 0; i < 8; ++i) {
    frame.data[i] = data[i];
  }

  const ssize_t nbytes = ::write(can_socket_fd_, &frame, sizeof(frame));
  if (nbytes < 0) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 1000,
      "CAN 发送失败 (ID=0x%03X): %s (接口可能 DOWN, 将自动重连)",
      can_id_, std::strerror(errno));
    close();
    return;
  }

  ++can_sent_frames_;
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000,
    "CAN 直发 %s ID=0x%03X [8] %02X %02X %02X %02X %02X %02X %02X %02X "
    "(累计 %llu 帧)",
    interface_name_.c_str(), can_id_,
    frame.data[0], frame.data[1], frame.data[2], frame.data[3],
    frame.data[4], frame.data[5], frame.data[6], frame.data[7],
    static_cast<unsigned long long>(can_sent_frames_.load()));
}

}  // namespace nav::io
