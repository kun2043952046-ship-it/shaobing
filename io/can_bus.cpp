 bool openCanSocket()
  {
    closeCanSocket();

    can_socket_fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    if (can_socket_fd_ < 0) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "创建 CAN socket 失败: %s", std::strerror(errno));
      return false;
    }

    struct ifreq ifr;
    std::memset(&ifr, 0, sizeof(ifr));
    std::strncpy(ifr.ifr_name, can_interface_.c_str(), IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    if (::ioctl(can_socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "找不到 CAN 接口 %s: %s (请先执行 ip link set %s up)",
        can_interface_.c_str(), std::strerror(errno),
        can_interface_.c_str());
      closeCanSocket();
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
        get_logger(), *get_clock(), 2000,
        "绑定 CAN 接口 %s 失败: %s",
        can_interface_.c_str(), std::strerror(errno));
      closeCanSocket();
      return false;
    }

    RCLCPP_INFO(
      get_logger(),
      "SocketCAN 已就绪: %s, 帧 ID=0x%03X, 直发周期 %d ms",
      can_interface_.c_str(), can_id_, can_send_period_ms_);
    return true;
    // 职责: socket / ioctl(SIOCGIFINDEX) / bind 建 SocketCAN 链路, 失败打错并返回 false (下次重试) 
    //直接与硬件通信的底层大门。它通过 socket() 建通道、ioctl() 找网卡 ID、bind() 绑定端口，
    //建立了一个高可靠性、防资源泄漏的 SocketCAN 链路
  } 
  void closeCanSocket()
  {
    if (can_socket_fd_ >= 0) {
      ::close(can_socket_fd_);
      can_socket_fd_ = -1;
    }
    // 职责: 关闭 CAN fd 并置 -1
  }
   void canFrameFromMotion(const uint8_t * data)
  {
    const auto now = std::chrono::steady_clock::now();
    const auto period = std::chrono::milliseconds(
      std::max(1, can_send_period_ms_));

    if (can_last_send_.time_since_epoch().count() != 0 &&
      now - can_last_send_ < period)
    {
      return;
    }
    can_last_send_ = now;

    if (can_socket_fd_ < 0) {
      if (!openCanSocket()) {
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
        get_logger(), *get_clock(), 1000,
        "CAN 发送失败 (ID=0x%03X): %s (接口可能 DOWN, 将自动重连)",
        can_id_, std::strerror(errno));
      closeCanSocket();
      return;
    }

    ++can_sent_frames_;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "CAN 直发 %s ID=0x%03X [8] %02X %02X %02X %02X %02X %02X %02X %02X "
      "(累计 %llu 帧)",
      can_interface_.c_str(), can_id_,
      frame.data[0], frame.data[1], frame.data[2], frame.data[3],
      frame.data[4], frame.data[5], frame.data[6], frame.data[7],
      static_cast<unsigned long long>(can_sent_frames_.load()));
    // 职责: 按 can_send_period_ms_ 节流组 can_frame 直写总线; 失败关 socket 待重连, 成功累加计数
  }
  