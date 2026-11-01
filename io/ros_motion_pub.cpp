void publishMotionFrame(bool control, double vx, double vy)
  {
    double vx_scale = kMotionSpeedScale;
    double vy_scale = kMotionSpeedScale;
    int control_value = 1;
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      vx_scale = motion_vx_scale_;
      vy_scale = motion_vy_scale_;
      control_value = motion_control_;
    }

    // 先做保方向限幅: 任一轴超过单轴上限时, 两轴按同一比例等比缩小
    limitMotionSpeed(vx, vy);

    // 12 位有符号速度量: 低 12 位为有效数据, 负数为补码
    // 下发前对 vy 取反: 下位机对 vy 的符号约定与导航侧相反 (横向分量整体反号)
    const uint16_t vx_raw = encodeMotionRaw(vx, vx_scale);
    const uint16_t vy_raw = encodeMotionRaw(-vy, vy_scale);

    std_msgs::msg::UInt8MultiArray msg;
    msg.data.resize(8);
    // control 位: 运动时取参数 motion_control (默认 1), 停车时恒为 0
    const uint8_t control_bit = control ? static_cast<uint8_t>(
      (std::clamp(control_value, 0, 255) != 0) ? 1 : 0) : 0U;
    msg.data[0] = static_cast<uint8_t>(control_bit & 0x01U);  // bit0=control, bit1=shoot(0)
    msg.data[1] = 0U;                 // tar_yaw    高 8 位 (导航不涉及)
    msg.data[2] = 0U;                 // tar_yaw    低 8 位
    msg.data[3] = 0U;                 // tar_pitch  高 8 位 (导航不涉及)
    msg.data[4] = 0U;                 // tar_pitch  低 8 位
    msg.data[5] = static_cast<uint8_t>((vx_raw >> 4) & 0xFF);       // vx 高 8 位
    msg.data[6] = static_cast<uint8_t>(((vx_raw & 0x0F) << 4) |    // vx 低 4 位
      ((vy_raw >> 8) & 0x0F));                                     // vy 高 4 位
    msg.data[7] = static_cast<uint8_t>(vy_raw & 0xFF);              // vy 低 8 位

    motion_publisher_->publish(msg);

    // 同一份 8 字节直接写进 CAN 总线 (开启 can_enabled 时)
    // 这样即使没有任何桥接节点, candump 也能看到 0xFF 报文
    if (can_enabled_) {
      canFrameFromMotion(msg.data.data());
    }
    // 职责: 组装 8 字节运动帧(control 位 + vx/vy 各 12 位, vy 下发取反) -> 发 /motion -> 可选 CAN 直发
  }