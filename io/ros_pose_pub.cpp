   void publishPoseCorrection(const PoseCorrection & c)
  {
    geometry_msgs::msg::PoseStamped correction;
    correction.header.stamp = get_clock()->now();
    correction.header.frame_id = "map";
    correction.pose.position.x = c.t[0];
    correction.pose.position.y = c.t[1];
    correction.pose.position.z = c.t[2];

    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    matrixToQuaternion(c.r, qx, qy, qz, qw);
    correction.pose.orientation.x = qx;
    correction.pose.orientation.y = qy;
    correction.pose.orientation.z = qz;
    correction.pose.orientation.w = qw;

    pose_correction_publisher_->publish(correction);
    // 职责: 修正量转 PoseStamped 并发布到 /pose_correction
  }