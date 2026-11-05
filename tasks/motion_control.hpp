#pragma once

// MotionController: 业务流程 (见 docs/split/04_tasks.md)
//   只依赖 nav::tasks::State 与 io/tools, 不反向依赖 src。

#include "state.hpp"

// io 层 (依赖单向: tasks -> io -> tools)
#include "debug_log_file.hpp"
#include "file_bin.hpp"
#include "file_pcd.hpp"
#include "file_yaml.hpp"
#include "ros_cloud_pub.hpp"
#include "ros_motion_pub.hpp"
#include "ros_nav2_client.hpp"
#include "ros_path_pub.hpp"
#include "ros_pose_pub.hpp"

// ROS 消息
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// tools 层
#include "constants.hpp"
#include "grid.hpp"
#include "grid_clearance.hpp"
#include "grid_cluster.hpp"
#include "grid_geom.hpp"
#include "motion_codec.hpp"
#include "registration.hpp"
#include "tf_math.hpp"

namespace nav::tasks
{

namespace io = nav::io;

// 同层类的前置声明 (依赖注入用; 定义见各自的 .hpp)
class CloudPipeline;
class DynamicSplitter;
class PoseCorrector;
class DebugLogger;
class MapIo;
class MapRenderer;
class AstarPlanner;
class HoldPointTask;
class ChaseTask;
class MotionController;

class MotionController
{
public:
  MotionController(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, nav::io::RosMotionPublisher & motion_pub_);

  bool computeFollowCommand( const std::vector<Point> & plan, double odom_x, double odom_y, double odom_yaw, double & vx, double & vy, double cruise_speed_override = -1.0, double slow_radius_override = -1.0);
  bool computeAstarFollowCommand( const std::vector<Point> & plan, double odom_x, double odom_y, double odom_yaw, double & vx, double & vy);
  void startMotion();
  void stopMotion(const char * reason);

private:
  State & s_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  nav::io::RosMotionPublisher & motion_pub_;
};

}  // namespace nav::tasks
