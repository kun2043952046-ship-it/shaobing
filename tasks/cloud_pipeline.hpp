#pragma once

// CloudPipeline: 业务流程 (见 docs/split/04_tasks.md)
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

class CloudPipeline
{
public:
  CloudPipeline(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, DynamicSplitter & split_, PoseCorrector & pose_, DebugLogger & logger_task_, nav::io::RosCloudPublisher & cloud_pub_);

  void cloudCallback( const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void pruneHistory(const rclcpp::Time & now);

private:
  State & s_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  DynamicSplitter & split_;
  PoseCorrector & pose_;
  DebugLogger & logger_task_;
  nav::io::RosCloudPublisher & cloud_pub_;
};

}  // namespace nav::tasks
