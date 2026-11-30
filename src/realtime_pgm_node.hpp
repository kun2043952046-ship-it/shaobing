#pragma once

// RealtimePgmNode: 只做 ROS 装配与回调转发 (见 docs/split/07_src_design.md)。
//   纯计算 -> tools/ ; 硬件 / ROS 话题 / 文件 -> io/ ; 业务流程 -> tasks/。
//   本头文件只声明"接线盒"需要的东西: 订阅/发布器/定时器 + 参数成员 + io 对象。

#include <linux/can.h>   // canid_t

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

// ---- tools 层 (纯计算, 不碰 ROS) ----
#include "constants.hpp"
#include "grid_geom.hpp"
#include "motion_codec.hpp"
#include "tf_math.hpp"
#include "types.hpp"

// ---- io 层 (唯一接触外部世界的地方) ----
#include "can_bus.hpp"
#include "debug_log_file.hpp"
#include "ros_cloud_pub.hpp"
#include "ros_motion_pub.hpp"
#include "ros_nav2_client.hpp"
#include "ros_path_pub.hpp"
#include "ros_pose_pub.hpp"
#include "timed_cloud.hpp"
#include "track_types.hpp"

// ---- tasks 层 (业务流程) ----
#include "astar_planner.hpp"
#include "chase.hpp"
#include "cloud_pipeline.hpp"
#include "debug_log.hpp"
#include "dynamic_split.hpp"
#include "hold_point.hpp"
#include "map_io.hpp"
#include "map_render.hpp"
#include "motion_control.hpp"
#include "pose_correction.hpp"
#include "state.hpp"

namespace nav
{

// 过渡期别名: 让从原 7937 行文件搬来的函数体改动最小 (类型已按层归位)
using Point = nav::tools::Point;
using Config = nav::tools::Config;
using HoldObstacleCluster = nav::tools::HoldObstacleCluster;
using PoseCorrection = nav::tools::PoseCorrection;
using LookaheadView = nav::tools::LookaheadView;
using TimedCloud = nav::io::TimedCloud;
using ChaseTrackPoint = nav::io::ChaseTrackPoint;

// 原代码在类内直接调用这些纯函数, 拆分后从 tools 命名空间引入
using nav::tools::kMotionMaxSpeed;
using nav::tools::kMotionSpeedScale;
using nav::tools::kSlowRadiusTime;
using nav::tools::computeMapSize;
using nav::tools::effectiveSlowRadius;
using nav::tools::multiplyMatrix;
using nav::tools::quaternionToMatrix;
using nav::tools::resolveAstarSpeed;
using nav::tools::yawFromMatrix;

class RealtimePgmNode : public rclcpp::Node
{
public:
  explicit RealtimePgmNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

private:
  // ---------------- 装配 ----------------
  void printConfig(const Config & config);
  void createMotionTimer();

  // ---------------- 回调 (薄壳: 解包 -> 交给 tasks/io) ----------------
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void planCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void localPlanCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void renderTimerCallback();
  void motionTimerCallback();
  // 代价图周期性自动清理: 仅在"车静止且未导航"时触发 (obstacle_layer 阴影残留兜底)
  void costmapAutoClearTick();
  // 参数热更新后把最新参数推给 io 发布器。
  //   之前 can_enabled / vx_scale / 点云限流等参数只在构造时注入一次, 于是
  //   `ros2 param set` 虽然返回 successful, 实际不生效 (静默无效) —— 特别是
  //   can_enabled 热打开后仍然不写 CAN, 表现为"参数改了车还是不动"。
  void refreshPublisherParams();
  rcl_interfaces::msg::SetParametersResult parameterCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  // ==================== ROS 实体 + tasks 状态 ====================
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::TimerBase::SharedPtr render_timer_;
  rclcpp::TimerBase::SharedPtr warn_timer_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_preview_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr history_image_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_correction_publisher_;
  // 外部修正输入订阅 (apply_pose_correction=false 时消费; 内部模式下忽略回环)
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_correction_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_obstacle_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr dynamic_obstacle_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr self_filtered_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clear_ring_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr hold_point_viz_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hold_point_status_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr chase_viz_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr chase_track_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr chase_status_publisher_;
  // 运动状态回显 (JSON, 5 Hz 节流): 供网页显示运动被拒/正在跟随的原因
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr motion_status_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_plan_subscription_;
  // Web 目标点订阅 (自建 A* 兜底规划器的终点) 与 A* 路径发布 (网页黄色显示)
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr astar_plan_publisher_;
  rclcpp::TimerBase::SharedPtr motion_timer_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr motion_publisher_;

  // ---- 代价图周期性自动清理 (仅静止/未导航时) 的巡检状态 ----
  rclcpp::TimerBase::SharedPtr costmap_auto_clear_timer_;
  double auto_clear_last_x_{0.0};      // 上次巡检位姿 (判断是否静止)
  double auto_clear_last_y_{0.0};
  bool auto_clear_pose_valid_{false};
  rclcpp::Time auto_clear_idle_since_{0, 0, RCL_ROS_TIME};  // 开始静止的时刻
  // 行驶中整清模式 (costmap_auto_clear_while_moving) 的上次清理时刻。
  //   与上面的"静止计时"完全独立: 该模式不看是否静止/导航, 只看周期。
  rclcpp::Time auto_clear_moving_last_{0, 0, RCL_ROS_TIME};
  // socket fd / 限频时间点 / 发送计数由 io/CanBus 持有 (见 can_bus_)
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  // ---------- io 层对象 (唯一接触 ROS 话题/服务/socket/文件的地方) ----------
  std::unique_ptr<nav::io::CanBus> can_bus_;
  std::unique_ptr<nav::io::RosCloudPublisher> cloud_pub_;
  std::unique_ptr<nav::io::RosPathPublisher> path_pub_;
  std::unique_ptr<nav::io::RosMotionPublisher> motion_pub_;
  std::unique_ptr<nav::io::RosPosePublisher> pose_pub_;
  std::unique_ptr<nav::io::Nav2ServiceClient> nav2_client_;
  std::unique_ptr<nav::io::DebugLogFile> debug_log_;

  // ---------- 任务层共享状态 (值全部搬进 tasks/state.hpp) ----------
  nav::tasks::State state_;

  // ==================== tasks 层对象 (业务流程) ====================
  // 构造顺序即依赖顺序: split -> pose -> debug_logger -> cloud -> map_io -> astar
  //   -> motion -> map_renderer -> hold_point -> chase
  std::unique_ptr<nav::tasks::DynamicSplitter> dynamic_split_;
  std::unique_ptr<nav::tasks::PoseCorrector> pose_corrector_;
  std::unique_ptr<nav::tasks::DebugLogger> debug_logger_;
  std::unique_ptr<nav::tasks::CloudPipeline> cloud_pipeline_;
  std::unique_ptr<nav::tasks::MapIo> map_io_;
  std::unique_ptr<nav::tasks::AstarPlanner> astar_planner_;
  std::unique_ptr<nav::tasks::MotionController> motion_controller_;
  std::unique_ptr<nav::tasks::MapRenderer> map_renderer_;
  std::unique_ptr<nav::tasks::HoldPointTask> hold_point_task_;
  std::unique_ptr<nav::tasks::ChaseTask> chase_task_;
};

}  // namespace nav
