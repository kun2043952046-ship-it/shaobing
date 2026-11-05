# nav_io —— 硬件与外部交互层 (需要 rclcpp 与消息依赖), 依赖纯计算层 nav_tools
#
# 单独验证能否编译:
#   source /opt/ros/humble/setup.bash
#   cmake -S io -B /tmp/build_io && cmake --build /tmp/build_io -j
#
# 接入 ROS 包时: 删掉下面三行(project 段), 在外层 CMakeLists 里用
#   add_subdirectory(io)
# 引入即可, 外层再用 target_link_libraries(<exe> nav_io)。
cmake_minimum_required(VERSION 3.16)
project(nav_io CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ---------- 依赖: 纯计算层 + ROS 消息 ----------
# 独立构建 io 时自动引入 tools; 被上层 add_subdirectory 引入时 tools 已存在, 跳过
if(NOT TARGET nav_tools)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../tools ${CMAKE_CURRENT_BINARY_DIR}/tools)
endif()

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

add_library(nav_io STATIC
  can_bus.cpp
  ros_cloud_pub.cpp
  ros_path_pub.cpp
  ros_motion_pub.cpp
  ros_pose_pub.cpp
  ros_stamp.cpp
  ros_nav2_client.cpp
  file_pcd.cpp
  file_bin.cpp
  file_yaml.cpp
  debug_log_file.cpp
)

target_include_directories(nav_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(nav_io PUBLIC nav_tools)

# io 层: 允许 rclcpp / 消息包, 但仍不允许 include tasks 层
foreach(dep rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs nav2_msgs)
  target_include_directories(nav_io PUBLIC ${${dep}_INCLUDE_DIRS})
  target_link_libraries(nav_io PUBLIC ${${dep}_LIBRARIES})
  target_compile_definitions(nav_io PUBLIC ${${dep}_DEFINITIONS})
endforeach()

target_compile_options(nav_io PRIVATE -Wall -Wextra -Wpedantic)
