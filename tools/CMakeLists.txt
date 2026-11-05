# nav_tools —— 纯计算库, 不链接 ROS
#
# 单独验证能否编译:
#   cmake -S tools -B /tmp/build_tools && cmake --build /tmp/build_tools -j
#
# 接入 ROS 包时: 删掉下面三行(project 段), 在外层 CMakeLists 里用
#   add_subdirectory(tools)
# 引入即可, 外层再用 target_link_libraries(<exe> nav_tools)。
cmake_minimum_required(VERSION 3.16)
project(nav_tools CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(nav_tools STATIC
  tf_math.cpp
  registration.cpp
  grid.cpp
  grid_geom.cpp
  grid_cluster.cpp
  grid_clearance.cpp
)

target_include_directories(nav_tools PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# 纯计算层: 只允许标准库, 出现 rclcpp / sensor_msgs 即视为层次错误
target_compile_options(nav_tools PRIVATE -Wall -Wextra -Wpedantic)
