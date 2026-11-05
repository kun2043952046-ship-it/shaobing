# nav_tasks —— 业务流程层, 依赖 nav_io (进而 nav_tools); 不许反向依赖 src/
#
# 单独验证能否编译:
#   source /opt/ros/humble/setup.bash
#   cmake -S tasks -B /tmp/build_tasks && cmake --build /tmp/build_tasks -j
cmake_minimum_required(VERSION 3.16)
project(nav_tasks CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# io/CMakeLists.txt 内部会按需引入 tools; 被上层引入时 nav_io 已存在, 跳过
if(NOT TARGET nav_io)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../io ${CMAKE_CURRENT_BINARY_DIR}/io)
endif()

add_library(nav_tasks STATIC
  cloud_pipeline.cpp
  dynamic_split.cpp
  pose_correction.cpp
  map_render.cpp
  map_io.cpp
  astar_planner.cpp
  hold_point.cpp
  chase.cpp
  motion_control.cpp
  debug_log.cpp
)

target_include_directories(nav_tasks PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(nav_tasks PUBLIC nav_io)

target_compile_options(nav_tasks PRIVATE -Wall -Wextra -Wpedantic)
