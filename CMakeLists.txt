# nav_core —— 五层结构整体构建 (纯 CMake, 供本地/CI 验证)
#
#   source /opt/ros/humble/setup.bash
#   cmake -S . -B build_nav && cmake --build build_nav -j
#
# 依赖方向: tools(纯计算) <- io(ROS/socket/文件) <- tasks(业务流程) <- src(装配)
# 若要用 colcon 构建, 需要在本目录补 package.xml 并把本文件改成 ament_cmake
# (写法见 docs/split/06_other_files.md 第 3 节)。
cmake_minimum_required(VERSION 3.16)
project(nav_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks)

add_executable(test_navigation_node
  src/main.cpp
  src/realtime_pgm_node.cpp
  src/callbacks.cpp
  src/parameter_callback.cpp
)
target_include_directories(test_navigation_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(test_navigation_node PRIVATE nav_tasks)
target_compile_options(test_navigation_node PRIVATE -Wall -Wextra -Wpedantic)
