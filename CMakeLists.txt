# real_navigation —— 五层结构: tools(纯计算) <- io(ROS/文件/socket) <- tasks(业务流程) <- src(装配)
#
# 构建 (colcon):
#   cd <workspace>            # 该目录需位于 src/ 下, 或把 Navigation 目录本身放进 src/
#   colcon build --packages-select real_navigation --symlink-install
#
# 快速本地验证 (不经 colcon):
#   source /opt/ros/humble/setup.bash
#   cmake -S . -B build_nav && cmake --build build_nav -j
cmake_minimum_required(VERSION 3.16)
project(real_navigation CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

# ---------- 三层静态库 (依赖方向单向, 见 docs/split/README.md) ----------
add_subdirectory(tools)     # nav_tools: 纯计算, 不链接 ROS
add_subdirectory(io)        # nav_io: 需要 rclcpp 与消息
add_subdirectory(tasks)     # nav_tasks: 业务流程

# ---------- 可执行: 只做 ROS 装配 ----------
add_executable(real_navigation_node
  src/main.cpp
  src/realtime_pgm_node.cpp
  src/callbacks.cpp
  src/parameter_callback.cpp
)

target_include_directories(real_navigation_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
# 注意: ament_target_dependencies 用的是"无关键字"签名, 这里必须保持一致
target_link_libraries(real_navigation_node nav_tasks)
ament_target_dependencies(real_navigation_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  nav2_msgs
)

# SocketCAN 直发: linux/can.h 属于内核头文件, 无需额外 find_package

install(TARGETS real_navigation_node
  DESTINATION lib/${PROJECT_NAME}
)

# 行为树 XML 在 launch/behavior_trees/ 下, 随 launch 一起安装
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)

# 网页 / 桥接 / 诊断脚本: launch 以 executable='xxx.py' 从 lib/<pkg> 启动
install(PROGRAMS
  scripts/pgm_viewer.py
  scripts/nav2_bridge.py
  scripts/diag_logger.py
  DESTINATION lib/${PROJECT_NAME}
)

# 调试日志目录 (逐帧点云统计 CSV + 异常帧 PCD 快照):
#   安装一份占位目录, 使 launch 的 debug_log_dir 默认值
#   (share/${PROJECT_NAME}/debug_log) 开箱即用。
#   注意: 工作区顶层的 log/ 是 colcon 自己的构建日志目录, 不能拿来用。
install(DIRECTORY debug_log
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
)

# 加固: 编辑器重写脚本后可能丢失执行位, symlink-install 下 libexec 是软链接,
#   权限跟随源文件, 会导致 launch 报 "executable 'xxx.py' not found"。
install(CODE "
  execute_process(COMMAND chmod +x
    \"\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/pgm_viewer.py\"
    \"\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/nav2_bridge.py\"
    \"\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/diag_logger.py\")
")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
