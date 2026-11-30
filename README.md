# shaobing
cd /home/lele/aaaaa_mine_NJIT_Vision_Gen2
source /opt/ros/humble/setup.bash
source /home/lele/source_code_from_git/ws_livox/install/setup.bash
colcon build --packages-select real_navigation --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch real_navigation realtime_pgm.launch.py
# 让"障碍背后阴影"被整清成空闲且不再残留（核心开关）
ros2 param set /real_navigation_node costmap_auto_clear_while_moving true
ros2 param set /real_navigation_node costmap_auto_clear_period 2.0   # 1 Hz 巡检，实际约 2~3 s 清一次

# 想验证"基准重贴"是不是主因时，可再关掉基准 marking
ros2 param set /real_navigation_node dynamic_obstacle_mark_static_baseline false
