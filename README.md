# shaobing
cd /home/lele/aaaaa_mine_NJIT_Vision_Gen2
source /opt/ros/humble/setup.bash
source /home/lele/source_code_from_git/ws_livox/install/setup.bash
colcon build --packages-select real_navigation --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch real_navigation realtime_pgm.launch.py


 cd /home/lele/aaaaa_mine_NJIT_Vision_Gen2
 source /opt/ros/humble/setup.bash
 source /home/lele/source_code_from_git/ws_livox/install/setup.bash   # 驱动 + fast_lio
 colcon build --packages-select real_navigation --symlink-install
 source install/setup.bash                                            # 本包

 ros2 launch real_navigation realtime_pgm.launch.py