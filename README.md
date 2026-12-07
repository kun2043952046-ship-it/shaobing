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
source /home/lele/source_code_from_git/ws_livox/install/setup.bash

# 关键变化: 把 Navigation/relocalization 也纳入发现范围, 并显式选中
colcon build --base-paths Navigation Navigation/relocalization \
  --packages-select real_navigation relocalization \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
ros2 launch real_navigation realtime_pgm.launch.py


