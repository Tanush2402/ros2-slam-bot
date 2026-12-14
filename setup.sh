#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'Install ROS 2 Jazzy first.' >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-rosdep ros-jazzy-slam-toolbox ros-jazzy-joy ros-jazzy-tf2-tools ros-jazzy-nav2-map-server
if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then sudo rosdep init; fi
rosdep update
cd ros2_ws
if [[ ! -d src/ldlidar_stl_ros2 ]]; then
  git clone --recurse-submodules https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git src/ldlidar_stl_ros2
fi
git -C src/ldlidar_stl_ros2 rev-parse HEAD
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF
