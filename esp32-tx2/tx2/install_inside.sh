#!/bin/bash
# robot.sh runs this once inside a new container: it installs all that the robot needs.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
# The ROS server can be so slow over IPv6 that the download hangs. Over IPv4 it was fine
printf 'Acquire::ForceIPv4 "true";\nAcquire::Retries "5";\n' > /etc/apt/apt.conf.d/80sathi
apt-get update
apt-get install -y --no-install-recommends \
  build-essential ca-certificates git python3-colcon-common-extensions \
  python3-numpy python3-opencv python3-serial python3-yaml tini \
  ros-humble-nav2-amcl ros-humble-nav2-lifecycle-manager ros-humble-nav2-map-server \
  ros-humble-rmw-fastrtps-cpp ros-humble-slam-toolbox ros-humble-tf2-ros

# The driver of the RPLIDAR C1, from its maker. Always this version, because we have read it
mkdir -p /opt/lidar/src
cd /opt/lidar
git clone -q https://github.com/Slamtec/sllidar_ros2 src/sllidar_ros2
git -C src/sllidar_ros2 checkout -q 34300099
set +u; . /opt/ros/humble/setup.bash; set -u
MAKEFLAGS=-j2 colcon build --packages-select sllidar_ros2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
rm -rf build log src /var/lib/apt/lists/*
apt-get clean
