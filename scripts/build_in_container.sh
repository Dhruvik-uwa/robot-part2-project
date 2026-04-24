#!/usr/bin/env bash
set -euo pipefail

cd /root/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
