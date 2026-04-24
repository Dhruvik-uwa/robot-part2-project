#!/usr/bin/env bash
set -euo pipefail

cd /root/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch team15_part2 part2_mission.launch.py
