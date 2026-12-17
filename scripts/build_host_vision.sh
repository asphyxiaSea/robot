#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")/.."
mkdir -p host_ws
cd host_ws
colcon build --base-paths ../robot_ws/src/camera/src ../robot_ws/src/depth/src --executor sequential
