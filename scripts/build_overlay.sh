#!/bin/bash
set -e
source /home/ws/scripts/underlay.bash
cd /home/ws/robot_ws
colcon build --cmake-force-configure --base-paths src --executor sequential
