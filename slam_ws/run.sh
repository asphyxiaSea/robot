#!/usr/bin/env bash
set -eo pipefail
cd /home/ws/slam_ws
source /opt/ros/humble/setup.bash
source /home/ws/oak_ws/install/local_setup.bash
case "$1" in
 build) exec colcon build --packages-select robot_slam ;;
 map) shift; source install/local_setup.bash
      exec ros2 launch robot_slam fusion.launch.py "$@" ;;
 *) echo 'Usage: bash run.sh build | map mount:=external|rover|x,y,z,roll,pitch,yaw'; exit 2 ;;
esac
