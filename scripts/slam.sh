#!/usr/bin/env bash
set -eo pipefail
cd /home/ws/robot_ws
source /home/ws/scripts/underlay.bash
case "$1" in
 build) exec colcon build --base-paths src --packages-up-to robot_slam ;;
 map) shift; source install/local_setup.bash
      exec ros2 launch robot_slam fusion.launch.py "$@" ;;
 *) echo 'Usage: bash run.sh build | map mount:=external|rover|x,y,z,roll,pitch,yaw'; exit 2 ;;
esac
