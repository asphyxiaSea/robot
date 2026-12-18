#!/usr/bin/env bash
set -eo pipefail
cd /home/ws/robot_ws
source /home/ws/scripts/underlay.bash
case "$1" in
  build) exec colcon build --base-paths src --packages-up-to yolo_rgbd_bridge ;;
  camera) file=oak_d_lite.launch.py ;;
  map) file=rtabmap_rgbd.launch.py ;;
  yolo) shift; source install/local_setup.bash; exec ros2 launch yolo_rgbd_bridge bridge.launch.py "$@" ;;
  *) echo "Usage: bash oak.sh build|camera|map|yolo [launch arguments]"; exit 2 ;;
esac
shift
source install/local_setup.bash
exec ros2 launch oak_camera "$file" "$@"
