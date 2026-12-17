#!/usr/bin/env bash
set -eo pipefail
cd /home/ws/oak_ws
source /opt/ros/humble/setup.bash
case "$1" in
  build) exec colcon build --packages-select oak_camera ;;
  camera) file=oak_d_lite.launch.py ;;
  map) file=rtabmap_rgbd.launch.py ;;
  *) echo "Usage: bash run.sh build|camera|map [launch arguments]"; exit 2 ;;
esac
shift
source install/local_setup.bash
exec ros2 launch oak_camera "$file" "$@"
