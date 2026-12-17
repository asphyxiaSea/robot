#!/usr/bin/env bash
set -eo pipefail
cd /home/ws/robot_ws
source /home/ws/scripts/underlay.bash
case "$1" in
  build) exec colcon build --base-paths src --packages-up-to oak_camera ;;
  camera) file=oak_d_lite.launch.py ;;
  map) file=rtabmap_rgbd.launch.py ;;
  *) echo "Usage: bash run.sh build|camera|map [launch arguments]"; exit 2 ;;
esac
shift
source install/local_setup.bash
exec ros2 launch oak_camera "$file" "$@"
