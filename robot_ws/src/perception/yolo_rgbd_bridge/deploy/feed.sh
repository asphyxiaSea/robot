#!/bin/bash
# Runs only inside robot_ros_humble. Stop only our own launch process.
set -eo pipefail
state=/run/oak-rgbd-feed.pid
case "$1" in
  stop)
    [[ -s "$state" ]] || exit 0
    read -r pid < "$state"
    [[ "$pid" =~ ^[1-9][0-9]*$ ]] || exit 1
    own_launch() {
      [[ -r /proc/$pid/environ ]] && grep -zqx 'OAK_FEED_OWNER=vision-dashboard' "/proc/$pid/environ" 2>/dev/null
    }
    if own_launch; then
      # Release the USB pipeline while its ROS context is still valid.
      if grep -zqx 'start_camera:=true' "/proc/$pid/cmdline"; then
        source /home/ws/scripts/overlay.bash
        timeout 5 ros2 service call /oak/stop_camera std_srvs/srv/Trigger '{}' || true
      fi
      own_launch || exit 0
      kill -INT "$pid"
      for i in {1..29}; do own_launch || exit 0; sleep .2; done
      exit 1
    fi
    exit 0 ;;
  start) ;;
  *) exit 2 ;;
esac
exec 9>/run/oak-rgbd-feed.lock
flock -n 9 || exit 1
: > "$state"
source /home/ws/scripts/overlay.bash
mode=$(python3 - <<'PY'
import rclpy, time
rclpy.init()
node = rclpy.create_node("oak_feed_probe")
end = time.monotonic() + 2.5
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=.1)
names = node.get_node_names()
topics = ["/oak/rgb/image_rect", "/oak/stereo/image_raw", "/oak/rgb/camera_info"]
if "yolo_rgbd_bridge" in names:
    print("external")
elif "oak" in names or any(node.count_publishers(t) for t in topics):
    print("false")
else:
    print("true")
node.destroy_node()
rclpy.shutdown()
PY
)
if [[ "$mode" == external ]]; then
    echo "Using external bridge; leaving its lifecycle to the owner."
    exit 0
fi
echo "Starting OAK feed, start_camera=$mode"
export OAK_FEED_OWNER=vision-dashboard
echo "$$" > "$state"
exec bash /home/ws/scripts/oak.sh yolo start_camera:="$mode"
