set -eo pipefail
case "$1" in
  hik|usb) exec .venv/bin/python camera.py "$1" ;;
  oak) docker exec robot_ros_humble bash -c 'source /opt/ros/humble/setup.bash; exec python3 /home/ws/capabilities/perception/object_detection/camera.py oak' | .venv/bin/python camera.py relay ;;
esac
