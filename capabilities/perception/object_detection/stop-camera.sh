if [ "$1" = oak ]; then
    docker exec robot_ros_humble pkill -INT -f '^python3 /home/ws/capabilities/perception/object_detection/camera[.]py oak$' || true
fi
