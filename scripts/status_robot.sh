#!/bin/bash
set -e

CONTAINER="robot_ros_humble"

echo "========== Docker 容器 =========="

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
    echo "容器未运行或不存在"
    exit 1
fi

echo "容器运行中: $CONTAINER"

echo
echo "========== ROS2 系统 =========="

if docker exec "$CONTAINER" pgrep -f \
    '^([^ ]*/)?(python3([.][0-9]+)? +([^ ]*/)?)?ros2 +launch +(/home/ws/robot_ws/|robot_bringup +)robot_bringup[.]launch[.]py( |$)' >/dev/null; then
    echo "机器人总启动程序运行中"
else
    echo "机器人总启动程序未运行"
fi

docker exec "$CONTAINER" bash -c '
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=20

    echo
    echo "========== ROS2 节点 =========="
    ros2 node list

    echo
    echo "========== ROS2 话题 =========="
    ros2 topic list

    echo
    echo "========== 关键话题 =========="

    for TOPIC in /scan /imu/data_raw /imu/data /odom /odom_rf2o /map /cmd_vel /voltage /tf /tf_static; do
        echo
        echo "--- $TOPIC ---"
        ros2 topic info "$TOPIC" 2>/dev/null || echo "话题未注册"
    done
'
