#!/bin/bash
set -u

CONTAINER="robot_ros_humble"

PATTERN='^([^ ]*/)?(python3([.][0-9]+)? +([^ ]*/)?)?ros2 +launch +(/home/ws/robot_ws/|robot_bringup +)robot_bringup[.]launch[.]py( |$)'

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
    echo "机器人容器未运行"
    exit 0
fi

get_pids() {
    docker exec "$CONTAINER" pgrep -f "$PATTERN" || { [[ $? == 1 ]] || return 2; }
}

PIDS=$(get_pids) || exit 1

if [[ -z "$PIDS" ]]; then
    echo "No managed bringup. Independent nodes left running."
    exit 0
fi

echo "正在停止机器人系统..."

# 1. 发送零速度指令
docker exec "$CONTAINER" bash -c '
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=20
    timeout 5s ros2 topic pub --once /cmd_vel \
        geometry_msgs/msg/Twist \
        "{linear: {x: 0.0}, angular: {z: 0.0}}"
' || echo "警告：停车指令发送失败"

# 2. 优雅停止整机 Launch
for PID in $PIDS; do
    docker exec "$CONTAINER" kill -INT "$PID" || exit 1
done

for ((i=1; i<=20; i++)); do
    PIDS=$(get_pids) || exit 1
    if [[ -z "$PIDS" ]]; then
        echo "Bringup exited. Independent services were left running."
        exit 0
    fi
    sleep 1
done
echo "Bringup still running. Check scripts/status_robot.sh." >&2
exit 1
