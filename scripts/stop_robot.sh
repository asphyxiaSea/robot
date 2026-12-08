#!/bin/bash
set -u

CONTAINER="robot_ros_humble"

PATTERN='[r]os2 launch /home/ws/robot_ws/robot_bringup.launch.py'

PATTERN_ALL='[r]os2 launch|[u]gv_bringup|[u]gv_driver|[b]ase_node|[i]mu_filter_madgwick|[r]obot_state_publisher|[y]dlidar_ros2_driver_node|[r]f2o_laser_odometry_node|[a]sync_slam_toolbox_node|[s]tatic_tf_base_to_laser|[l]pms_ig2_node|[q]uat_to_euler_node|[i]mudata_rad_to_deg_node'

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
    echo "机器人容器未运行"
    exit 0
fi

get_pids() {
    docker exec "$CONTAINER" pgrep -f "$PATTERN_ALL" 2>/dev/null || true
}

PIDS=$(get_pids)

if [[ -z "$PIDS" ]]; then
    echo "没有检测到机器人相关进程"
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
LAUNCH_PIDS=$(docker exec "$CONTAINER" \
    pgrep -f "$PATTERN" 2>/dev/null || true)

for PID in $LAUNCH_PIDS; do
    docker exec "$CONTAINER" kill -INT "$PID" 2>/dev/null || true
done

# 等待15秒
for ((i=1; i<=15; i++)); do
    if [[ -z "$(get_pids)" ]]; then
        echo "机器人系统已正常停止"
        exit 0
    fi
    echo "等待正常退出... ${i}/15"
    sleep 1
done

# 3. TERM清理残留节点
echo "正常停止超时，正在清理残留进程..."

PIDS=$(get_pids)

for PID in $PIDS; do
    docker exec "$CONTAINER" kill -TERM "$PID" 2>/dev/null || true
done

sleep 5

# 4. KILL强制清理
PIDS=$(get_pids)

if [[ -n "$PIDS" ]]; then
    echo "仍有进程残留，执行强制清理..."

    for PID in $PIDS; do
        docker exec "$CONTAINER" kill -KILL "$PID" 2>/dev/null || true
    done
fi

sleep 2

# 5. 最终检查
PIDS=$(get_pids)

if [[ -z "$PIDS" ]]; then
    echo "机器人相关进程已全部停止"
    echo "Docker容器保持运行"
    exit 0
else
    echo "错误：仍有进程无法停止"
    docker exec "$CONTAINER" pgrep -af "$PATTERN_ALL"
    exit 1
fi
