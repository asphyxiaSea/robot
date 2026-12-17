#!/bin/bash
set -e

CONTAINER="robot_ros_humble"
MODE="${1:-mapping}"
RVIZ=false

if [[ "${2:-}" == "--rviz" ]]; then
    RVIZ=true
fi

if [[ "$MODE" != "mapping" ]]; then
    echo "不支持的启动模式: $MODE"
    exit 1
fi

# 防止脚本被同时执行
exec 9>"$HOME/robot/scripts/.start_robot.lock"
if ! flock -n 9; then
    echo "机器人启动脚本已经运行"
    exit 1
fi

docker start "$CONTAINER" >/dev/null

# 检查总启动程序及独立设备节点
PATTERN='[r]os2 launch|[u]gv_bringup|[u]gv_driver|[b]ase_node|[i]mu_filter_madgwick|[r]obot_state_publisher|[y]dlidar_ros2_driver_node|[r]f2o_laser_odometry_node|[a]sync_slam_toolbox_node|[s]tatic_tf_base_to_laser|[l]pms_ig2_node|[q]uat_to_euler_node|[i]mudata_rad_to_deg_node'

if docker exec "$CONTAINER" pgrep -af "$PATTERN"; then
    echo "检测到机器人相关进程正在运行"
    echo "请先停止原有程序，避免重复启动"
    exit 1
fi

# 配置RViz图形界面
if [[ "$RVIZ" == "true" ]]; then
    if [[ -z "$DISPLAY" || ! -f "$HOME/.Xauthority" ]]; then
        echo "当前终端未配置 X11 转发"
        exit 1
    fi

    docker cp ~/.Xauthority "$CONTAINER":/root/.Xauthority
    docker exec "$CONTAINER" chown root:root /root/.Xauthority
fi

echo "正在启动机器人系统..."
echo "运行模式: $MODE"
echo "RViz: $RVIZ"

docker exec -it \
    -e DISPLAY="$DISPLAY" \
    -e ROBOT_OVERLAY="${ROBOT_OVERLAY:-1}" \
    -e RVIZ="$RVIZ" \
    "$CONTAINER" bash -c '
        export XAUTHORITY=/root/.Xauthority
        export QT_X11_NO_MITSHM=1
        export LIBGL_ALWAYS_SOFTWARE=1
        export ROS_DOMAIN_ID=20

        if [[ "$ROBOT_OVERLAY" == 1 ]]; then
            source /home/ws/scripts/overlay.bash || exit 1
            exec ros2 launch robot_bringup robot_bringup.launch.py rviz:="$RVIZ"
        fi

        source /opt/ros/humble/setup.bash
        source /home/ws/third_party/waveshare/ugv/install/setup.bash
        source /home/ws/third_party/lidar/install/setup.bash
        source /home/ws/third_party/imu/install/setup.bash

        exec ros2 launch \
            /home/ws/robot_ws/robot_bringup.launch.py \
            rviz:=$RVIZ
    '
