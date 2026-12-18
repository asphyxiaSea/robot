#!/bin/bash
# 宿主机：以前台 docker exec 跑容器内调试台，供 systemd Restart=always。
# 与 xdzs-mqtt-agent-run.sh 同模式：栈命令/pgrep/rosbridge 需容器命名空间。
# 注意：容器为 bridge 网络时 exec 绑定的 :8088 不会自动发布到宿主机，
#       需宿主机转发（见 debug_console/README「部署」）：
#       socat TCP-LISTEN:8088,fork TCP:<container_ip>:8088
set -euo pipefail
CONTAINER="${CONTAINER:-ugv_jetson_ros_humble}"
SN="${ROBOT_SN:-1}"

exec docker exec -i \
  -e "ROBOT_SN=${SN}" \
  -e "ROBOT_HW_PROFILE=${ROBOT_HW_PROFILE:-}" \
  -e "DEBUG_CONSOLE_PORT=${DEBUG_CONSOLE_PORT:-8088}" \
  -e "DEBUG_CONSOLE_HOST=${DEBUG_CONSOLE_HOST:-0.0.0.0}" \
  -e "DEBUG_CONSOLE_TOKEN=${DEBUG_CONSOLE_TOKEN:-}" \
  -e "MQTT_AGENT_DIR=/home/ws/services/mqtt_agent" \
  "$CONTAINER" python3 -u /home/ws/services/debug_console/server.py
