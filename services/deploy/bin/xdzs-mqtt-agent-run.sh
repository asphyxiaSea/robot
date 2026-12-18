#!/bin/bash
# 宿主机：以前台 docker exec 跑容器内 Agent，供 systemd Restart=always。
set -euo pipefail
CONTAINER="${CONTAINER:-ugv_jetson_ros_humble}"
SN="${ROBOT_SN:-1}"
ROSBRIDGE="${ROSBRIDGE_URL:-ws://127.0.0.1:9090}"
# 机载 TTS（robot_platform :8020）；host 网络下用本机，避免先打不通的 172.17 空等
TTS_HOST="${XDZS_TTS_HOST:-127.0.0.1}"

# 清掉容器内残留实例/锁，避免 flock 挡二次拉起
docker exec "$CONTAINER" bash -c '
  pids=$(pgrep -f "[a]gent.py --sn" || true)
  if [ -n "$pids" ]; then kill -9 $pids || true; fi
  rm -f /tmp/mqtt_agent_instance.lock
' >/dev/null 2>&1 || true

exec docker exec -i \
  -e "XDZS_TTS_HOST=${TTS_HOST}" \
  "$CONTAINER" python3 -u /home/ws/services/mqtt_agent/agent.py \
  --sn "$SN" \
  --rosbridge "$ROSBRIDGE" \
  --pose-hz 2
