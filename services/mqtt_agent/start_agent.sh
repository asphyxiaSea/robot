#!/bin/bash
# 容器内拉起 MQTT Agent（手动 / 调试用；正式自启见宿主机 systemd）。
# 前置：rosbridge :9090 已监听；依赖 /home/ws/services/mqtt_agent。
set -e
cd "$(dirname "$0")"
SN="${ROBOT_SN:-1}"
ROSBRIDGE="${ROSBRIDGE_URL:-ws://127.0.0.1:9090}"
LOG="${MQTT_AGENT_LOG:-/tmp/mqtt_agent.log}"

echo "[start_agent] wait rosbridge :9090 ..."
ok=0
for i in $(seq 1 60); do
  if (echo >/dev/tcp/127.0.0.1/9090) >/dev/null 2>&1; then
    ok=1
    break
  fi
  sleep 2
done
if [ "$ok" -ne 1 ]; then
  echo "[start_agent] rosbridge not ready" >&2
  exit 1
fi

pids=$(pgrep -f '[a]gent.py --sn' || true)
if [ -n "$pids" ]; then
  echo "[start_agent] kill old: $pids"
  kill -9 $pids || true
  sleep 1
fi
rm -f /tmp/mqtt_agent_instance.lock

export XDZS_TTS_HOST="${XDZS_TTS_HOST:-127.0.0.1}"

setsid nohup python3 -u agent.py --sn "$SN" --rosbridge "$ROSBRIDGE" --pose-hz 2 \
  >"$LOG" 2>&1 < /dev/null &
echo "[start_agent] started pid=$! log=$LOG XDZS_TTS_HOST=$XDZS_TTS_HOST"
sleep 2
pgrep -af '[a]gent.py --sn' || { echo "[start_agent] FAIL not running"; exit 1; }
