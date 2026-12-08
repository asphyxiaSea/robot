#!/bin/bash
# 宿主机前台跑 sensor_hub（由 systemd 拉起）
set -euo pipefail
DIR="${SENSOR_HUB_DIR:-/home/jetson/robot/sensor_hub}"
export SENSOR_HUB_BIND="${SENSOR_HUB_BIND:-0.0.0.0}"
export SENSOR_HUB_PORT="${SENSOR_HUB_PORT:-18765}"
export E09_PORT="${E09_PORT:-/dev/ttyACM0}"
export E09_BAUD="${E09_BAUD:-9600}"
# jetson 可能不在 dialout：尽量 chmod（无 sudo 权限则忽略）
chmod 666 "$E09_PORT" 2>/dev/null || true
cd "$DIR"
exec /usr/bin/python3 "$DIR/server.py"
