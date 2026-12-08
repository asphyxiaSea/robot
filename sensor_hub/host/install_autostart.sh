#!/bin/bash
# 宿主机一次性安装（由 _deploy_sensor_hub.py 上传后 sudo 执行）
set -euo pipefail
HUB_DIR="${1:-/home/jetson/robot/sensor_hub}"
cp /tmp/xdzs-sensor-hub-run.sh /usr/local/bin/xdzs-sensor-hub-run.sh
chmod 755 /usr/local/bin/xdzs-sensor-hub-run.sh
# 替换工作目录
sed -e "s|/home/jetson/robot/sensor_hub|${HUB_DIR}|g" \
  /tmp/xdzs-sensor-hub.service \
  > /etc/systemd/system/xdzs-sensor-hub.service
systemctl daemon-reload
systemctl enable xdzs-sensor-hub.service
systemctl restart xdzs-sensor-hub.service
sleep 2
systemctl is-active xdzs-sensor-hub.service
systemctl status xdzs-sensor-hub.service --no-pager -l | head -25
# 冒烟
curl -sS "http://127.0.0.1:18765/health" || true
echo
