#!/bin/bash
# 宿主机一次性安装脚本（由 _deploy_mqtt_agent.py 上传后 sudo 执行）
set -euo pipefail
CONTAINER="${1:-ugv_jetson_ros_humble}"
SN="${2:-1}"
cp /tmp/xdzs-mqtt-agent-run.sh /usr/local/bin/xdzs-mqtt-agent-run.sh
chmod 755 /usr/local/bin/xdzs-mqtt-agent-run.sh
# 替换容器名与 ROBOT_SN（unit 模板默认 ugv_jetson_ros_humble / SN=1）
sed -e "s/ugv_jetson_ros_humble/${CONTAINER}/g" \
    -e "s/^Environment=ROBOT_SN=.*/Environment=ROBOT_SN=${SN}/" \
    /tmp/xdzs-mqtt-agent.service \
  > /etc/systemd/system/xdzs-mqtt-agent.service
systemctl daemon-reload
systemctl enable xdzs-mqtt-agent.service
systemctl restart xdzs-mqtt-agent.service
sleep 4
systemctl is-active xdzs-mqtt-agent.service
systemctl status xdzs-mqtt-agent.service --no-pager -l | head -30
