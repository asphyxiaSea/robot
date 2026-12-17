#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ws/third_party/imu/install/setup.bash
export ROS_DOMAIN_ID=20
chmod 666 /dev/ttyUSB0 2>/dev/null || true
# 真进程：可执行文件名，不含本脚本路径里的字面量干扰时用 pidof / 精确路径
BIN=$(ros2 pkg prefix lpms_ig1)/lib/lpms_ig1/lpms_ig2_node
echo BIN=$BIN
if pgrep -x lpms_ig2_node >/dev/null 2>&1; then
  echo already
  pgrep -ax lpms_ig2_node
  exit 0
fi
# 清残留 launch
pkill -x lpms_ig2_node 2>/dev/null || true
pkill -f 'ros2 launch /home/ws/third_party/imu/ig2.launch.py' 2>/dev/null || true
sleep 1
setsid ros2 launch /home/ws/third_party/imu/ig2.launch.py </dev/null >/tmp/imu_ig2.log 2>&1 &
for i in 1 2 3 4 5 6 7 8; do
  sleep 1
  if pgrep -x lpms_ig2_node >/dev/null 2>&1; then
    echo started_ok
    pgrep -ax lpms_ig2_node
    tail -25 /tmp/imu_ig2.log
    exit 0
  fi
done
echo start_fail
tail -50 /tmp/imu_ig2.log
exit 1
