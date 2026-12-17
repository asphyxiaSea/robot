#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/ws/third_party/imu/install/setup.bash
export ROS_DOMAIN_ID=20
echo ===pgrep===
pgrep -ax lpms_ig2_node || echo none
echo ===nodes===
ros2 node list 2>/dev/null || true
echo ===topics===
ros2 topic list 2>/dev/null | grep -i imu || echo NONE
for t in $(ros2 topic list 2>/dev/null | grep -i imu); do
  echo ==== "$t"
  ros2 topic info "$t" 2>&1 | head -12
  timeout 2 ros2 topic hz "$t" 2>&1 | head -6
  timeout 3 ros2 topic echo "$t" --once 2>&1 | head -70
done
