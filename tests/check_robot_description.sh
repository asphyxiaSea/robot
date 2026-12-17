#!/bin/bash
# Run inside robot_ros_humble. Only launch the hardware-free description.
set -e
source /home/ws/scripts/overlay.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/robot-description-test
python3 - <<'PY'
import subprocess as sp
import signal
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from xml.etree import ElementTree

rclpy.init()
node = rclpy.create_node("verify_robot_description")
received = []
sub = node.create_subscription(String, "/robot_description", received.append,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
proc = sp.Popen(["ros2", "launch", "robot_bringup", "robot_description.launch.py"],
                start_new_session=True)
try:
    limit = time.monotonic() + 12
    while not received and proc.poll() is None and time.monotonic() < limit:
        rclpy.spin_once(node, timeout_sec=0.2)
    assert received, "No robot description"
    robot = ElementTree.fromstring(received[0].data)
    assert robot.tag == "robot" and robot.findall("link")
    print("URDF links:", len(robot.findall("link")))
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
    proc.wait(timeout=15)
    node.destroy_node()
    rclpy.shutdown()
PY
