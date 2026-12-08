#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""xdzs_ugv：把真 IMU `/imu/ig2/data` 桥到 `base_node` 订阅的 `/imu/data`。

用途：替代 rf2o 假航向；保持微雪 base_node 订 `/imu/data` 不变。
禁止：不发 TF；不写 /odom。
"""
from __future__ import print_function

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class Ig2ToImuData(Node):
    """订阅 IG2，原样转发到 /imu/data（仅改话题名，保留姿态四元数）。"""

    def __init__(self):
        super().__init__("imu_ig2_to_imu_data")
        self._pub = self.create_publisher(Imu, "/imu/data", 10)
        self.create_subscription(Imu, "/imu/ig2/data", self._on_imu, 10)
        self.get_logger().info("bridge /imu/ig2/data → /imu/data")

    def _on_imu(self, msg):
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = Ig2ToImuData()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
