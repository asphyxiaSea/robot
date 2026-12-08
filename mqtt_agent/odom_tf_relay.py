#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 /odom 转成 TF odom→base_footprint。

现场曾见 base_node pub_odom_tf:=true 仍不发 TF，导致 gmapping MessageFilter
丢光扫、建图页「等待地图数据」。本中继作兜底，与 base_node 同发时内容一致可接受。
"""
from __future__ import print_function

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfRelay(Node):
    """订阅 /odom，广播同内容 TF。"""

    def __init__(self):
        super(OdomTfRelay, self).__init__("odom_tf_relay")
        self._br = TransformBroadcaster(self)
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.get_logger().info("odom_tf_relay: /odom -> TF odom/base_footprint")

    def _on_odom(self, msg):
        t = TransformStamped()
        t.header = msg.header
        if not t.header.frame_id:
            t.header.frame_id = "odom"
        t.child_frame_id = msg.child_frame_id or "base_footprint"
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._br.sendTransform(t)


def main():
    rclpy.init()
    node = OdomTfRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
