#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LD06 自碰箱 + 近距散斑滤波：/scan → /scan_obs（costmap 用）。

用途：对齐普维「定位用原扫、避障用滤后扫」；去掉车身自碰点与近距毛刺。
前置：机载有 rclpy + sensor_msgs；与 Nav2 同域。
禁止：不改写 /scan（AMCL 仍订原扫）；不做重型激光滤波包依赖。
"""
from __future__ import print_function

import math
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def _env_f(name, default):
    try:
        return float(os.environ.get(name, default))
    except Exception:
        return float(default)


class ScanBoxFilter(Node):
    def __init__(self):
        super().__init__("scan_box_filter")
        # 半边约 0.18m（小车 footprint≈0.16 + 余量）；近距散斑门限
        self.box_xy = _env_f("XDZS_SCAN_BOX_XY", 0.18)
        self.speckle_max = _env_f("XDZS_SCAN_SPECKLE_MAX", 0.35)
        self.speckle_win = int(_env_f("XDZS_SCAN_SPECKLE_WIN", 2))
        self.pub = self.create_publisher(LaserScan, "/scan_obs", 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.get_logger().info(
            "scan_box_filter /scan -> /scan_obs box=%.2f speck<=%.2f"
            % (self.box_xy, self.speckle_max)
        )

    def _on_scan(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        ranges = list(msg.ranges)
        n = len(ranges)
        for i, r in enumerate(ranges):
            if r is None or math.isnan(r) or math.isinf(r):
                continue
            if r < out.range_min or r > out.range_max:
                continue
            ang = out.angle_min + i * out.angle_increment
            x = r * math.cos(ang)
            y = r * math.sin(ang)
            # 车身正下方/四周自碰：置 inf（costmap inf_is_valid 时不标障）
            if abs(x) <= self.box_xy and abs(y) <= self.box_xy:
                ranges[i] = float("inf")
                continue
            # 近距孤立点（散斑）：邻域无相近点则丢弃
            if r <= self.speckle_max and self.speckle_win > 0:
                ok = False
                for j in range(max(0, i - self.speckle_win), min(n, i + self.speckle_win + 1)):
                    if j == i:
                        continue
                    rj = ranges[j]
                    if rj is None or math.isnan(rj) or math.isinf(rj):
                        continue
                    if abs(rj - r) <= 0.08:
                        ok = True
                        break
                if not ok:
                    ranges[i] = float("inf")
        out.ranges = ranges
        if msg.intensities:
            out.intensities = list(msg.intensities)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanBoxFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
