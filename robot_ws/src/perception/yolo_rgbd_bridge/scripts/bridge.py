#!/usr/bin/env python3
"""Send synchronized frames without blocking ROS callbacks or queueing stale images."""
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import math
import time
from urllib.request import Request, urlopen

import cv2
import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def encode(ext, pixels, options):
    ok, buf = cv2.imencode(ext, pixels, options)
    if not ok:
        raise ValueError("Encoding failed: " + ext)
    return base64.b64encode(buf).decode("ascii")


def add_distances(result):
    for detection in result["detections"]:
        xyz = detection.get("xyz_m")
        detection["distance_m"] = (math.hypot(*xyz) if isinstance(xyz, list)
                                   and len(xyz) == 3 and all(map(math.isfinite, xyz)) else None)


def make_frame(rgb, depth, info, seq):
    if not (rgb.width == depth.width == info.width and rgb.height == depth.height == info.height
            and rgb.header.frame_id == depth.header.frame_id == info.header.frame_id
            and rgb.header.frame_id and info.p[0] > 0 and info.p[5] > 0):
        raise ValueError("Expected registered RGB, depth and intrinsics in one optical frame")
    if rgb.encoding not in ("rgb8", "bgr8") or depth.encoding not in ("16UC1", "mono16"):
        raise ValueError(f"Unexpected formats: {rgb.encoding}, {depth.encoding}")
    h, w = rgb.height, rgb.width
    if not h or not w or rgb.step < 3*w or depth.step < 2*w:
        raise ValueError("Invalid dimensions or row stride")
    color = np.ndarray((h, w, 3), np.uint8, rgb.data, strides=(rgb.step, 3, 1))
    if rgb.encoding == "rgb8":
        color = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    mm = np.ndarray((h, w), ">u2" if depth.is_bigendian else "<u2",
                    depth.data, strides=(depth.step, 2)).astype(np.uint16, copy=False)
    return dict(rgb_jpeg=encode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 88]),
                depth_png=encode(".png", mm, [cv2.IMWRITE_PNG_COMPRESSION, 1]),
                projection=list(info.p), frame_id=seq, timestamp_ns=stamp_ns(rgb),
                depth_timestamp_ns=stamp_ns(depth), optical_frame=info.header.frame_id)


class Bridge(Node):
    def __init__(self):
        super().__init__("yolo_rgbd_bridge")
        self.endpoint = self.declare_parameter("endpoint", "http://127.0.0.1:19467/rgbd").value
        fps = self.declare_parameter("max_fps", 5.0).value
        if not math.isfinite(fps) or fps <= 0:
            raise ValueError("max_fps must be positive")
        self.period = 1 / fps
        self.publisher = None
        if self.declare_parameter("publish_results", True).value:
            self.publisher = self.create_publisher(String, "/perception/oak/detections", 5)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.seq = 0
        self.next_send = 0
        self.last_sync = time.monotonic()
        self.sent = 0
        self.subs = [message_filters.Subscriber(self, kind, topic, qos_profile=qos_profile_sensor_data)
                     for kind, topic in ((Image, "/oak/rgb/image_rect"),
                                         (Image, "/oak/stereo/image_raw"),
                                         (CameraInfo, "/oak/rgb/camera_info"))]
        self.sync = message_filters.ApproximateTimeSynchronizer(self.subs, 8, 0.020)
        self.sync.registerCallback(self.receive)
        self.create_timer(10.0, self.status)
        self.get_logger().info(f"Waiting for aligned RGB-D; {self.endpoint}, up to {fps} fps")

    def receive(self, rgb, depth, info):
        now = self.last_sync = time.monotonic()
        if now < self.next_send or (self.job and not self.job.done()):
            return
        self.seq += 1
        self.next_send = now + self.period
        self.job = self.pool.submit(self.send, rgb, depth, info, self.seq)

    def send(self, rgb, depth, info, seq):
        try:
            frame = make_frame(rgb, depth, info, seq)
            req = Request(self.endpoint, json.dumps(frame, allow_nan=False).encode(),
                          {"Content-Type": "application/json"})
            with urlopen(req, timeout=6) as response:
                result = json.load(response)
            if (result["frame_id"] != seq or result["timestamp_ns"] != frame["timestamp_ns"]
                    or result["camera_id"] != "oak" or not isinstance(result["detections"], list)):
                raise ValueError("Unexpected response metadata")
            if self.publisher and rclpy.ok():
                add_distances(result)
                self.publisher.publish(String(data=json.dumps(result, ensure_ascii=False)))
            self.sent += 1
            if self.sent == 1:
                self.get_logger().info(f"First result: frame {seq}, {len(result['detections'])} detections")
        except Exception as exc:
            if rclpy.ok():
                self.get_logger().warning(f"Frame rejected: {exc}", throttle_duration_sec=5.0)

    def status(self):
        if time.monotonic() - self.last_sync > 8:
            self.get_logger().warning("No synchronized frames; check OAK topics and timestamps")


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown(wait=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
