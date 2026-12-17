#!/usr/bin/env python3
"""Publish the latest JPEG from the existing Hikrobot capture process."""

from os import fstat
from pathlib import Path
from time import time_ns

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class HikCamera(Node):
    def __init__(self):
        super().__init__("hik_camera")
        self.declare_parameter("preview_path", "/tmp/xdzs_hik_stream/hik_front.preview.jpg")
        self.preview = Path(self.get_parameter("preview_path").value)
        self.publisher = self.create_publisher(
            CompressedImage, "/camera/hik_front/image_raw/compressed", qos_profile_sensor_data
        )
        self.last_frame = None
        self.create_timer(0.1, self.publish_frame)

    def publish_frame(self):
        try:
            with self.preview.open("rb") as stream:
                stat = fstat(stream.fileno())
                identity = (stat.st_ino, stat.st_mtime_ns)
                if identity == self.last_frame or time_ns() - stat.st_mtime_ns > 2_000_000_000:
                    return
                jpeg = stream.read()
        except FileNotFoundError:
            return
        except OSError as exc:
            self.get_logger().warning(f"Could not read camera preview: {exc}", throttle_duration_sec=5.0)
            return

        if not (jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9")):
            return
        message = CompressedImage()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "hik_front_optical_frame"
        message.format = "jpeg"
        message.data = jpeg
        self.publisher.publish(message)
        self.last_frame = identity


def main():
    rclpy.init()
    node = HikCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
