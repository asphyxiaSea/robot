#!/usr/bin/env python3
"""Publish metric depth estimates from a compressed color image."""

from array import array
from math import isfinite
from pathlib import Path
import sys
from time import monotonic

import cv2
import numpy as np
import rclpy
import torch
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


DEFAULT_MODEL_ROOT = Path("/home/jetson/robot/third_party/depth_anything/metric_depth")
DEFAULT_CHECKPOINT = "depth_anything_v2_metric_hypersim_vits.pth"


class DepthNode(Node):
    def __init__(self):
        super().__init__("depth_estimation")
        self.declare_parameter("input_topic", "/camera/hik_front/image_raw/compressed")
        self.declare_parameter("output_topic", "/camera/hik_front/depth/image_raw")
        self.declare_parameter("model_root", str(DEFAULT_MODEL_ROOT))
        self.declare_parameter("checkpoint", "")
        self.declare_parameter("input_size", 392)
        self.declare_parameter("max_rate_hz", 5.0)

    def start(self):
        root = Path(self.get_parameter("model_root").value).expanduser().resolve()
        checkpoint = self.get_parameter("checkpoint").value
        weights = Path(checkpoint).expanduser() if checkpoint else (Path("/home/jetson/robot/data/models/depth") if root == DEFAULT_MODEL_ROOT else root / "checkpoints") / DEFAULT_CHECKPOINT
        self.input_size = self.get_parameter("input_size").value
        max_rate = self.get_parameter("max_rate_hz").value
        if self.input_size < 14 or self.input_size % 14:
            raise ValueError("input_size must be a positive multiple of 14")
        if not isfinite(max_rate) or max_rate <= 0:
            raise ValueError("max_rate_hz must be a finite positive number")
        if not (root / "depth_anything_v2" / "dpt.py").is_file():
            raise FileNotFoundError(f"Metric model source is missing from {root}")
        if not weights.is_file():
            raise FileNotFoundError(f"Model checkpoint is missing: {weights}")

        sys.path.insert(0, str(root))
        from depth_anything_v2.dpt import DepthAnythingV2

        device = "cuda" if torch.cuda.is_available() else "cpu"
        self.model = DepthAnythingV2(
            encoder="vits", features=64, out_channels=[48, 96, 192, 384], max_depth=20,
        )
        self.model.load_state_dict(torch.load(weights, map_location="cpu", weights_only=True))
        self.model.to(device).eval()

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(Image, self.get_parameter("output_topic").value, qos)
        self.create_subscription(
            CompressedImage, self.get_parameter("input_topic").value, self.on_frame, qos,
        )
        self.period = 1.0 / max_rate
        self.next_frame = 0.0
        self.get_logger().info(f"Depth Anything V2 Hypersim ViT-S ready on {device}")

    def on_frame(self, message):
        now = monotonic()
        if now < self.next_frame or not message.data:
            return
        self.next_frame = now + self.period

        try:
            jpeg = np.frombuffer(message.data, dtype=np.uint8)
            frame = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("Could not decode compressed image")
            depth = self.model.infer_image(frame, self.input_size)
            depth = np.ascontiguousarray(depth, dtype=np.dtype("<f4"))
        except (ValueError, RuntimeError, cv2.error) as exc:
            self.get_logger().warning(f"Depth inference failed: {exc}", throttle_duration_sec=5.0)
            return

        output = Image()
        output.header = message.header
        output.height, output.width = depth.shape
        output.encoding = "32FC1"
        output.is_bigendian = 0
        output.step = output.width * 4
        output.data = array("B", depth.tobytes())
        if self.context.ok():
            self.publisher.publish(output)


def main():
    rclpy.init()
    node = DepthNode()
    try:
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        if node.context.ok():
            node.get_logger().error(str(exc))
            raise SystemExit(1) from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
