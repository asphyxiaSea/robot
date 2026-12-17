#!/usr/bin/env python3
"""Publish complete WAV messages from Chinese text."""

from array import array
from io import BytesIO

import rclpy
import soundfile
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String, UInt8MultiArray

from aishell3 import Aishell3, MODEL_NAME


class TtsNode(Node):
    MAX_TEXT_LENGTH = 300

    def __init__(self):
        super().__init__("tts_node")
        self.declare_parameter("model_dir", f"/home/ws/data/models/tts/{MODEL_NAME}")
        self.declare_parameter("speaker", 10)
        self.declare_parameter("num_threads", 2)

    def start(self):
        model_dir = self.get_parameter("model_dir").value
        self.synthesizer = Aishell3(
            model_dir,
            speaker=self.get_parameter("speaker").value,
            num_threads=self.get_parameter("num_threads").value,
        )
        self.audio_publisher = self.create_publisher(UInt8MultiArray, "tts/audio", 5)
        self.create_subscription(String, "tts/text", self.on_text, 5)
        self.get_logger().info(f"AISHELL3 ready. Model directory: {model_dir}")

    def on_text(self, message):
        text = message.data.strip()
        if not 0 < len(text) <= self.MAX_TEXT_LENGTH:
            self.get_logger().warning("Expected between 1 and 300 text characters")
            return

        try:
            audio = self.synthesizer.generate(text)
            with BytesIO() as wav:
                soundfile.write(wav, audio.samples, audio.sample_rate, format="WAV", subtype="PCM_16")
                data = array("B", wav.getvalue())
            self.audio_publisher.publish(UInt8MultiArray(data=data))
        except (ValueError, RuntimeError) as exc:
            self.get_logger().warning(f"Could not synthesize text: {exc}")


def main():
    rclpy.init()
    node = TtsNode()
    try:
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError, RuntimeError) as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1) from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
