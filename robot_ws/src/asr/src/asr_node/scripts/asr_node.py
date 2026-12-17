#!/usr/bin/env python3
"""Transcribe complete WAV messages with a local SenseVoice model."""

from io import BytesIO
from pathlib import Path

import rclpy
import sherpa_onnx
import soundfile
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String, UInt8MultiArray


class AsrNode(Node):
    MAX_WAV_BYTES = 4 * 1024 * 1024
    MAX_AUDIO_SECONDS = 30

    def __init__(self):
        super().__init__("asr_node")
        self.declare_parameter("model_dir", "/home/ws/data/models/asr/sensevoice")
        self.declare_parameter("language", "zh")
        self.declare_parameter("num_threads", 2)

    def start(self):
        model_dir = Path(self.get_parameter("model_dir").value).expanduser()
        model = model_dir / "model.int8.onnx"
        tokens = model_dir / "tokens.txt"
        for path in (model, tokens):
            if not path.is_file():
                raise FileNotFoundError(f"Missing SenseVoice file: {path}")

        num_threads = self.get_parameter("num_threads").value
        if num_threads < 1:
            raise ValueError("num_threads must be at least 1")

        self.recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
            model=str(model),
            tokens=str(tokens),
            num_threads=num_threads,
            provider="cpu",
            language=self.get_parameter("language").value,
            use_itn=True,
            debug=False,
        )
        self.text_publisher = self.create_publisher(String, "asr/text", 10)
        self.create_subscription(UInt8MultiArray, "asr/audio", self.on_audio, 1)
        self.get_logger().info(f"SenseVoice ready. Model directory: {model_dir}")

    def on_audio(self, message):
        if not 0 < len(message.data) <= self.MAX_WAV_BYTES:
            self.get_logger().warning("Expected WAV data of at most 4 MiB")
            return

        try:
            with soundfile.SoundFile(BytesIO(bytes(message.data))) as audio:
                if audio.format not in ("WAV", "WAVEX"):
                    raise ValueError("Expected a WAV file")
                if not 0 < len(audio) <= self.MAX_AUDIO_SECONDS * audio.samplerate:
                    raise ValueError("Expected audio of at most 30 seconds")
                sample_rate = audio.samplerate
                samples = audio.read(dtype="float32", always_2d=True)[:, 0]

            stream = self.recognizer.create_stream()
            stream.accept_waveform(sample_rate, samples)
            self.recognizer.decode_stream(stream)
            text = stream.result.text.strip()
        except (ValueError, RuntimeError) as exc:
            self.get_logger().warning(f"Could not transcribe audio: {exc}")
            return

        if text:
            self.text_publisher.publish(String(data=text))


def main():
    rclpy.init()
    node = AsrNode()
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
