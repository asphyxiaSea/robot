import base64
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np
from sensor_msgs.msg import Image, CameraInfo

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from bridge import add_distances, make_frame


class FrameTest(unittest.TestCase):
    def setUp(self):
        self.rgb = Image(width=2, height=2, encoding="rgb8", step=8,
                         data=bytes([255, 0, 0] * 2 + [0, 0]) * 2)
        self.depth = Image(width=2, height=2, encoding="16UC1", step=6,
                           is_bigendian=1, data=bytes([7, 208, 0, 0, 0, 1]) * 2)
        self.info = CameraInfo(width=2, height=2)
        self.info.p[0] = self.info.p[5] = 500.
        for msg in (self.rgb, self.depth, self.info):
            msg.header.frame_id = "oak"
            msg.header.stamp.sec = 11

    def test_stride_rgb_and_big_endian_depth(self):
        frame = make_frame(self.rgb, self.depth, self.info, 8)
        def decode(key):
            return cv2.imdecode(np.frombuffer(base64.b64decode(frame[key]), np.uint8), -1)
        self.assertEqual(frame["timestamp_ns"], 11000000000)
        self.assertEqual(decode("depth_png").tolist(), [[2000, 0], [2000, 0]])
        self.assertGreater(decode("rgb_jpeg")[0, 0, 2], 245)

    def test_misaligned(self):
        self.depth.header.frame_id = "left"
        with self.assertRaises(ValueError):
            make_frame(self.rgb, self.depth, self.info, 1)

    def test_unsupported_depth(self):
        self.depth.encoding = "32FC1"
        with self.assertRaises(ValueError):
            make_frame(self.rgb, self.depth, self.info, 1)

    def test_distance(self):
        result = {"detections": [{"xyz_m": [3., 0., 4.]}, {"xyz_m": None}]}
        add_distances(result)
        self.assertEqual([d["distance_m"] for d in result["detections"]], [5., None])


if __name__ == "__main__":
    unittest.main()
