#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""宿主机 OAK 高清静帧（M1）：与 oak_stream_local 互斥，仍摄前须停直播。"""
from __future__ import print_function

import argparse
import os
import sys
import time

OUT_DEFAULT = "/tmp/oak_still/oak_hd.jpg"


def capture_depth(out_path, ae_sec=1.5):
    """立体视差伪彩静帧（调试预览用，非测距产品输出）。"""
    import depthai as dai
    import cv2
    import numpy as np

    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    pipeline = dai.Pipeline()
    mono_l = pipeline.create(dai.node.MonoCamera)
    mono_r = pipeline.create(dai.node.MonoCamera)
    mono_l.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
    mono_r.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
    # depthai 2.28+：LEFT/RIGHT 已弃用，优先 CAM_B/CAM_C
    try:
        mono_l.setBoardSocket(dai.CameraBoardSocket.CAM_B)
        mono_r.setBoardSocket(dai.CameraBoardSocket.CAM_C)
    except Exception:
        mono_l.setBoardSocket(dai.CameraBoardSocket.LEFT)
        mono_r.setBoardSocket(dai.CameraBoardSocket.RIGHT)
    stereo = pipeline.create(dai.node.StereoDepth)
    try:
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
    except Exception:
        pass
    try:
        stereo.setLeftRightCheck(True)
    except Exception:
        pass
    mono_l.out.link(stereo.left)
    mono_r.out.link(stereo.right)
    xout = pipeline.create(dai.node.XLinkOut)
    xout.setStreamName("disp")
    stereo.disparity.link(xout.input)
    max_disp = 95.0
    try:
        max_disp = float(stereo.initialConfig.getMaxDisparity()) or 95.0
    except Exception:
        pass
    with dai.Device(pipeline) as device:
        q = device.getOutputQueue("disp", maxSize=4, blocking=False)
        t0 = time.time()
        frame = None
        while time.time() - t0 < max(0.6, float(ae_sec or 1.5)):
            pkt = q.tryGet()
            if pkt is not None:
                frame = pkt
            time.sleep(0.03)
        if frame is None:
            frame = q.get()
        disp = frame.getFrame().astype(np.float32)
        norm = np.clip(disp * (255.0 / max(1.0, max_disp)), 0, 255).astype(np.uint8)
        color = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
        ok = cv2.imwrite(out_path, color, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        h, w = color.shape[:2]
        return ok, "depth %sx%s maxDisp=%.0f bytes=%s" % (
            w, h, max_disp, os.path.getsize(out_path) if ok else 0
        )


def capture_still(out_path, mono=False, ae_sec=2.5, depth=False):
    import depthai as dai
    import cv2

    if depth:
        return capture_depth(out_path, ae_sec=ae_sec)

    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    pipeline = dai.Pipeline()
    if mono:
        cam = pipeline.create(dai.node.MonoCamera)
        cam.setBoardSocket(dai.CameraBoardSocket.LEFT)
        cam.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
        xout = pipeline.create(dai.node.XLinkOut)
        xout.setStreamName("still")
        cam.out.link(xout.input)
        with dai.Device(pipeline) as device:
            q = device.getOutputQueue("still", maxSize=2, blocking=True)
            t0 = time.time()
            while time.time() - t0 < max(0.5, ae_sec):
                q.tryGet()
                time.sleep(0.05)
            frame = q.get()
            img = frame.getCvFrame()
            ok = cv2.imwrite(out_path, img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
            h, w = img.shape[:2]
            return ok, "%sx%s bytes=%s" % (w, h, os.path.getsize(out_path) if ok else 0)

    cam = pipeline.createColorCamera()
    cam.setBoardSocket(dai.CameraBoardSocket.RGB)
    cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_4_K)
    cam.setStillSize(3840, 2160)
    cam.setInterleaved(False)
    cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
    xout = pipeline.createXLinkOut()
    xout.setStreamName("still")
    cam.still.link(xout.input)
    xin = pipeline.createXLinkIn()
    xin.setStreamName("control")
    xin.out.link(cam.inputControl)
    xprev = pipeline.createXLinkOut()
    xprev.setStreamName("preview")
    cam.setPreviewSize(640, 360)
    cam.preview.link(xprev.input)
    with dai.Device(pipeline) as device:
        q_still = device.getOutputQueue("still", maxSize=2, blocking=True)
        q_prev = device.getOutputQueue("preview", maxSize=4, blocking=False)
        q_ctrl = device.getInputQueue("control")
        t0 = time.time()
        while time.time() - t0 < max(0.5, ae_sec):
            q_prev.tryGet()
            time.sleep(0.05)
        ctrl = dai.CameraControl()
        ctrl.setCaptureStill(True)
        q_ctrl.send(ctrl)
        frame = q_still.get()
        img = frame.getCvFrame()
        h, w = img.shape[:2]
        ok = cv2.imwrite(out_path, img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        return ok, "%sx%s bytes=%s" % (w, h, os.path.getsize(out_path) if ok else 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=OUT_DEFAULT)
    ap.add_argument("--mono", action="store_true")
    ap.add_argument("--depth", action="store_true", help="立体视差伪彩预览")
    ap.add_argument("--ae-sec", type=float, default=2.5)
    args = ap.parse_args()
    try:
        import base64
        import json

        ok, msg = capture_still(
            args.out, mono=args.mono, ae_sec=args.ae_sec, depth=bool(args.depth)
        )
        # 对齐海康 ctl：容器内 Agent/调试台看不到宿主机路径，须带回 jpegBase64
        out_obj = {
            "ok": bool(ok),
            "message": msg,
            "path": args.out,
        }
        if ok and os.path.isfile(args.out):
            try:
                with open(args.out, "rb") as f:
                    raw = f.read()
                out_obj["jpegBytes"] = len(raw)
                # 与 hik grab 同阈值：过大则只回 path，由调试台另拉
                if 0 < len(raw) <= 450 * 1024:
                    out_obj["jpegBase64"] = base64.b64encode(raw).decode("ascii")
                else:
                    out_obj["jpegSkip"] = "too_large:%d" % len(raw)
            except Exception as e:
                out_obj["jpegSkip"] = "read_fail:%s" % e
        print(json.dumps(out_obj, ensure_ascii=False))
        return 0 if ok else 1
    except Exception as e:
        print('{"ok":false,"message":"%s"}' % str(e).replace('"', "'"))
        return 1


if __name__ == "__main__":
    sys.exit(main())
