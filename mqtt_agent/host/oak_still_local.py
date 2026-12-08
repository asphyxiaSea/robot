#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""宿主机 OAK 高清静帧（M1）：与 oak_stream_local 互斥，仍摄前须停直播。"""
from __future__ import print_function

import argparse
import os
import sys
import time

OUT_DEFAULT = "/tmp/oak_still/oak_hd.jpg"


def capture_still(out_path, mono=False, ae_sec=2.5):
    import depthai as dai
    import cv2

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
    ap.add_argument("--ae-sec", type=float, default=2.5)
    args = ap.parse_args()
    try:
        ok, msg = capture_still(args.out, mono=args.mono, ae_sec=args.ae_sec)
        print('{"ok":%s,"message":"%s","path":"%s"}' % (
            "true" if ok else "false",
            msg.replace('"', "'"),
            args.out,
        ))
        return 0 if ok else 1
    except Exception as e:
        print('{"ok":false,"message":"%s"}' % str(e).replace('"', "'"))
        return 1


if __name__ == "__main__":
    sys.exit(main())
