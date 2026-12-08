# -*- coding: utf-8 -*-
"""OAK-D-Lite 直播推流（宿主机 depthai → ffmpeg RTMP）。

用途：Agent/容器内看不到 OAK USB，由宿主机本脚本启停推流。
前置：宿主机 python3 + depthai 2.x + ffmpeg；udev 已放行 03e7。
禁止：不替代 USB v4l2 推流；不与高清 still 抢同一 Device 时需先停推流。

用法：
  python3 oak_stream_local.py start --camera-id oak_rgb --rtmp-url rtmp://... [--width 1280] [--height 720] [--fps 15]
  python3 oak_stream_local.py stop  [--camera-id oak_rgb]
  python3 oak_stream_local.py status
"""
from __future__ import print_function

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time

_lock = threading.Lock()
# cameraId → {"proc": Popen|None, "worker": Thread|None, "startedAt": float, "stop": Event}
_sessions = {}
_log_path = "/tmp/xdzs_oak_stream.log"
_pid_dir = "/tmp/xdzs_oak_stream"


def _log(msg):
    line = "[oak_stream] %s\n" % msg
    try:
        with open(_log_path, "ab", buffering=0) as f:
            f.write(line.encode("utf-8", errors="replace"))
    except Exception:
        pass
    try:
        sys.stdout.write(line)
        sys.stdout.flush()
    except Exception:
        pass


def _ensure_pid_dir():
    try:
        os.makedirs(_pid_dir, exist_ok=True)
    except Exception:
        pass


def _pid_file(camera_id):
    _ensure_pid_dir()
    safe = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in str(camera_id))
    return os.path.join(_pid_dir, "%s.pid" % safe)


def _write_pid(camera_id, pid):
    try:
        with open(_pid_file(camera_id), "w") as f:
            f.write(str(pid))
    except Exception as e:
        _log("write pid failed: %s" % e)


def _read_pid(camera_id):
    p = _pid_file(camera_id)
    try:
        with open(p, "r") as f:
            return int((f.read() or "0").strip() or "0")
    except Exception:
        return 0


def _clear_pid(camera_id):
    try:
        os.remove(_pid_file(camera_id))
    except Exception:
        pass


def _clamp_wh_fps(width, height, fps, mono=False):
    w = int(width or (640 if mono else 1280))
    h = int(height or (480 if mono else 720))
    f = int(fps or 15)
    if w < 320:
        w = 320
    if h < 240:
        h = 240
    if mono:
        # OV7251 固定 640x480
        w, h = 640, 480
        f = max(5, min(30, f))
    else:
        # 直播默认不超过 720p，控制带宽与 Myriad 负载
        if w > 1280:
            w = 1280
        if h > 720:
            h = 720
        f = max(5, min(20, f))
    return w, h, f


def _build_ffmpeg_h264_cmd(rtmp_url):
    return [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "warning",
        "-fflags",
        "nobuffer",
        "-flags",
        "low_delay",
        "-f",
        "h264",
        "-i",
        "pipe:0",
        "-c:v",
        "copy",
        "-f",
        "flv",
        rtmp_url,
    ]


def _run_color_stream(camera_id, rtmp_url, width, height, fps, stop_evt):
    """彩色 IMX214：设备端 H264 → ffmpeg copy → RTMP。"""
    import depthai as dai

    w, h, f = _clamp_wh_fps(width, height, fps, mono=False)
    _log("color start %s %dx%d@%s -> %s" % (camera_id, w, h, f, rtmp_url))

    pipeline = dai.Pipeline()
    cam = pipeline.create(dai.node.ColorCamera)
    try:
        cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
    except Exception:
        cam.setBoardSocket(dai.CameraBoardSocket.RGB)
    # 1080P 源再缩到 videoSize，兼容多数 OAK-D-Lite
    try:
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    except Exception:
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_720_P)
    cam.setFps(f)
    cam.setInterleaved(False)
    try:
        cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
    except Exception:
        pass
    cam.setVideoSize(w, h)

    ve = pipeline.create(dai.node.VideoEncoder)
    ve.setDefaultProfilePreset(f, dai.VideoEncoderProperties.Profile.H264_MAIN)
    cam.video.link(ve.input)

    xout = pipeline.create(dai.node.XLinkOut)
    xout.setStreamName("h264")
    ve.bitstream.link(xout.input)

    ff = None
    try:
        with dai.Device(pipeline) as device:
            _log("opened mxid=%s usb=%s" % (device.getMxId(), device.getUsbSpeed()))
            with _lock:
                if camera_id in _sessions:
                    _sessions[camera_id]["ready"] = True
            q = device.getOutputQueue("h264", maxSize=8, blocking=True)
            ff = subprocess.Popen(
                _build_ffmpeg_h264_cmd(rtmp_url),
                stdin=subprocess.PIPE,
                stdout=open(_log_path, "ab", buffering=0),
                stderr=subprocess.STDOUT,
            )
            _write_pid(camera_id, ff.pid)
            while not stop_evt.is_set():
                pkt = q.tryGet()
                if pkt is None:
                    time.sleep(0.005)
                    if ff.poll() is not None:
                        _log("ffmpeg exited early code=%s" % ff.returncode)
                        break
                    continue
                data = pkt.getData()
                # getData() 常为 numpy 数组，禁止用 if not data
                if data is None:
                    continue
                try:
                    n = len(data)
                except Exception:
                    n = 0
                if n <= 0:
                    continue
                try:
                    raw = data.tobytes() if hasattr(data, "tobytes") else bytes(data)
                    ff.stdin.write(raw)
                except Exception as e:
                    _log("pipe write failed: %s" % e)
                    break
    except Exception as e:
        _log("color stream error: %s" % e)
        raise
    finally:
        if ff is not None:
            try:
                if ff.stdin:
                    ff.stdin.close()
            except Exception:
                pass
            try:
                if ff.poll() is None:
                    ff.terminate()
                    ff.wait(timeout=3)
            except Exception:
                try:
                    ff.kill()
                except Exception:
                    pass
        _clear_pid(camera_id)
        _log("color stop %s" % camera_id)


def _run_mono_stream(camera_id, rtmp_url, width, height, fps, stop_evt):
    """黑白 OV7251：Mono → MJPEG VideoEncoder → ffmpeg（转码 flv）。"""
    import depthai as dai

    w, h, f = _clamp_wh_fps(width, height, fps, mono=True)
    _log("mono start %s %dx%d@%s -> %s" % (camera_id, w, h, f, rtmp_url))

    pipeline = dai.Pipeline()
    mono = pipeline.create(dai.node.MonoCamera)
    try:
        mono.setBoardSocket(dai.CameraBoardSocket.CAM_B)
    except Exception:
        mono.setBoardSocket(dai.CameraBoardSocket.LEFT)
    mono.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
    mono.setFps(f)

    ve = pipeline.create(dai.node.VideoEncoder)
    ve.setDefaultProfilePreset(f, dai.VideoEncoderProperties.Profile.MJPEG)
    mono.out.link(ve.input)

    xout = pipeline.create(dai.node.XLinkOut)
    xout.setStreamName("mjpeg")
    ve.bitstream.link(xout.input)

    cmd = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "warning",
        "-fflags",
        "nobuffer",
        "-f",
        "mjpeg",
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-tune",
        "zerolatency",
        "-pix_fmt",
        "yuv420p",
        "-g",
        str(max(2, f * 2)),
        "-f",
        "flv",
        rtmp_url,
    ]
    ff = None
    try:
        with dai.Device(pipeline) as device:
            _log("opened mxid=%s usb=%s (mono)" % (device.getMxId(), device.getUsbSpeed()))
            with _lock:
                if camera_id in _sessions:
                    _sessions[camera_id]["ready"] = True
            q = device.getOutputQueue("mjpeg", maxSize=8, blocking=True)
            ff = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=open(_log_path, "ab", buffering=0),
                stderr=subprocess.STDOUT,
            )
            _write_pid(camera_id, ff.pid)
            while not stop_evt.is_set():
                pkt = q.tryGet()
                if pkt is None:
                    time.sleep(0.005)
                    if ff.poll() is not None:
                        break
                    continue
                data = pkt.getData()
                if data is None:
                    continue
                try:
                    n = len(data)
                except Exception:
                    n = 0
                if n <= 0:
                    continue
                try:
                    raw = data.tobytes() if hasattr(data, "tobytes") else bytes(data)
                    ff.stdin.write(raw)
                except Exception as e:
                    _log("mono pipe write failed: %s" % e)
                    break
    except Exception as e:
        _log("mono stream error: %s" % e)
        raise
    finally:
        if ff is not None:
            try:
                if ff.stdin:
                    ff.stdin.close()
            except Exception:
                pass
            try:
                if ff.poll() is None:
                    ff.terminate()
                    ff.wait(timeout=3)
            except Exception:
                try:
                    ff.kill()
                except Exception:
                    pass
        _clear_pid(camera_id)
        _log("mono stop %s" % camera_id)


def stop_push(camera_id=None):
    """停指定或全部 OAK 推流。"""
    with _lock:
        ids = [camera_id] if camera_id else list(_sessions.keys())
        if not ids:
            # 兼容：按 pid 文件杀残留
            if camera_id:
                pid = _read_pid(camera_id)
                if pid > 0:
                    try:
                        os.kill(pid, signal.SIGTERM)
                    except Exception:
                        pass
                    _clear_pid(camera_id)
            return True, "already_stopped"
        msgs = []
        for cid in ids:
            if not cid:
                continue
            sess = _sessions.pop(cid, None)
            if sess:
                evt = sess.get("stop")
                if evt is not None:
                    evt.set()
                worker = sess.get("worker")
                if worker is not None and worker.is_alive():
                    worker.join(timeout=8)
                msgs.append("%s:stopped" % cid)
            pid = _read_pid(cid)
            if pid > 0:
                try:
                    os.kill(pid, signal.SIGTERM)
                except Exception:
                    pass
                _clear_pid(cid)
        return True, ",".join(msgs) if msgs else "already_stopped"


def start_push(payload):
    """启推。payload：rtmpUrl、cameraId、width/height/fps。"""
    if not isinstance(payload, dict):
        return False, "bad_payload"
    rtmp_url = str(payload.get("rtmpUrl") or "").strip()
    camera_id = str(payload.get("cameraId") or "oak_rgb").strip() or "oak_rgb"
    if not rtmp_url.startswith("rtmp://"):
        return False, "rtmpUrl_must_be_rtmp"
    width = payload.get("width") or payload.get("imageWidth") or 1280
    height = payload.get("height") or payload.get("imageHeight") or 720
    fps = payload.get("fps") or payload.get("framerate") or 15
    mono = camera_id == "oak_mono" or str(payload.get("mono") or "").lower() in ("1", "true", "yes")

    # 彩色/黑白共用一块 OAK：启任一路前先停全部，避免 X_LINK_DEVICE_ALREADY_IN_USE
    stop_push(None)

    with _lock:
        stop_evt = threading.Event()
        target = _run_mono_stream if mono else _run_color_stream

        def _worker():
            try:
                target(camera_id, rtmp_url, width, height, fps, stop_evt)
            except Exception as e:
                _log("worker fatal: %s" % e)
            finally:
                with _lock:
                    _sessions.pop(camera_id, None)

        th = threading.Thread(target=_worker, name="oak-" + camera_id, daemon=True)
        _sessions[camera_id] = {
            "worker": th,
            "stop": stop_evt,
            "startedAt": time.time(),
            "proc": None,
            "ready": False,
        }
        th.start()

    # 等到真正打开设备，避免 ctl 过早报 ok 而前端黑屏
    deadline = time.time() + 12
    while time.time() < deadline:
        with _lock:
            sess = _sessions.get(camera_id)
            if not sess:
                return False, "oak_worker_exited_see_%s" % _log_path
            if sess.get("ready"):
                return True, "started:%s" % camera_id
            worker = sess.get("worker")
            if worker is not None and not worker.is_alive():
                _sessions.pop(camera_id, None)
                return False, "oak_worker_exited_see_%s" % _log_path
        time.sleep(0.2)
    with _lock:
        _sessions.pop(camera_id, None)
    return False, "oak_open_timeout_see_%s" % _log_path


def status():
    """进程内会话 + pid 文件（跨进程 ctl status 可见）。"""
    ids = set()
    with _lock:
        ids.update(_sessions.keys())
    _ensure_pid_dir()
    try:
        for name in os.listdir(_pid_dir):
            if not name.endswith(".pid"):
                continue
            cid = name[: -len(".pid")]
            if cid.endswith(".ctl"):
                continue
            pid = _read_pid(cid)
            if pid <= 0:
                continue
            try:
                os.kill(pid, 0)
                ids.add(cid)
            except Exception:
                _clear_pid(cid)
    except Exception:
        pass
    return {
        "activeCameraIds": sorted(ids),
        "log": _log_path,
    }


def main(argv=None):
    p = argparse.ArgumentParser(description="OAK live RTMP stream (host)")
    sub = p.add_subparsers(dest="cmd")
    sp = sub.add_parser("start")
    sp.add_argument("--camera-id", default="oak_rgb")
    sp.add_argument("--rtmp-url", required=True)
    sp.add_argument("--width", type=int, default=1280)
    sp.add_argument("--height", type=int, default=720)
    sp.add_argument("--fps", type=int, default=15)
    sp.add_argument("--foreground", action="store_true", help="前台跑（默认 daemon 线程后主进程常驻）")
    sub.add_parser("stop").add_argument("--camera-id", default="")
    sub.add_parser("status")
    args = p.parse_args(argv)

    if args.cmd == "start":
        ok, msg = start_push(
            {
                "cameraId": args.camera_id,
                "rtmpUrl": args.rtmp_url,
                "width": args.width,
                "height": args.height,
                "fps": args.fps,
            }
        )
        print(json.dumps({"ok": ok, "message": msg}, ensure_ascii=False))
        if not ok:
            return 1
        # 常驻：直到 SIGTERM
        try:
            while True:
                time.sleep(1)
                with _lock:
                    if args.camera_id not in _sessions:
                        break
        except KeyboardInterrupt:
            stop_push(args.camera_id)
        return 0
    if args.cmd == "stop":
        ok, msg = stop_push(args.camera_id or None)
        print(json.dumps({"ok": ok, "message": msg}, ensure_ascii=False))
        return 0 if ok else 1
    if args.cmd == "status":
        print(json.dumps(status(), ensure_ascii=False))
        return 0
    p.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
