# -*- coding: utf-8 -*-
"""机载摄像头推流本地执行（cmd/stream）。

用途：Agent 收到 startPush/stopPush 后启停本机 ffmpeg → RTMP。
前置：系统已装 ffmpeg；v4l2 设备可读（或 --sim）。
支持：多路并行（按 cameraId 各一路 ffmpeg，默认上限 2，环境变量 XDZS_STREAM_MAX_PARALLEL）。
禁止：不替代平台 HLS 播放；不启 Docker MediaMTX。
"""
from __future__ import print_function

import glob
import os
import signal
import subprocess
import threading
import time

ALLOWED = frozenset([
    "startPush", "stopPush", "captureStill", "captureDepthStill", "grabFrame",
    "setCameraGimbalLink",
])

_lock = threading.Lock()
# cameraId → {"proc": Popen, "startedAt": float}
_procs = {}
_log_path = "/tmp/mqtt_agent_stream_ffmpeg.log"

# 与现网 smart_rtmpd HLS 切片（约 2s）对齐；x264 默认 gop=250 在低 fps 下会导致数十秒延迟
_HLS_SEGMENT_SEC = 2


def _max_parallel():
    try:
        n = int(os.environ.get("XDZS_STREAM_MAX_PARALLEL") or "2")
        return max(1, min(4, n))
    except Exception:
        return 2


def _gop_frames(fps, segment_sec=None):
    """按帧率计算 GOP，使关键帧间隔约等于 HLS 切片时长（默认 2s）。"""
    seg = segment_sec if segment_sec is not None else _HLS_SEGMENT_SEC
    seg = max(1, int(seg))
    fps = max(1, min(30, int(fps)))
    gop = fps * seg
    gop = max(2, min(gop, fps * 4))
    return gop


def _load_cameras_yaml(path=None):
    """读 cameras.yaml；无 pyyaml 时返回 None。"""
    candidates = []
    if path:
        candidates.append(path)
    env = os.environ.get("XDZS_CAMERAS_YAML")
    if env:
        candidates.append(env)
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    candidates.append(os.path.join(here, "config", "cameras.yaml"))
    for p in candidates:
        if not p or not os.path.isfile(p):
            continue
        try:
            try:
                import yaml  # type: ignore

                with open(p, "r", encoding="utf-8") as f:
                    data = yaml.safe_load(f)
            except ImportError:
                return None
            if isinstance(data, dict):
                return data
        except Exception as e:
            print("[stream_local] cameras.yaml load failed:", p, e)
    return None


def _default_capabilities(gimbal=False):
    """默认能力位（无 yaml 时的兜底）。

    capabilities.gimbal：是否**关联云台**（用途绑定），不是机型名「云台相机」。
    任意一路相机都可设 true；与 sourceType / 安装位置正交。
    """
    return {
        "gimbal": bool(gimbal),
        "panRange": [-180, 180] if gimbal else None,
        "tiltRange": [-60, 60] if gimbal else None,
        "resolutions": [[640, 480], [1280, 720], [1920, 1080]],
        "fpsMax": 30,
        "mono": False,
    }


def _v4l2_card_name(dev):
    """读 sysfs 上的 V4L2 节点名（用于过滤 Metadata）。"""
    base = os.path.basename(str(dev or ""))
    if not base:
        return ""
    try:
        with open("/sys/class/video4linux/%s/name" % base, "r") as f:
            return (f.read() or "").strip()
    except Exception:
        return ""


def _is_capture_device(dev):
    """是否可作为 ffmpeg v4l2 采集源。

    同一颗 UVC 常占两个节点：videoN=Video Capture、videoN+1=Metadata；
    后者不能推流，若当第二路会出现 HLS 一直「加载中」。
    """
    if not dev or not os.path.exists(dev):
        return False
    name = _v4l2_card_name(dev).lower()
    if "metadata" in name:
        return False
    try:
        out = subprocess.check_output(
            ["v4l2-ctl", "--device=" + str(dev), "--list-formats-ext"],
            stderr=subprocess.STDOUT,
            timeout=3,
            universal_newlines=True,
        )
        if not out or "Cannot open" in out:
            return False
        # 采集节点通常列出 Pixel Format；无格式则跳过
        return ("Pixel Format" in out) or ("'" in out and "[" in out)
    except Exception:
        # 无 v4l2-ctl 时：仅排除 metadata 名
        return "metadata" not in name


def _list_capture_devices():
    """枚举本机可采集的 /dev/video*（跳过 metadata）。"""
    devices = []
    for dev in sorted(glob.glob("/dev/video*")):
        if _is_capture_device(dev):
            devices.append(dev)
    return devices


def _auto_camera_name(index, card_name=""):
    """自动枚举显示名：第 1 路「前视 USB」，其后「USB摄像头2」…"""
    if index == 0:
        return "前视 USB"
    label = "USB摄像头%d" % (index + 1)
    # 卡片名有区分度时附带简短后缀，避免再出现「USB 1」这种节点序号
    short = (card_name or "").strip()
    if short and "metadata" not in short.lower():
        if ":" in short:
            short = short.split(":")[0].strip()
        if short and short.lower() not in ("usb camera", "usb cam", "camera"):
            return "%s（%s）" % (label, short[:24])
    return label


def _probe_v4l2_input_format(dev):
    """返回 ffmpeg -input_format 首选：mjpeg > yuyv2 > 空。"""
    import re

    if not dev or not os.path.exists(dev):
        return ""
    try:
        out = subprocess.check_output(
            ["v4l2-ctl", "--device=" + str(dev), "--list-formats-ext"],
            stderr=subprocess.STDOUT,
            timeout=5,
            universal_newlines=True,
        )
    except Exception:
        return "mjpeg"  # 常见 USB 云台兜底
    text = (out or "").upper()
    if "'MJPG'" in text or "MJPEG" in text:
        return "mjpeg"
    if "'YUYV'" in text or "YUYV" in text:
        return "yuyv422"
    return ""


def _probe_v4l2_formats(dev):
    """探测 v4l2 离散分辨率与最大 fps；优先 MJPEG。

    返回 {"resolutions": [[w,h],...], "fpsMax": int, "inputFormat": str}；失败为空 dict。
    """
    import re

    if not dev or not os.path.exists(dev):
        return {}
    try:
        out = subprocess.check_output(
            ["v4l2-ctl", "--device=" + str(dev), "--list-formats-ext"],
            stderr=subprocess.STDOUT,
            timeout=5,
            universal_newlines=True,
        )
    except Exception:
        return {}
    current_fmt = ""
    mjpeg_sizes = []
    other_sizes = []
    fps_max = 0.0
    for raw in (out or "").splitlines():
        line = raw.strip()
        m = re.search(r"\[\d+\]:\s+'([^']+)'", line)
        if m:
            current_fmt = (m.group(1) or "").upper()
            continue
        m = re.search(r"Size:\s+Discrete\s+(\d+)x(\d+)", line, re.I)
        if m:
            wh = [int(m.group(1)), int(m.group(2))]
            if current_fmt in ("MJPG", "MJPEG"):
                mjpeg_sizes.append(wh)
            else:
                other_sizes.append(wh)
            continue
        m = re.search(r"\((\d+(?:\.\d+)?)\s*fps\)", line, re.I)
        if m:
            try:
                fps_max = max(fps_max, float(m.group(1)))
            except Exception:
                pass
    sizes = mjpeg_sizes or other_sizes
    seen = set()
    uniq = []
    for w, h in sizes:
        key = (w, h)
        if key in seen or w < 160 or h < 120:
            continue
        seen.add(key)
        uniq.append([w, h])
    uniq.sort(key=lambda x: x[0] * x[1])
    out_map = {}
    if uniq:
        out_map["resolutions"] = uniq
    if fps_max > 0:
        out_map["fpsMax"] = int(round(fps_max))
    if mjpeg_sizes:
        out_map["inputFormat"] = "mjpeg"
    elif other_sizes:
        out_map["inputFormat"] = "yuyv422"
    return out_map


def _enrich_capabilities(caps, device, gimbal=False):
    """合并默认能力 + v4l2 实测分辨率/fpsMax。"""
    base = _default_capabilities(gimbal=gimbal)
    merged = dict(base)
    if isinstance(caps, dict):
        for k, v in caps.items():
            if v is not None:
                merged[k] = v
    probed = _probe_v4l2_formats(device) if device else {}
    if probed.get("resolutions"):
        merged["resolutions"] = probed["resolutions"]
    if probed.get("fpsMax"):
        merged["fpsMax"] = probed["fpsMax"]
    if "liveStream" not in merged:
        merged["liveStream"] = True
    return merged


def _oak_present():
    """探测 OAK / Movidius 是否在本机可见。

    Agent 跑在容器内时往往看不到宿主机 USB，可用：
      - 环境变量 XDZS_OAK=1
      - 标记文件 oak.present（部署脚本在宿主机检测到后写入）
      - lsusb 03e7 / depthai Device 列表
    """
    env = (os.environ.get("XDZS_OAK") or "").strip().lower()
    if env in ("1", "true", "yes", "on"):
        return True
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for p in (
        os.path.join(here, "data", "oak.present"),
        "/tmp/oak.present",
        "/home/ws/services/mqtt_agent/data/oak.present",
    ):
        if os.path.isfile(p):
            return True
    try:
        out = subprocess.check_output(
            ["lsusb"], stderr=subprocess.STDOUT, timeout=5, universal_newlines=True
        )
        if "03e7:" in out or "Movidius" in out or "Myriad" in out:
            return True
    except Exception:
        pass
    try:
        import depthai as dai  # type: ignore

        if dai.Device.getAllAvailableDevices():
            return True
    except Exception:
        pass
    return False


def _oak_camera_entries(available):
    """OAK-D-Lite：物理 1 USB；彩色 + 双目黑白；直播走宿主机 depthai→RTMP。"""
    return [
        {
            "id": "oak_rgb",
            "name": "OAK 彩色（高清）",
            "sourceType": "oak",
            "device": "",
            "groupId": "oak_d",
            "groupName": "OAK 模组",
            "streamRole": "rgb",
            "roles": ["preview", "oakHdCapture", "capture"],
            "available": bool(available),
            "capabilities": {
                "gimbal": False,
                "liveStream": True,
                "oakHdCapture": True,
                "pip": True,
                "mono": False,
                "depthCapable": True,
                "focusModes": ["auto", "fixed"],
                "resolutions": [
                    [640, 360],
                    [1280, 720],
                    [1920, 1080],
                    [3840, 2160],
                    [4208, 3120],
                ],
                "fpsMax": 30,
                "note": "同一 MyriadX 模组彩色头；直播 depthai→RTMP",
            },
            "defaults": {"width": 1280, "height": 720, "fps": 15},
        },
        {
            "id": "oak_mono",
            "name": "OAK 黑白（工业）",
            "sourceType": "oak",
            "device": "",
            "groupId": "oak_d",
            "groupName": "OAK 模组",
            "streamRole": "mono",
            "roles": ["preview", "oakHdCapture", "capture"],
            "available": bool(available),
            "capabilities": {
                "gimbal": False,
                "liveStream": True,
                "oakHdCapture": True,
                "pip": True,
                "mono": True,
                "depthCapable": True,
                "focusModes": ["fixed"],
                "resolutions": [[640, 480]],
                "fpsMax": 30,
                "note": "同一 MyriadX 模组双目之一；与彩色互斥",
            },
            "defaults": {"width": 640, "height": 480, "fps": 15},
        },
    ]


def _hik_present():
    """探测海康工业相机 USB（2bdf）或标记文件。"""
    env = (os.environ.get("XDZS_HIK") or "").strip().lower()
    if env in ("1", "true", "yes", "on"):
        return True
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for p in (
        os.path.join(here, "data", "hik.present"),
        "/tmp/hik.present",
        "/home/ws/services/mqtt_agent/data/hik.present",
    ):
        if os.path.isfile(p):
            return True
    try:
        out = subprocess.check_output(
            ["lsusb"], stderr=subprocess.STDOUT, timeout=5, universal_newlines=True
        )
        if "2bdf:" in out or "Hikrobot" in out or "Hikvision" in out:
            return True
    except Exception:
        pass
    return False


def _hik_camera_entry(available):
    return {
        "id": "hik_front",
        "name": "海康工业前视",
        "model": "MV-CS050-10UC",
        "sourceType": "hikrobot",
        # USB3 Vision：无 V4L2 device / 无 ROS image topic；device 可填序列号备注
        "device": "",
        "roles": ["preview", "capture"],
        "capabilities": {
            "gimbal": False,
            "liveStream": True,
            "mono": False,
            "fpsMax": 15,
            "resolutions": [[960, 720], [1280, 960], [2448, 2048]],
            "exposureUs": {"min": 15, "max": 1000000, "default": 80000},
            "gainDb": {"min": 0, "max": 24, "default": 10},
            "exposureAuto": ["off", "once", "continuous"],
            "gamma": {"min": 0.0, "max": 4.0, "default": 0.7},
            "enhance": True,
            "note": "宿主机 MVS→RTMP；曝光+Gamma/增强可电控",
        },
        "defaults": {
            "width": 960,
            "height": 720,
            "fps": 8,
            "exposureUs": 80000,
            "gainDb": 10,
            "exposureAuto": "off",
            "gamma": 0.7,
            "enhance": True,
            "digitalShift": 1,
        },
        "topic": "",
        "available": bool(available),
    }


def _merge_hik_into_catalog(cams):
    """目录补齐海康一路；yaml 已登记则纠正 available。"""
    if not isinstance(cams, list):
        return cams
    present = _hik_present()
    has_yaml = os.path.isfile(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "cameras.yaml"))
    by_id = {str(c.get("id") or ""): c for c in cams if isinstance(c, dict)}
    entry = _hik_camera_entry(True if (has_yaml or present) else False)
    if "hik_front" in by_id:
        existing = by_id["hik_front"]
        existing["sourceType"] = "hikrobot"
        existing["available"] = True if (has_yaml or present) else bool(present)
        if not existing.get("model"):
            existing["model"] = entry.get("model") or "MV-CS050-10UC"
        if not existing.get("name"):
            existing["name"] = entry.get("name") or "海康工业前视"
        caps = existing.get("capabilities")
        if not isinstance(caps, dict):
            caps = {}
            existing["capabilities"] = caps
        for k, v in (entry.get("capabilities") or {}).items():
            if k not in caps or caps.get(k) is None:
                caps[k] = v
        return cams
    if has_yaml or present:
        cams.append(entry)
    return cams


def _merge_oak_into_catalog(cams):
    """目录中补齐 OAK 两路；已存在则补齐 capabilities / available。"""
    if not isinstance(cams, list):
        return cams
    present = _oak_present()
    by_id = {str(c.get("id") or ""): c for c in cams if isinstance(c, dict)}
    for oak in _oak_camera_entries(True):
        oid = oak["id"]
        if oid in by_id:
            existing = by_id[oid]
            # 以真探/标记为准；勿因「有任意 cameras.yaml」就假装 OAK 可用
            existing["available"] = bool(present)
            if not existing.get("sourceType"):
                existing["sourceType"] = "oak"
            for gk in ("groupId", "groupName", "streamRole"):
                if not existing.get(gk) and oak.get(gk):
                    existing[gk] = oak.get(gk)
            if not existing.get("groupId"):
                existing["groupId"] = "oak_d"
                existing["groupName"] = existing.get("groupName") or "OAK 模组"
                existing["streamRole"] = existing.get("streamRole") or (
                    "mono" if oid == "oak_mono" else "rgb"
                )
            caps = existing.get("capabilities")
            if not isinstance(caps, dict):
                caps = {}
                existing["capabilities"] = caps
            for k, v in (oak.get("capabilities") or {}).items():
                if k not in caps or caps.get(k) is None:
                    caps[k] = v
            if "liveStream" not in caps or caps.get("liveStream") is False:
                caps["liveStream"] = True
            # 景深：OAK-D 系 RGB+双目，逻辑上标 depthCapable（非每路都能出深度图）
            if "depthCapable" not in caps:
                caps["depthCapable"] = True
            continue
        entry = dict(oak)
        entry["available"] = bool(present)
        # yaml 未登记该 id 时：仅探测到 OAK 才追加
        if not present:
            continue
        caps = entry.get("capabilities") or {}
        caps["depthCapable"] = True
        entry["capabilities"] = caps
        cams.append(entry)
    return cams


def _merge_v4l2_into_catalog(cams):
    """yaml 已有海康等时，仍把未登记的可采集 /dev/video* 并进目录。

    避免「只写了 hik_front」时现场 USB（如 Xitech）永远不出现在 listCameras。
    """
    if not isinstance(cams, list):
        return cams
    claimed = set()
    for c in cams:
        if not isinstance(c, dict):
            continue
        st = str(c.get("sourceType") or "")
        if st in ("hikrobot", "oak", "ros_topic"):
            continue
        dev = str(c.get("device") or "").strip()
        if dev:
            claimed.add(dev)
    live = _list_capture_devices()
    next_idx = 0
    for c in cams:
        if isinstance(c, dict) and str(c.get("id") or "").startswith("usb_"):
            next_idx += 1
    for dev in live:
        if dev in claimed:
            continue
        card = _v4l2_card_name(dev)
        # 已有 usb_* 时从 usb_2 起；首颗额外 USB 用 usb_xitech 风格 id 不稳定，统一 usb_N
        next_idx += 1
        cam_id = "usb_%d" % next_idx
        # 避免与 yaml 已占 id 冲突
        existing_ids = {str(x.get("id") or "") for x in cams if isinstance(x, dict)}
        while cam_id in existing_ids:
            next_idx += 1
            cam_id = "usb_%d" % next_idx
        caps = _enrich_capabilities(None, dev, gimbal=False)
        cams.append(
            {
                "id": cam_id,
                "name": _auto_camera_name(next_idx - 1, card),
                "sourceType": "v4l2",
                "device": dev,
                "roles": ["preview", "capture"],
                "available": True,
                "capabilities": caps,
                "defaults": {"width": 1280, "height": 720, "fps": 15},
                "note": "自动发现（未在 cameras.yaml 登记）",
            }
        )
        claimed.add(dev)
    return cams


def discover_cameras(default_device=None, camera_topic=None, cameras_yaml=None):
    """枚举本机摄像头目录；优先 cameras.yaml 映射，再合并可采集 /dev/video* 与 OAK。"""
    cfg = _load_cameras_yaml(cameras_yaml)
    live_devices = set(_list_capture_devices())
    # yaml 可用性仍对照全部 video 节点是否存在（设备路径可能指向未过滤节点）
    all_video = set(sorted(glob.glob("/dev/video*")))
    cams = []
    default_id = "usb_front"

    if cfg and isinstance(cfg.get("cameras"), list) and cfg.get("cameras"):
        default_id = str(cfg.get("defaultCameraId") or "usb_front")
        for raw in cfg["cameras"]:
            if not isinstance(raw, dict):
                continue
            cam_id = str(raw.get("id") or "").strip()
            if not cam_id:
                continue
            device = str(raw.get("device") or "").strip()
            source_type = str(raw.get("sourceType") or "v4l2").strip() or "v4l2"
            available = True
            if source_type == "oak":
                # 容器内常看不到 OAK USB；yaml 登记即产品具备，available 默认 true
                available = True
            elif source_type == "hikrobot":
                # 同 OAK：MVS 在宿主机；yaml 登记或探测到 2bdf 即可用
                available = True
            elif device:
                available = device in all_video and (
                    device in live_devices or _is_capture_device(device)
                )
            use_dev = device or (default_device or "/dev/video0")
            if source_type == "oak":
                caps = raw.get("capabilities") if isinstance(raw.get("capabilities"), dict) else {}
                caps = dict(caps)
                for oak in _oak_camera_entries(True):
                    if oak["id"] == cam_id:
                        for k, v in (oak.get("capabilities") or {}).items():
                            if k not in caps or caps.get(k) is None:
                                caps[k] = v
                        break
                if "liveStream" not in caps:
                    caps["liveStream"] = True
                use_dev = device
            elif source_type == "hikrobot":
                caps = raw.get("capabilities") if isinstance(raw.get("capabilities"), dict) else {}
                caps = dict(caps)
                for k, v in (_hik_camera_entry(True).get("capabilities") or {}).items():
                    if k not in caps or caps.get(k) is None:
                        caps[k] = v
                if "liveStream" not in caps:
                    caps["liveStream"] = True
                use_dev = device
            else:
                caps = _enrich_capabilities(
                    raw.get("capabilities"),
                    use_dev if available else None,
                    gimbal=(cam_id == "usb_front"),
                )
            item = {
                "id": cam_id,
                "name": str(raw.get("name") or cam_id),
                "sourceType": source_type,
                "device": use_dev,
                "roles": list(raw.get("roles") or (["oakHdCapture", "capture"] if source_type == "oak" else ["preview", "capture"])),
                "available": available,
                "capabilities": caps,
            }
            if raw.get("model"):
                item["model"] = str(raw.get("model"))
            # 物理模组分组（如 OAK：1 USB / 3 传感器 → 多子流）
            if raw.get("groupId"):
                item["groupId"] = str(raw.get("groupId"))
            if raw.get("groupName"):
                item["groupName"] = str(raw.get("groupName"))
            if raw.get("streamRole"):
                item["streamRole"] = str(raw.get("streamRole"))
            if source_type == "oak" and not item.get("groupId"):
                item["groupId"] = "oak_d"
                item["groupName"] = item.get("groupName") or "OAK 模组"
                item["streamRole"] = item.get("streamRole") or (
                    "mono" if "mono" in cam_id else "rgb"
                )
            if raw.get("defaults") and isinstance(raw.get("defaults"), dict):
                item["defaults"] = dict(raw["defaults"])
            if raw.get("topic"):
                item["topic"] = str(raw["topic"])
            elif cam_id == "usb_front" and camera_topic:
                item["topic"] = camera_topic
            cams.append(item)
    else:
        devices = sorted(live_devices) if live_devices else []
        if devices:
            for i, dev in enumerate(devices):
                cam_id = "usb_front" if i == 0 else ("usb_%d" % (i + 1))
                card = _v4l2_card_name(dev)
                caps = _enrich_capabilities(None, dev, gimbal=(i == 0))
                item = {
                    "id": cam_id,
                    "name": _auto_camera_name(i, card),
                    "sourceType": "v4l2",
                    "device": dev,
                    "roles": ["preview", "capture"],
                    "available": True,
                    "capabilities": caps,
                    "defaults": {
                        "width": 1280 if i == 0 else 640,
                        "height": 720 if i == 0 else 480,
                        "fps": 15,
                    },
                }
                if i == 0 and camera_topic:
                    item["topic"] = camera_topic
                cams.append(item)
        else:
            cams.append(
                {
                    "id": "usb_front",
                    "name": "前视 USB",
                    "sourceType": "v4l2",
                    "device": default_device or "/dev/video0",
                    "roles": ["preview", "capture"],
                    "available": False,
                    "capabilities": _default_capabilities(gimbal=True),
                    "defaults": {"width": 1280, "height": 720, "fps": 15},
                }
            )
            if camera_topic:
                cams[0]["topic"] = camera_topic
                cams[0]["sourceType"] = "ros_topic"
            default_id = cams[0]["id"] if cams else "usb_front"

    _merge_hik_into_catalog(cams)
    _merge_oak_into_catalog(cams)
    _merge_v4l2_into_catalog(cams)

    if cams and not any(c.get("id") == default_id for c in cams):
        default_id = cams[0]["id"]
    # 无可用默认时优先海康（原型机）
    if default_id == "usb_front":
        for c in cams:
            if str(c.get("id") or "") == "hik_front" and c.get("available") is not False:
                default_id = "hik_front"
                break

    return {
        "cameras": cams,
        "defaultCameraId": default_id,
        "ts": int(time.time() * 1000),
        "activeCameraIds": list(_procs.keys()),
        "maxParallel": _max_parallel(),
        "oakPresent": _oak_present(),
        "hikPresent": _hik_present(),
    }


def _stop_one_locked(camera_id):
    """持锁停指定 cameraId 的 ffmpeg。"""
    entry = _procs.pop(camera_id, None)
    if entry is None:
        return True, "already_stopped"
    proc = entry.get("proc")
    if proc is None:
        return True, "already_stopped"
    try:
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                proc.terminate()
            try:
                proc.wait(timeout=5)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    proc.kill()
    except Exception as e:
        return False, "stop_error:%s" % e
    return True, "stopped"


def _stop_all_locked():
    ids = list(_procs.keys())
    msgs = []
    for cid in ids:
        ok, msg = _stop_one_locked(cid)
        msgs.append("%s:%s" % (cid, msg if ok else "fail"))
    return True, "stopped_all:%s" % ",".join(msgs) if msgs else "already_stopped"


def _evict_oldest_locked(keep_id=None):
    """并行数超限时踢最旧一路（可保留 keep_id）。"""
    while len(_procs) >= _max_parallel():
        oldest_id = None
        oldest_ts = None
        for cid, ent in _procs.items():
            if keep_id and cid == keep_id:
                continue
            ts = ent.get("startedAt") or 0
            if oldest_ts is None or ts < oldest_ts:
                oldest_ts = ts
                oldest_id = cid
        if oldest_id is None:
            break
        _stop_one_locked(oldest_id)


def stop_push(camera_id=None, sim=False):
    """停止推流；camera_id 空=停全部；指定则只停该路。"""
    if sim:
        with _lock:
            if camera_id:
                _procs.pop(str(camera_id), None)
            else:
                _procs.clear()
        return True, "sim_stopped"
    if not camera_id:
        with _lock:
            ok_usb, msg_usb = _stop_all_locked()
        ok_oak, msg_oak = _oak_host_ctl("stop")
        ok_hik, msg_hik = _hik_host_ctl("stop")
        return ok_usb and ok_oak and ok_hik, "usb=%s; oak=%s; hik=%s" % (msg_usb, msg_oak, msg_hik)
    cid = str(camera_id)
    is_oak = False
    is_hik = False
    with _lock:
        entry = _procs.get(cid)
        is_oak = bool(entry and entry.get("oakHost")) or cid.startswith("oak")
        is_hik = bool(entry and entry.get("hikHost")) or cid.startswith("hik") or str(
            (entry or {}).get("sourceType") or ""
        ) == "hikrobot"
        if not is_oak and not is_hik:
            return _stop_one_locked(cid)
        _procs.pop(cid, None)
    if is_hik:
        ok, msg = _hik_host_ctl("stop", ["--camera-id", cid])
        return ok, msg
    ok, msg = _oak_host_ctl("stop", ["--camera-id", cid])
    return ok, msg


def _default_gateway():
    try:
        out = subprocess.check_output(
            ["ip", "route", "show", "default"],
            stderr=subprocess.STDOUT,
            timeout=3,
            universal_newlines=True,
        )
        parts = (out or "").split()
        if "via" in parts:
            return parts[parts.index("via") + 1]
    except Exception:
        pass
    return "172.17.0.1"


def _oak_ssh_hosts():
    """容器内访问宿主机 OAK/Hik ctl。

    优先：环境变量 / oak_ssh.env → 127.0.0.1（host 网）→ 172.17.0.1（桥接）。
    **禁止**写死旧局域网 IP（.176/.184）；换机后会假失败到离线地址。
    """
    env = (os.environ.get("XDZS_OAK_SSH_HOST") or "").strip()
    from_file = ""
    try:
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        env_path = os.path.join(here, "config", "oak_ssh.env")
        if os.path.isfile(env_path):
            with open(env_path, "r") as f:
                for line in f:
                    line = line.strip()
                    if line.startswith("XDZS_OAK_SSH_HOST="):
                        from_file = line.split("=", 1)[1].strip().strip('"').strip("'")
                        break
    except Exception:
        pass
    hosts = []
    # env/file 优先，便于现场覆盖；再本机回环与 docker0
    for h in (env, from_file, "127.0.0.1", "172.17.0.1"):
        if not h or h in hosts:
            continue
        if h in ("host.docker.internal",):
            continue
        # 拒绝明显过期的历史默认（若误写进 env 也会踩坑，故显式丢掉）
        if h in ("192.168.1.176", "192.168.1.184", "192.168.1.167"):
            print("[stream_local] skip stale OAK_SSH_HOST=%s" % h)
            continue
        hosts.append(h)
    return hosts


def _host_ssh_ctl(ctl_path, action, extra_args=None, label="host"):
    """经 SSH 调宿主机 ctl 脚本（OAK / 海康共用）。"""
    user = (os.environ.get("XDZS_OAK_SSH_USER") or os.environ.get("XDZS_HIK_SSH_USER") or "jetson").strip()
    password = os.environ.get("XDZS_OAK_SSH_PASS") or os.environ.get("XDZS_HIK_SSH_PASS") or "jetson"
    ctl = ctl_path
    args = [action] + list(extra_args or [])
    remote = "bash %s %s" % (ctl, " ".join([_shell_quote(a) for a in args]))
    last_err = "no_host"
    for host in _oak_ssh_hosts():
        try:
            cmd = None
            if _which("sshpass"):
                cmd = [
                    "sshpass",
                    "-p",
                    password,
                    "ssh",
                    "-o",
                    "StrictHostKeyChecking=no",
                    "-o",
                    "UserKnownHostsFile=/dev/null",
                    "-o",
                    "ConnectTimeout=6",
                    "%s@%s" % (user, host),
                    remote,
                ]
            elif _which("ssh"):
                cmd = [
                    "ssh",
                    "-o",
                    "StrictHostKeyChecking=no",
                    "-o",
                    "BatchMode=yes",
                    "-o",
                    "ConnectTimeout=6",
                    "%s@%s" % (user, host),
                    remote,
                ]
            else:
                return False, "ssh_not_found"
            out = subprocess.check_output(
                cmd, stderr=subprocess.STDOUT, timeout=60, universal_newlines=True
            )
            text = (out or "").strip()
            lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
            body = lines[-1] if lines else ""
            compact = body.replace(" ", "")
            print("[stream_local] %s ctl via %s: %s" % (label, host, body[:200]))
            if '"ok":false' in compact or '"ok":False' in compact:
                return False, body or text
            if (
                '"ok":true' in compact
                or "started:" in body
                or body.endswith("stopped")
                or '"activeCameraIds"' in compact
            ):
                return True, body or text
            last_err = body or text or "empty"
        except Exception as e:
            last_err = "%s:%s" % (host, e)
            continue
    return False, "%s_ctl_failed:%s" % (label, last_err)


def _oak_host_ctl(action, extra_args=None):
    """经 SSH 调宿主机 xdzs-oak-stream-ctl.sh（depthai 仅在宿主机可用）。"""
    ctl = (
        os.environ.get("XDZS_OAK_CTL")
        or "/home/jetson/xdzs_oak_stream/xdzs-oak-stream-ctl.sh"
    )
    return _host_ssh_ctl(ctl, action, extra_args=extra_args, label="oak")


def _hik_host_ctl(action, extra_args=None):
    """经 SSH 调宿主机 xdzs-hik-stream-ctl.sh（MVS 仅在宿主机可用）。"""
    ctl = (
        os.environ.get("XDZS_HIK_CTL")
        or "/home/jetson/xdzs_hik_stream/xdzs-hik-stream-ctl.sh"
    )
    return _host_ssh_ctl(ctl, action, extra_args=extra_args, label="hik")


def _which(name):
    try:
        out = subprocess.check_output(["which", name], stderr=subprocess.STDOUT, timeout=2)
        return bool((out or "").strip())
    except Exception:
        return False


def _shell_quote(s):
    s = str(s)
    if not s:
        return "''"
    return "'" + s.replace("'", "'\"'\"'") + "'"


def _pick_payload_val(payload, *keys):
    """从 startPush 体或嵌套 defaults 取首个非空字段。"""
    if not isinstance(payload, dict):
        return None
    for k in keys:
        if k in payload and payload.get(k) is not None and str(payload.get(k)).strip() != "":
            return payload.get(k)
    defaults = payload.get("defaults")
    if isinstance(defaults, dict):
        for k in keys:
            if k in defaults and defaults.get(k) is not None and str(defaults.get(k)).strip() != "":
                return defaults.get(k)
    return None


def _hik_bool_flag(val, default=True):
    if val is None:
        return "1" if default else "0"
    s = str(val).strip().lower()
    if s in ("1", "true", "yes", "on"):
        return "1"
    if s in ("0", "false", "no", "off"):
        return "0"
    return "1" if default else "0"


def _start_hik_push(camera_id, rtmp_url, width, height, fps, sim=False, payload=None):
    """海康启推：宿主机 MVS→ffmpeg RTMP；可带曝光/增强参数。"""
    payload = payload or {}
    if sim:
        with _lock:
            _procs[camera_id] = {"proc": None, "startedAt": time.time(), "hikHost": True}
        return True, "sim_started:%s" % camera_id
    w = int(width or 960)
    f = int(fps or 8)
    if w > 1280:
        w = 1280
    f = max(3, min(12, f))
    # 目录 defaults 兜底（payload 未带曝光时）
    cat_defaults = {}
    try:
        catalog = discover_cameras()
        for c in catalog.get("cameras") or []:
            if isinstance(c, dict) and str(c.get("id") or "") == str(camera_id):
                if isinstance(c.get("defaults"), dict):
                    cat_defaults = c.get("defaults") or {}
                break
    except Exception:
        cat_defaults = {}
    merged = dict(cat_defaults)
    merged.update({k: v for k, v in payload.items() if v is not None})

    exp = _pick_payload_val(merged, "exposureUs", "exposure_us")
    gain = _pick_payload_val(merged, "gainDb", "gain", "gain_db")
    exp_auto = _pick_payload_val(merged, "exposureAuto", "exposure_auto")
    gamma = _pick_payload_val(merged, "gamma")
    enhance = _pick_payload_val(merged, "enhance")
    dshift = _pick_payload_val(merged, "digitalShift", "digital_shift")

    with _lock:
        for cid in list(_procs.keys()):
            meta = _procs.get(cid) or {}
            if cid.startswith("hik") or meta.get("hikHost"):
                _procs.pop(cid, None)
        _evict_oldest_locked(keep_id=None)
    _hik_host_ctl("stop")
    args = [
        "--camera-id",
        camera_id,
        "--rtmp-url",
        rtmp_url,
        "--width",
        str(w),
        "--fps",
        str(f),
    ]
    if exp is not None:
        args.extend(["--exposure-us", str(int(float(exp)))])
    if gain is not None:
        args.extend(["--gain", str(gain)])
    if exp_auto is not None:
        # YAML 未加引号时 off/on 会被解析成 bool
        if isinstance(exp_auto, bool):
            exp_auto = "continuous" if exp_auto else "off"
        args.extend(["--exposure-auto", str(exp_auto).strip().lower()])
    if gamma is not None:
        args.extend(["--gamma", str(gamma)])
    if enhance is not None or cat_defaults:
        args.extend(["--enhance", _hik_bool_flag(enhance, default=True)])
    if dshift is not None:
        args.extend(["--digital-shift", str(int(float(dshift)))])
    # 推流叠加：时间 / 分辨率 / 水印（与抓拍分辨率无关）
    ov_time = _pick_payload_val(merged, "overlayTime", "overlay_time")
    ov_res = _pick_payload_val(merged, "overlayResolution", "overlay_resolution")
    ov_wm = _pick_payload_val(merged, "overlayWatermark", "overlay_watermark", "watermark")
    args.extend(["--overlay-time", _hik_bool_flag(ov_time, default=True)])
    args.extend(["--overlay-resolution", _hik_bool_flag(ov_res, default=True)])
    if ov_wm is not None and str(ov_wm).strip() != "":
        args.extend(["--overlay-watermark", str(ov_wm).strip()])
    else:
        args.extend(["--overlay-watermark", "XDZS"])
    ok, msg = _hik_host_ctl("start", args)
    if not ok:
        return False, msg
    with _lock:
        _procs[camera_id] = {
            "proc": None,
            "startedAt": time.time(),
            "hikHost": True,
            "rtmpUrl": rtmp_url,
            "sourceType": "hikrobot",
        }
    return True, msg


def _start_oak_push(camera_id, rtmp_url, width, height, fps, sim=False):
    """OAK 启推：宿主机 depthai；彩色/黑白共用一块模组，启任一路前先停全部 OAK。"""
    if sim:
        with _lock:
            _procs[camera_id] = {
                "proc": None,
                "startedAt": time.time(),
                "oakHost": True,
                "rtmpUrl": rtmp_url,
                "sourceType": "oak",
            }
        return True, "sim_started:%s" % camera_id
    # 直播分辨率封顶，避免拖垮 Myriad
    w = int(width or 1280)
    h = int(height or 720)
    f = int(fps or 15)
    if camera_id == "oak_mono":
        w, h = 640, 480
        f = max(5, min(20, f))
    else:
        if w > 1280:
            w = 1280
        if h > 720:
            h = 720
        f = max(5, min(15, f))
    # 同物理设备互斥：先清全部 OAK 占位与宿主机进程
    with _lock:
        for cid in list(_procs.keys()):
            meta = _procs.get(cid) or {}
            if cid.startswith("oak") or meta.get("oakHost"):
                _procs.pop(cid, None)
        _evict_oldest_locked(keep_id=None)
    _oak_host_ctl("stop")
    ok, msg = _oak_host_ctl(
        "start",
        [
            "--camera-id",
            camera_id,
            "--rtmp-url",
            rtmp_url,
            "--width",
            str(w),
            "--height",
            str(h),
            "--fps",
            str(f),
        ],
    )
    if not ok:
        return False, msg
    with _lock:
        _procs[camera_id] = {
            "proc": None,
            "startedAt": time.time(),
            "oakHost": True,
            "rtmpUrl": rtmp_url,
            "sourceType": "oak",
        }
    return True, msg


def start_push(payload, sim=False):
    """启推：同 cameraId 先停再启；不同路可并行（受 maxParallel 限制）。

    payload：rtmpUrl、cameraId、device、width/height/fps、overlayTime。
    """
    if not isinstance(payload, dict):
        return False, "bad_payload"
    rtmp_url = str(payload.get("rtmpUrl") or "").strip()
    camera_id = str(payload.get("cameraId") or "usb_front").strip()
    device = str(payload.get("device") or "").strip()
    width = int(payload.get("width") or payload.get("imageWidth") or 640)
    height = int(payload.get("height") or payload.get("imageHeight") or 480)
    fps = int(payload.get("fps") or payload.get("framerate") or 15)
    overlay_raw = payload.get("overlayTime")
    if overlay_raw is None:
        overlay_time = True
    else:
        overlay_time = str(overlay_raw).strip().lower() not in ("0", "false", "no", "off")

    if width < 160:
        width = 160
    if height < 120:
        height = 120
    if fps < 1:
        fps = 1
    if fps > 30:
        fps = 30

    if not rtmp_url:
        return False, "rtmpUrl_required"
    if not rtmp_url.startswith("rtmp://"):
        return False, "rtmpUrl_must_be_rtmp"

    # 以目录为准纠正 device / sourceType
    source_type = str(payload.get("sourceType") or "").strip()
    try:
        catalog = discover_cameras()
        for c in catalog.get("cameras") or []:
            if not isinstance(c, dict):
                continue
            if str(c.get("id") or "") != camera_id:
                continue
            if c.get("available") is False:
                return False, "camera_unavailable:%s" % camera_id
            source_type = str(c.get("sourceType") or source_type or "").strip()
            cat_dev = str(c.get("device") or "").strip()
            if cat_dev:
                device = cat_dev
            break
    except Exception as e:
        print("[stream_local] resolve device from catalog failed:", e)

    if source_type == "oak" or str(camera_id).startswith("oak"):
        return _start_oak_push(camera_id, rtmp_url, width, height, fps, sim=sim)
    if source_type == "hikrobot" or str(camera_id).startswith("hik"):
        return _start_hik_push(
            camera_id, rtmp_url, width, height, fps, sim=sim, payload=payload
        )

    if not device:
        device = "/dev/video0"
    if not _is_capture_device(device):
        return False, "device_not_capture:%s" % device

    with _lock:
        if sim:
            _procs[camera_id] = {"proc": None, "startedAt": time.time()}
            return True, "sim_started:%s %dx%d@%s parallel=%s" % (
                camera_id,
                width,
                height,
                fps,
                len(_procs),
            )

        # 同路重推：先停自己；新路仅在超并行上限时踢最旧
        if camera_id in _procs:
            _stop_one_locked(camera_id)
        else:
            _evict_oldest_locked(keep_id=None)

        if not os.path.exists(device):
            return False, "device_missing:%s" % device

        gop = _gop_frames(fps)
        # USB 云台必须显式 MJPEG：不指定时 ffmpeg 常落 YUYV，画面一片灰/偏色
        input_fmt = _probe_v4l2_input_format(device) or "mjpeg"
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "warning",
            "-fflags",
            "nobuffer",
            "-flags",
            "low_delay",
            "-f",
            "v4l2",
            "-input_format",
            input_fmt,
            "-framerate",
            str(fps),
            "-video_size",
            "%dx%d" % (width, height),
            "-i",
            device,
            "-an",
        ]
        # USB 推流叠：水印 + 分辨率 + 时间（与海康 OpenCV 叠字语义对齐）
        overlay_res = payload.get("overlayResolution")
        if overlay_res is None:
            overlay_res = payload.get("overlay_resolution")
        if overlay_res is None:
            overlay_res = True
        else:
            overlay_res = str(overlay_res).strip().lower() not in ("0", "false", "no", "off")
        watermark = (
            payload.get("overlayWatermark")
            or payload.get("overlay_watermark")
            or payload.get("watermark")
            or "XDZS"
        )
        watermark = str(watermark).strip().replace(":", "\\:").replace("'", "")
        if overlay_time or overlay_res or watermark:
            font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            if not os.path.isfile(font):
                font = "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf"
            parts = []
            font_pfx = ("fontfile=%s:" % font) if os.path.isfile(font) else ""
            # 左上角自上而下：水印 → 分辨率 → 时间（与海康 OpenCV 叠字一致）
            y_cursor = 16
            if watermark:
                parts.append(
                    "drawtext=%sfontsize=22:fontcolor=yellow:box=1:boxcolor=black@0.65:"
                    "x=16:y=%s:text='%s'"
                    % (font_pfx, y_cursor, watermark)
                )
                y_cursor += 32
            if overlay_res:
                parts.append(
                    "drawtext=%sfontsize=22:fontcolor=yellow:box=1:boxcolor=black@0.65:"
                    "x=16:y=%s:text='%dx%d'"
                    % (font_pfx, y_cursor, width, height)
                )
                y_cursor += 32
            if overlay_time:
                parts.append(
                    "drawtext=%sfontsize=22:fontcolor=yellow:box=1:boxcolor=black@0.65:"
                    "x=16:y=%s:text='%%{localtime}'"
                    % (font_pfx, y_cursor)
                )
            if parts:
                cmd.extend(["-vf", ",".join(parts)])
        cmd.extend(
            [
                "-c:v",
                "libx264",
                "-preset",
                "veryfast",
                "-tune",
                "zerolatency",
                "-g",
                str(gop),
                "-keyint_min",
                str(gop),
                "-sc_threshold",
                "0",
                "-bf",
                "0",
                "-pix_fmt",
                "yuv420p",
                "-flush_packets",
                "1",
                "-f",
                "flv",
                rtmp_url,
            ]
        )
        try:
            logf = open(_log_path, "ab", buffering=0)
            print(
                "[stream_local] ffmpeg usb %s %dx%d@%s input=%s overlay=%s"
                % (device, width, height, fps, input_fmt, overlay_time)
            )
            proc = subprocess.Popen(
                cmd,
                stdout=logf,
                stderr=subprocess.STDOUT,
                preexec_fn=os.setsid,
            )
            _procs[camera_id] = {
                "proc": proc,
                "startedAt": time.time(),
                "rtmpUrl": rtmp_url,
                "device": device,
                "sourceType": "v4l2",
            }
            time.sleep(0.8)
            if proc.poll() is not None:
                code = proc.returncode
                _procs.pop(camera_id, None)
                return False, "ffmpeg_exit:%s see %s" % (code, _log_path)
            return True, "started:%s pid=%s %dx%d@%s gop=%s input=%s overlay=%s parallel=%s" % (
                camera_id,
                proc.pid,
                width,
                height,
                fps,
                gop,
                input_fmt,
                overlay_time,
                len(_procs),
            )
        except FileNotFoundError:
            _procs.pop(camera_id, None)
            return False, "ffmpeg_not_found"
        except Exception as e:
            _procs.pop(camera_id, None)
            return False, str(e)


def execute(action, payload, sim=False):
    """白名单入口，返回 (ok, msg)。"""
    action = str(action or "").strip()
    if action not in ALLOWED:
        return False, "action_not_allowed:%s" % action
    if action == "startPush":
        return start_push(payload or {}, sim=sim)
    if action == "captureStill":
        return capture_still(payload or {}, sim=sim)
    if action == "captureDepthStill":
        p = dict(payload or {})
        p["mode"] = "depth"
        return capture_still(p, sim=sim)
    if action == "setCameraGimbalLink":
        return set_camera_gimbal_link(payload or {}, sim=sim)
    if action == "grabFrame":
        return grab_frame(payload or {}, sim=sim)
    return stop_push((payload or {}).get("cameraId"), sim=sim)


def grab_frame(payload, sim=False):
    """推流中截帧（不停播）。海康读旁路 preview；无推流则失败需先 startPush。

    成功 msg：path=/tmp/...
    """
    camera_id = str((payload or {}).get("cameraId") or "").strip()
    out_path = str((payload or {}).get("outPath") or "/tmp/hik_web.jpg").strip()
    if sim:
        return True, "sim_grabFrame:%s:%s" % (camera_id or "default", out_path)
    is_hik = (
        (camera_id and camera_id.startswith("hik"))
        or str((payload or {}).get("sourceType") or "") == "hikrobot"
    )
    if not camera_id:
        # 默认活跃推流路或海康
        with _lock:
            ids = list(_procs.keys())
        camera_id = ids[0] if ids else "hik_front"
        is_hik = camera_id.startswith("hik") or is_hik
    if is_hik:
        ok, msg = _hik_host_ctl(
            "grab",
            ["--camera-id", camera_id, "--out", out_path],
        )
        if not ok:
            return False, msg or "hik_grab_failed"
        # ctl 打印 JSON（可含 jpegBase64）；原样回传给 Agent 填 ack
        body = (msg or "").strip()
        try:
            # 取最后一行 JSON
            line = [ln for ln in body.splitlines() if ln.strip()][-1]
            import json as _json

            obj = _json.loads(line)
            if isinstance(obj, dict) and obj.get("jpegBase64"):
                return True, line
            path = (obj.get("path") if isinstance(obj, dict) else None) or out_path
            return True, "path=%s;%s" % (path, line[:120])
        except Exception:
            return True, "path=%s;%s" % (out_path, body[:160])
    # 非海康：推流中从 RTMP 截一帧（不停播；设备已被 ffmpeg 独占，不能再开 v4l2）
    with _lock:
        entry = dict(_procs.get(camera_id) or {})
        pushing = bool(entry)
    if not pushing:
        return False, "need_start_push:%s" % camera_id
    rtmp_url = str(entry.get("rtmpUrl") or "").strip()
    if not rtmp_url.startswith("rtmp://"):
        return False, "grab_no_rtmp:%s" % camera_id
    out_path = _still_out_path(payload, default="/tmp/usb_grab.jpg")
    try:
        if os.path.isfile(out_path):
            try:
                os.remove(out_path)
            except Exception:
                pass
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-y",
            "-i",
            rtmp_url,
            "-frames:v",
            "1",
            "-q:v",
            "3",
            out_path,
        ]
        proc = subprocess.run(cmd, capture_output=True, timeout=12)
        if proc.returncode != 0 or (not os.path.isfile(out_path)) or os.path.getsize(out_path) < 64:
            err = (proc.stderr or b"").decode("utf-8", "replace")[:160]
            return False, "grab_rtmp_failed:%s" % (err or camera_id)
        # 供 Agent _grab_ack_extra 读盘填 jpegBase64
        return True, "path=%s" % out_path
    except subprocess.TimeoutExpired:
        return False, "grab_rtmp_timeout:%s" % camera_id
    except FileNotFoundError:
        return False, "ffmpeg_not_found"
    except Exception as e:
        return False, "grab_rtmp_err:%s" % str(e)[:120]


def _still_out_path(payload, default="/tmp/hik_web.jpg"):
    """静帧落盘：强制 /tmp 单层文件名，便于调试台 /api/camera/jpeg 读取。"""
    raw = str((payload or {}).get("outPath") or default).strip() or default
    base = os.path.basename(raw.replace("\\", "/"))
    if (not base) or (".." in base) or (not base.lower().endswith((".jpg", ".jpeg", ".png"))):
        base = "hik_web.jpg"
    return "/tmp/" + base


# 调试台预览可带较大 base64；MQTT ack 侧 Agent 另有体积门禁
_STILL_JPEG_B64_MAX = 2 * 1024 * 1024


def _is_jpeg_bytes(raw):
    """是否为 JPEG 魔数（避免 SSH 警告污染写坏预览图）。"""
    return bool(raw) and len(raw) >= 3 and raw[0:2] == b"\xff\xd8"


def _materialize_jpeg_local(path, jpeg_b64=None):
    """把宿主机 JPG 落到容器可见的 /tmp/<basename>（调试台 jpeg 接口用）。

    注意：SSH stderr 不得并入 stdout，否则会把 Warning 写进 jpg 头导致浏览器破图。
    """
    import base64

    base = os.path.basename(str(path or "hik_web.jpg"))
    local = "/tmp/" + base
    raw = None
    if jpeg_b64:
        try:
            raw = base64.b64decode(jpeg_b64)
        except Exception:
            raw = None
        if raw is not None and not _is_jpeg_bytes(raw):
            raw = None
    if raw is None:
        # 经 SSH 从宿主机拉字节（容器 /tmp ≠ 宿主机 /tmp）
        remote = (
            "python3 -c \"import sys; p=sys.argv[1]; d=open(p,'rb').read(); "
            "sys.stdout.buffer.write(d)\" %s" % _shell_quote(path)
        )
        user = (os.environ.get("XDZS_OAK_SSH_USER") or "jetson").strip()
        password = os.environ.get("XDZS_OAK_SSH_PASS") or "jetson"
        for host in _oak_ssh_hosts():
            try:
                if _which("sshpass"):
                    cmd = [
                        "sshpass", "-p", password, "ssh",
                        "-o", "StrictHostKeyChecking=no",
                        "-o", "UserKnownHostsFile=/dev/null",
                        "-o", "LogLevel=ERROR",
                        "-o", "ConnectTimeout=6",
                        "%s@%s" % (user, host), remote,
                    ]
                elif _which("ssh"):
                    cmd = [
                        "ssh", "-o", "StrictHostKeyChecking=no",
                        "-o", "BatchMode=yes",
                        "-o", "LogLevel=ERROR",
                        "-o", "ConnectTimeout=6",
                        "%s@%s" % (user, host), remote,
                    ]
                else:
                    return local, None
                # stderr 丢弃，禁止污染 JPEG
                raw = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, timeout=30)
                if _is_jpeg_bytes(raw):
                    break
                raw = None
            except Exception:
                raw = None
                continue
    if not raw or not _is_jpeg_bytes(raw):
        return local, None
    try:
        with open(local, "wb") as f:
            f.write(raw)
    except Exception:
        pass
    return local, raw


def _still_msg_with_jpeg(path, ctl_msg):
    """统一静帧成功 msg：优先 ctl JSON（含 jpegBase64），并物化到容器 /tmp。"""
    import base64
    import json as _json

    body = (ctl_msg or "").strip()
    line = ""
    try:
        line = [ln for ln in body.splitlines() if ln.strip()][-1]
    except Exception:
        line = body
    obj = None
    if line.startswith("{"):
        try:
            obj = _json.loads(line)
        except Exception:
            obj = None
    if isinstance(obj, dict) and obj.get("ok") is False:
        return False, line or body or "still_failed"
    path = (obj.get("path") if isinstance(obj, dict) else None) or path
    b64 = obj.get("jpegBase64") if isinstance(obj, dict) else None
    local, raw = _materialize_jpeg_local(path, b64)
    if isinstance(obj, dict):
        obj = dict(obj)
        obj["path"] = local
        obj["ok"] = True
        # 清掉宿主机侧 too_large 标记；以容器侧体积为准重算
        obj.pop("jpegSkip", None)
        if b64 and raw and _is_jpeg_bytes(raw) and len(raw) <= _STILL_JPEG_B64_MAX:
            obj["jpegBase64"] = b64
            obj["jpegBytes"] = len(raw)
        elif raw and _is_jpeg_bytes(raw) and len(raw) <= _STILL_JPEG_B64_MAX:
            obj["jpegBase64"] = base64.b64encode(raw).decode("ascii")
            obj["jpegBytes"] = len(raw)
        elif raw and _is_jpeg_bytes(raw):
            obj["jpegBytes"] = len(raw)
            obj["jpegSkip"] = "too_large:%d" % len(raw)
        return True, _json.dumps(obj, ensure_ascii=False)
    # 无 JSON：拼 path + 可选 b64
    out = {"ok": True, "path": local, "message": (line or body)[:160]}
    if raw and _is_jpeg_bytes(raw) and len(raw) <= _STILL_JPEG_B64_MAX:
        out["jpegBase64"] = base64.b64encode(raw).decode("ascii")
        out["jpegBytes"] = len(raw)
    elif raw and _is_jpeg_bytes(raw):
        out["jpegBytes"] = len(raw)
        out["jpegSkip"] = "too_large:%d" % len(raw)
    return True, _json.dumps(out, ensure_ascii=False)


def _resolve_v4l2_device(camera_id, payload):
    """从 payload / 目录解析 UVC 设备节点。"""
    dev = str((payload or {}).get("device") or "").strip()
    if dev.startswith("/dev/"):
        return dev
    try:
        catalog = discover_cameras() or {}
        for c in (catalog.get("cameras") or []):
            if not isinstance(c, dict):
                continue
            if str(c.get("id") or "") != str(camera_id):
                continue
            d = str(c.get("device") or "").strip()
            if d.startswith("/dev/"):
                return d
    except Exception:
        pass
    return ""


def _usb_still_to_json(out_path, source="v4l2"):
    """读已落盘 JPG，组装调试台可用的 JSON（含 jpegBase64）。"""
    import base64
    import json as _json

    if not (os.path.isfile(out_path) and os.path.getsize(out_path) > 0):
        return False, '{"ok":false,"message":"usb_still_empty"}'
    with open(out_path, "rb") as f:
        raw = f.read()
    if not _is_jpeg_bytes(raw):
        return False, '{"ok":false,"message":"usb_still_not_jpeg"}'
    obj = {
        "ok": True,
        "path": out_path,
        "jpegBytes": len(raw),
        "source": source,
    }
    if len(raw) <= _STILL_JPEG_B64_MAX:
        obj["jpegBase64"] = base64.b64encode(raw).decode("ascii")
    else:
        obj["jpegSkip"] = "too_large:%d" % len(raw)
    return True, _json.dumps(obj, ensure_ascii=False)


def _pick_uvc_mjpeg_size(want_w):
    """在 Xitech 等常见 MJPEG 离散档里选不超过 want_w 的最大档。

    禁止默默落到 YUYV：不指定 -input_format 时 ffmpeg 常开 YUYV → 偏绿/缺红。
    """
    want = max(160, min(2592, int(want_w or 1280)))
    # 与 video0 MJPG 枚举对齐（从大到小）
    sizes = (
        (2592, 1944), (2048, 1536), (1920, 1080), (1280, 960),
        (1280, 720), (1024, 768), (800, 600), (640, 480), (320, 240),
    )
    for w, h in sizes:
        if w <= want:
            return w, h
    return 640, 480


def _usb_prepare_v4l2_controls(device):
    """静帧前尽量恢复 AWB，并把异常拉高的 brightness 拉回默认。

    现场曾见 brightness=50（default=0）+ 误走 YUYV → 暗绿偏色。
    """
    try:
        subprocess.call(
            ["v4l2-ctl", "-d", device, "--set-ctrl=white_balance_automatic=1"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3,
        )
        subprocess.call(
            ["v4l2-ctl", "-d", device, "--set-ctrl=brightness=0"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3,
        )
        subprocess.call(
            ["v4l2-ctl", "-d", device, "--set-ctrl=hue=0"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3,
        )
    except Exception:
        pass


def _usb_container_ffmpeg_still(device, out_path, width=1280):
    """容器内 ffmpeg 强制 MJPEG 采帧（禁止 YUYV 兜底偏绿）。"""
    vw, vh = _pick_uvc_mjpeg_size(width)
    _usb_prepare_v4l2_controls(device)
    try:
        if os.path.isfile(out_path):
            os.remove(out_path)
    except Exception:
        pass
    # 单帧 MJPEG + 离散分辨率。勿用 -frames:v N -update（旧 ffmpeg 易写出坏色帧）
    cmd = [
        "ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
        "-f", "v4l2",
        "-input_format", "mjpeg",
        "-video_size", "%dx%d" % (vw, vh),
        "-framerate", "30",
        "-i", device,
        "-frames:v", "1",
        "-q:v", "3",
        out_path,
    ]
    try:
        subprocess.check_output(cmd, stderr=subprocess.STDOUT, timeout=20)
        if os.path.isfile(out_path) and os.path.getsize(out_path) > 0:
            return _usb_still_to_json(out_path, source="v4l2_mjpeg")
        return False, "usb_ffmpeg_empty"
    except Exception as e:
        return False, "usb_ffmpeg_failed:%s" % str(e)[:200]


def _usb_host_opencv_still(device, out_path, width=1280):
    """宿主机 OpenCV 兜底：强制 MJPG FOURCC，读多帧取末帧。"""
    vw, vh = _pick_uvc_mjpeg_size(width)
    idx = 0
    try:
        if str(device).startswith("/dev/video"):
            idx = int(str(device).replace("/dev/video", "") or "0")
    except Exception:
        idx = 0
    py = (
        "import cv2,os,json,base64,sys\n"
        "out=%r; idx=%d; vw=%d; vh=%d; lim=%d\n"
        "cap=cv2.VideoCapture(idx)\n"
        "if not cap.isOpened():\n"
        "  print(json.dumps({'ok':False,'message':'opencv_open_fail'})); sys.exit(0)\n"
        "cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))\n"
        "cap.set(cv2.CAP_PROP_FRAME_WIDTH, vw)\n"
        "cap.set(cv2.CAP_PROP_FRAME_HEIGHT, vh)\n"
        "frame=None\n"
        "for _ in range(12):\n"
        "  ok,fr=cap.read()\n"
        "  if ok and fr is not None: frame=fr\n"
        "cap.release()\n"
        "if frame is None:\n"
        "  print(json.dumps({'ok':False,'message':'opencv_read_fail'})); sys.exit(0)\n"
        "cv2.imwrite(out,frame,[int(cv2.IMWRITE_JPEG_QUALITY),90])\n"
        "d=open(out,'rb').read(); o={'ok':True,'path':out,'jpegBytes':len(d),'source':'opencv_mjpeg'}\n"
        "if 0<len(d)<=lim: o['jpegBase64']=base64.b64encode(d).decode('ascii')\n"
        "else: o['jpegSkip']='too_large:%%d'%%len(d)\n"
        "print(json.dumps(o,ensure_ascii=False))\n"
    ) % (out_path, idx, vw, vh, _STILL_JPEG_B64_MAX)
    remote = "python3 -c %s" % _shell_quote(py)
    user = (os.environ.get("XDZS_OAK_SSH_USER") or "jetson").strip()
    password = os.environ.get("XDZS_OAK_SSH_PASS") or "jetson"
    last_err = "no_host"
    for host in _oak_ssh_hosts():
        try:
            if _which("sshpass"):
                cmd = [
                    "sshpass", "-p", password, "ssh",
                    "-o", "StrictHostKeyChecking=no",
                    "-o", "UserKnownHostsFile=/dev/null",
                    "-o", "LogLevel=ERROR",
                    "-o", "ConnectTimeout=6",
                    "%s@%s" % (user, host), remote,
                ]
            elif _which("ssh"):
                cmd = [
                    "ssh", "-o", "StrictHostKeyChecking=no",
                    "-o", "BatchMode=yes",
                    "-o", "LogLevel=ERROR",
                    "-o", "ConnectTimeout=6",
                    "%s@%s" % (user, host), remote,
                ]
            else:
                return False, "ssh_not_found"
            out = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, timeout=45, universal_newlines=True)
            text = (out or "").strip()
            lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
            body = lines[-1] if lines else ""
            if '"ok":true' in body.replace(" ", ""):
                return True, body
            last_err = body or text or "empty"
        except Exception as e:
            last_err = "%s:%s" % (host, e)
            continue
    return False, "usb_opencv_failed:%s" % last_err


def _usb_host_still(device, out_path, width=1280, height=720):
    """UVC 静帧：优先容器 ffmpeg(v4l2)；失败再宿主机 OpenCV。"""
    _ = height
    ok, msg = _usb_container_ffmpeg_still(device, out_path, width=width)
    if ok:
        return ok, msg
    return _usb_host_opencv_still(device, out_path, width=width)



def _cameras_yaml_path():
    """机载 cameras.yaml 权威路径（与 discover 一致）。"""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for p in (
        os.path.join(here, "config", "cameras.yaml"),
        "/home/ws/services/mqtt_agent/config/cameras.yaml",
        "/home/jetson/robot/services/mqtt_agent/config/cameras.yaml",
    ):
        if os.path.isfile(p):
            return p
    return os.path.join(here, "config", "cameras.yaml")


def set_camera_gimbal_link(payload, sim=False):
    """把指定相机标为关联云台（其余路清 false）；写 cameras.yaml。"""
    camera_id = str((payload or {}).get("cameraId") or "").strip()
    linked = (payload or {}).get("linked")
    if linked is None:
        linked = (payload or {}).get("gimbal")
    want = linked in (True, 1, "1", "true", "True", "yes", "on")
    if not camera_id:
        return False, "cameraId_required"
    if sim:
        return True, "sim_setCameraGimbalLink:%s:%s" % (camera_id, want)
    path = _cameras_yaml_path()
    try:
        import yaml  # type: ignore
    except Exception:
        return False, "pyyaml_missing"
    cfg = {}
    if os.path.isfile(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                cfg = yaml.safe_load(f) or {}
        except Exception as e:
            return False, "yaml_load_failed:%s" % e
    cams = cfg.get("cameras") if isinstance(cfg, dict) else None
    if not isinstance(cams, list) or not cams:
        return False, "cameras_yaml_empty"
    found = False
    for raw in cams:
        if not isinstance(raw, dict):
            continue
        caps = raw.get("capabilities") if isinstance(raw.get("capabilities"), dict) else {}
        if not isinstance(caps, dict):
            caps = {}
            raw["capabilities"] = caps
        cid = str(raw.get("id") or "").strip()
        if cid == camera_id:
            caps["gimbal"] = bool(want)
            found = True
        elif want:
            # 同一时刻只允许一路关联云台，避免双绑
            caps["gimbal"] = False
    if not found:
        return False, "camera_not_in_yaml:%s" % camera_id
    targets = [path]
    # 同步宿主机挂载副本，避免只改容器内临时层
    for alt in (
        "/home/jetson/robot/services/mqtt_agent/config/cameras.yaml",
        "/home/ws/services/mqtt_agent/config/cameras.yaml",
    ):
        if alt not in targets and os.path.isdir(os.path.dirname(alt)):
            targets.append(alt)
    wrote = []
    for tp in targets:
        try:
            with open(tp, "w", encoding="utf-8") as f:
                yaml.safe_dump(cfg, f, allow_unicode=True, default_flow_style=False, sort_keys=False)
            wrote.append(tp)
        except Exception as e:
            if tp == path:
                return False, "yaml_write_failed:%s" % e
    return True, "gimbal_link:%s=%s;wrote=%s" % (camera_id, want, ",".join(wrote))


def capture_still(payload, sim=False):
    """静帧：海康 MVS / OAK depthai / UVC ffmpeg；与直播互斥。

    成功优先回 JSON（含 jpegBase64）：容器调试台 /tmp 与宿主机隔离。
    payload.mode=depth → OAK 立体视差伪彩（任意 oak_* 均可触发）。
    """
    camera_id = str((payload or {}).get("cameraId") or "oak_rgb").strip() or "oak_rgb"
    mode = str((payload or {}).get("mode") or "").strip().lower()
    want_depth = mode in ("depth", "disparity", "stereo") or (
        (payload or {}).get("depth") in (True, 1, "1", "true", "True")
    )
    out_default = "/tmp/oak_depth.jpg" if want_depth else "/tmp/hik_web.jpg"
    out_path = _still_out_path(payload, out_default)
    source_type = str((payload or {}).get("sourceType") or "").strip().lower()
    mono = camera_id == "oak_mono" or str((payload or {}).get("mono") or "").lower() in (
        "1",
        "true",
        "yes",
    )
    if sim:
        return True, "sim_captureStill:%s:%s" % (camera_id, out_path)
    is_hik = camera_id.startswith("hik") or source_type == "hikrobot"
    is_usb = (
        source_type in ("v4l2", "usb", "uvc")
        or camera_id.startswith("usb_")
        or bool(str((payload or {}).get("device") or "").startswith("/dev/video"))
    )
    is_oak = (
        source_type == "oak"
        or camera_id.startswith("oak")
        or (not is_hik and not is_usb)
    )
    if want_depth:
        # 深度伪彩仅 OAK 立体；强制走 oak still --depth
        if not (is_oak or camera_id.startswith("oak") or source_type == "oak"):
            return False, "depth_only_oak"
        is_hik = False
        is_usb = False
        is_oak = True
    if is_hik:
        stop_push(None, sim=False)
        args = ["--out", out_path]
        # grabMaxW / maxW：静帧目标宽（默认机载 HIK_JPEG_MAX_W 或 960）
        max_w = (payload or {}).get("maxW")
        if max_w is None:
            max_w = (payload or {}).get("grabMaxW")
        try:
            if max_w is not None and int(max_w) > 0:
                args.extend(["--max-w", str(int(max_w))])
        except (TypeError, ValueError):
            pass
        for src, flag in (
            ("exposureUs", "--exposure-us"),
            ("gainDb", "--gain"),
            ("exposureAuto", "--exposure-auto"),
            ("gamma", "--gamma"),
        ):
            v = (payload or {}).get(src)
            if v is not None and str(v).strip() != "":
                args.extend([flag, str(v)])
        if (payload or {}).get("enhance") is not None:
            args.extend(["--enhance", "1" if (payload or {}).get("enhance") in (True, 1, "1", "true", "True") else "0"])
        ok, msg = _hik_host_ctl("still", args)
        if not ok:
            return False, msg or "hik_still_failed"
        return _still_msg_with_jpeg(out_path, msg)
    if is_usb and not is_oak:
        stop_push(camera_id, sim=False)
        device = _resolve_v4l2_device(camera_id, payload)
        if not device:
            return False, "usb_device_missing:%s" % camera_id
        w = (payload or {}).get("width") or (payload or {}).get("maxW") or 1280
        h = (payload or {}).get("height") or 720
        try:
            w = int(w)
        except (TypeError, ValueError):
            w = 1280
        try:
            h = int(h)
        except (TypeError, ValueError):
            h = 720
        # maxW 仅宽时保持 16:9 近似
        if (payload or {}).get("maxW") and not (payload or {}).get("height"):
            try:
                mw = int((payload or {}).get("maxW"))
                if mw > 0:
                    w = mw
                    h = max(1, int(round(mw * 9 / 16.0)))
            except (TypeError, ValueError):
                pass
        ok, msg = _usb_host_still(device, out_path, width=w, height=h)
        if not ok:
            return False, msg or "usb_still_failed"
        return _still_msg_with_jpeg(out_path, msg)
    # OAK：仍摄前停直播，避免 DEVICE_ALREADY_IN_USE
    if want_depth and not (is_oak or camera_id.startswith("oak")):
        return False, "depth_only_oak"
    _oak_host_ctl("stop")
    stop_push(None, sim=False)
    args = ["--out", out_path, "--camera-id", camera_id]
    if want_depth:
        args.append("--depth")
    elif mono:
        args.append("--mono")
    ok, msg = _oak_host_ctl("still", args)
    if not ok:
        return False, msg or ("oak_depth_failed" if want_depth else "oak_still_failed")
    return _still_msg_with_jpeg(out_path, msg)


def active_camera_id():
    """兼容旧接口：返回任意一路；多路时见 active_camera_ids。"""
    with _lock:
        if not _procs:
            return None
        return sorted(_procs.keys())[0]


def active_camera_ids():
    with _lock:
        return list(_procs.keys())
