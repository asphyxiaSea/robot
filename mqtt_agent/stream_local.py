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

ALLOWED = frozenset(["startPush", "stopPush", "captureStill", "grabFrame"])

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
    here = os.path.dirname(os.path.abspath(__file__))
    candidates.append(os.path.join(here, "cameras.yaml"))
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
    """默认能力位（无 yaml 时的兜底）。"""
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
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (
        os.path.join(here, "oak.present"),
        "/tmp/oak.present",
        "/home/ws/mqtt_agent/oak.present",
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
    """OAK-D-Lite：彩色 IMX214 + 黑白 OV7251；直播走宿主机 depthai→RTMP。"""
    return [
        {
            "id": "oak_rgb",
            "name": "OAK 彩色（高清）",
            "sourceType": "oak",
            "device": "",
            "roles": ["preview", "oakHdCapture", "capture"],
            "available": bool(available),
            "capabilities": {
                "gimbal": False,
                "liveStream": True,
                "oakHdCapture": True,
                "pip": True,
                "mono": False,
                "focusModes": ["auto", "fixed"],
                "resolutions": [
                    [640, 360],
                    [1280, 720],
                    [1920, 1080],
                    [3840, 2160],
                    [4208, 3120],
                ],
                "fpsMax": 30,
                "note": "直播：宿主机 depthai H264→RTMP；高清 still 另路径",
            },
            "defaults": {"width": 1280, "height": 720, "fps": 15},
        },
        {
            "id": "oak_mono",
            "name": "OAK 黑白（工业）",
            "sourceType": "oak",
            "device": "",
            "roles": ["preview", "oakHdCapture", "capture"],
            "available": bool(available),
            "capabilities": {
                "gimbal": False,
                "liveStream": True,
                "oakHdCapture": True,
                "pip": True,
                "mono": True,
                "focusModes": ["fixed"],
                "resolutions": [[640, 480]],
                "fpsMax": 30,
                "note": "全局快门直播；默认画中画辅路",
            },
            "defaults": {"width": 640, "height": 480, "fps": 15},
        },
    ]


def _hik_present():
    """探测海康工业相机 USB（2bdf）或标记文件。"""
    env = (os.environ.get("XDZS_HIK") or "").strip().lower()
    if env in ("1", "true", "yes", "on"):
        return True
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (
        os.path.join(here, "hik.present"),
        "/tmp/hik.present",
        "/home/ws/mqtt_agent/hik.present",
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
    has_yaml = os.path.isfile(os.path.join(os.path.dirname(os.path.abspath(__file__)), "cameras.yaml"))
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
    has_yaml = os.path.isfile(os.path.join(os.path.dirname(os.path.abspath(__file__)), "cameras.yaml"))
    by_id = {str(c.get("id") or ""): c for c in cams if isinstance(c, dict)}
    for oak in _oak_camera_entries(True):
        oid = oak["id"]
        if oid in by_id:
            existing = by_id[oid]
            # yaml 已登记或宿主机可见 → 目录可用（直播仍看 liveStream=false）
            existing["available"] = True if (has_yaml or present) else bool(present)
            if not existing.get("sourceType"):
                existing["sourceType"] = "oak"
            caps = existing.get("capabilities")
            if not isinstance(caps, dict):
                caps = {}
                existing["capabilities"] = caps
            for k, v in (oak.get("capabilities") or {}).items():
                if k not in caps or caps.get(k) is None:
                    caps[k] = v
            # 产品目录：OAK 已接宿主机直播
            if "liveStream" not in caps or caps.get("liveStream") is False:
                caps["liveStream"] = True
            continue
        entry = dict(oak)
        entry["available"] = bool(present)
        # yaml 未登记该 id 时：仅探测到 OAK 才追加（避免海康-only yaml 被塞 oak）
        if not present:
            continue
        cams.append(entry)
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

    _merge_oak_into_catalog(cams)
    _merge_hik_into_catalog(cams)

    if cams and not any(c.get("id") == default_id for c in cams):
        default_id = cams[0]["id"]
    # 无 V4L2 时默认改海康（原型机）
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
    """容器内访问宿主机 OAK ctl：优先 Docker bridge，勿用局域网默认路由。"""
    env = (os.environ.get("XDZS_OAK_SSH_HOST") or "").strip()
    from_file = ""
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        env_path = os.path.join(here, "oak_ssh.env")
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
    # host 网络 Agent 用 127.0.0.1；桥接网络用 docker0 172.17.0.1
    for h in ("127.0.0.1", "172.17.0.1", env, from_file, "192.168.1.176", "192.168.1.184"):
        if not h or h in hosts:
            continue
        if h in ("host.docker.internal",):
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
        _procs[camera_id] = {"proc": None, "startedAt": time.time(), "hikHost": True}
    return True, msg


def _start_oak_push(camera_id, rtmp_url, width, height, fps, sim=False):
    """OAK 启推：宿主机 depthai；彩色/黑白共用一块模组，启任一路前先停全部 OAK。"""
    if sim:
        with _lock:
            _procs[camera_id] = {"proc": None, "startedAt": time.time(), "oakHost": True}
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
        _procs[camera_id] = {"proc": None, "startedAt": time.time(), "oakHost": True}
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
            y_expr = "h-th-16"
            # 自下而上：时间 → 分辨率 → 水印
            if overlay_time:
                parts.append(
                    "drawtext=%sfontsize=22:fontcolor=yellow:box=1:boxcolor=black@0.65:"
                    "x=w-tw-16:y=%s:text='%%{localtime}'"
                    % (("fontfile=%s:" % font) if os.path.isfile(font) else "", y_expr)
                )
            if overlay_res:
                # 叠在时间上方一行
                y2 = "h-th-48" if overlay_time else y_expr
                parts.append(
                    "drawtext=%sfontsize=22:fontcolor=yellow:box=1:boxcolor=black@0.65:"
                    "x=w-tw-16:y=%s:text='%dx%d'"
                    % (
                        ("fontfile=%s:" % font) if os.path.isfile(font) else "",
                        y2,
                        width,
                        height,
                    )
                )
            if watermark:
                y3 = "h-th-80" if (overlay_time and overlay_res) else (
                    "h-th-48" if (overlay_time or overlay_res) else y_expr
                )
                parts.append(
                    "drawtext=%sfontsize=22:fontcolor=yellow:box=1:boxcolor=black@0.65:"
                    "x=w-tw-16:y=%s:text='%s'"
                    % (
                        ("fontfile=%s:" % font) if os.path.isfile(font) else "",
                        y3,
                        watermark,
                    )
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
            _procs[camera_id] = {"proc": proc, "startedAt": time.time()}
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
    # 非海康：暂无旁路 preview；提示先推流或用 captureStill
    with _lock:
        pushing = camera_id in _procs
    if not pushing:
        return False, "need_start_push:%s" % camera_id
    return False, "grab_unsupported_source:%s" % camera_id


def capture_still(payload, sim=False):
    """静帧：OAK depthai still 或海康 MVS snap；与直播互斥。

    成功返回 path=宿主机 jpg。
    """
    camera_id = str((payload or {}).get("cameraId") or "oak_rgb").strip() or "oak_rgb"
    out_path = str((payload or {}).get("outPath") or "/tmp/oak_still/oak_hd.jpg").strip()
    mono = camera_id == "oak_mono" or str((payload or {}).get("mono") or "").lower() in (
        "1",
        "true",
        "yes",
    )
    if sim:
        return True, "sim_captureStill:%s:%s" % (camera_id, out_path)
    is_hik = camera_id.startswith("hik") or str((payload or {}).get("sourceType") or "") == "hikrobot"
    if is_hik:
        out_path = str((payload or {}).get("outPath") or "/tmp/hik_web.jpg").strip()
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
        body = (msg or "").strip()
        try:
            line = [ln for ln in body.splitlines() if ln.strip()][-1]
            import json as _json

            obj = _json.loads(line)
            if isinstance(obj, dict) and obj.get("jpegBase64"):
                return True, line
            path = (obj.get("path") if isinstance(obj, dict) else None) or out_path
            return True, "path=%s;%s" % (path, line[:120])
        except Exception:
            return True, "path=%s;%s" % (out_path, body[:160])
    # OAK：仍摄前停直播，避免 DEVICE_ALREADY_IN_USE
    _oak_host_ctl("stop")
    stop_push(None, sim=False)
    args = ["--out", out_path]
    if mono:
        args.append("--mono")
    ok, msg = _oak_host_ctl("still", args)
    if ok:
        return True, "path=%s;%s" % (out_path, msg)
    return False, msg or "oak_still_failed"


def active_camera_id():
    """兼容旧接口：返回任意一路；多路时见 active_camera_ids。"""
    with _lock:
        if not _procs:
            return None
        return sorted(_procs.keys())[0]


def active_camera_ids():
    with _lock:
        return list(_procs.keys())
