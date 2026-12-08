# -*- coding: utf-8 -*-
"""近距超声（sensor_hub E09）→ health.proximity + 遥控闸。

设计意图（CURRENT §6n）：
- A：补激光身后盲区；前端按 present 显隐
- B：cmd/motion 按 zone 限速/刹停；无传感器 fail-open
- 参数可 MQTT 热改；落盘 proximity_params.json；平台库为权威（断电后上线回推）
"""
from __future__ import print_function

import json
import os
import threading
import time
import urllib.error
import urllib.request

PARAMS_PATH = os.environ.get(
    "XDZS_PROX_PARAMS_PATH", "/home/ws/mqtt_agent/proximity_params.json"
)

# 环境默认（首次无落盘时）
_DEFAULT_WARN_MM = int(os.environ.get("XDZS_PROX_WARN_MM", "500") or 500)
_DEFAULT_STOP_MM = int(os.environ.get("XDZS_PROX_STOP_MM", "250") or 250)
_DEFAULT_WARN_SCALE = float(os.environ.get("XDZS_PROX_WARN_SCALE", "0.35") or 0.35)
_DEFAULT_GATE = os.environ.get("XDZS_PROX_GATE", "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)
_DEFAULT_GATE_FORWARD = os.environ.get("XDZS_PROX_GATE_FORWARD", "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)

STALE_MS = int(os.environ.get("XDZS_PROX_STALE_MS", "2000") or 2000)
CACHE_TTL_S = float(os.environ.get("XDZS_PROX_CACHE_TTL_S", "0.4") or 0.4)
HTTP_TIMEOUT_S = float(os.environ.get("XDZS_PROX_HTTP_TIMEOUT_S", "0.6") or 0.6)

_lock = threading.RLock()
_cache = {"mono": 0.0, "payload": None}
_runtime = {
    "warnMm": _DEFAULT_WARN_MM,
    "stopMm": _DEFAULT_STOP_MM,
    "warnScale": _DEFAULT_WARN_SCALE,
    "gateEnabled": _DEFAULT_GATE,
    "gateForward": _DEFAULT_GATE_FORWARD,
}


def _clamp_int(v, lo, hi, default):
    try:
        n = int(round(float(v)))
    except Exception:
        return int(default)
    if n < lo:
        return int(lo)
    if n > hi:
        return int(hi)
    return n


def _clamp_float(v, lo, hi, default):
    try:
        n = float(v)
    except Exception:
        return float(default)
    if n < lo:
        return float(lo)
    if n > hi:
        return float(hi)
    return n


def _as_bool(v, default=True):
    if v is None:
        return bool(default)
    if isinstance(v, bool):
        return v
    s = str(v).strip().lower()
    if s in ("1", "true", "yes", "on"):
        return True
    if s in ("0", "false", "no", "off"):
        return False
    return bool(default)


def get_params():
    """当前生效的闸门参数（拷贝）。"""
    with _lock:
        return dict(_runtime)


def params_snapshot():
    """供 getProximityParams ack / health 嵌入。"""
    p = get_params()
    p["file"] = PARAMS_PATH
    p["fileExists"] = os.path.isfile(PARAMS_PATH)
    return p


def _write_file(params):
    try:
        d = os.path.dirname(PARAMS_PATH)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        tmp = PARAMS_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(params, f, ensure_ascii=False, indent=2)
            f.write("\n")
        os.replace(tmp, PARAMS_PATH)
        return True, ""
    except Exception as e:
        return False, str(e)[:120]


def load_persisted():
    """Agent 启动时读落盘；失败则保留环境默认。"""
    if not os.path.isfile(PARAMS_PATH):
        return False, "no_file"
    try:
        with open(PARAMS_PATH, "r") as f:
            raw = json.load(f)
        if not isinstance(raw, dict):
            return False, "bad_json"
        apply_params(raw, persist=False)
        return True, "loaded"
    except Exception as e:
        return False, str(e)[:80]


def apply_params(payload, persist=True):
    """热改运行时参数；可选落盘。返回 (ok, msg, snapshot)。"""
    payload = payload if isinstance(payload, dict) else {}
    with _lock:
        cur = dict(_runtime)
    warn = payload.get("warnMm", payload.get("warn_mm", cur["warnMm"]))
    stop = payload.get("stopMm", payload.get("stop_mm", cur["stopMm"]))
    scale = payload.get("warnScale", payload.get("warn_scale", cur["warnScale"]))
    gate = payload.get("gateEnabled", payload.get("gate", cur["gateEnabled"]))
    forward = payload.get(
        "gateForward", payload.get("gate_forward", cur["gateForward"])
    )

    warn_i = _clamp_int(warn, 50, 5000, cur["warnMm"])
    stop_i = _clamp_int(stop, 30, 2000, cur["stopMm"])
    if stop_i > warn_i:
        stop_i = warn_i
    scale_f = _clamp_float(scale, 0.05, 1.0, cur["warnScale"])
    gate_b = _as_bool(gate, cur["gateEnabled"])
    forward_b = _as_bool(forward, cur["gateForward"])

    next_p = {
        "warnMm": warn_i,
        "stopMm": stop_i,
        "warnScale": scale_f,
        "gateEnabled": gate_b,
        "gateForward": forward_b,
    }
    with _lock:
        _runtime.update(next_p)
        # 清缓存，下一包 health 带新阈值
        _cache["payload"] = None
        _cache["mono"] = 0.0

    msg = "ok"
    if persist:
        ok_w, err = _write_file(next_p)
        if not ok_w:
            msg = "runtime_ok_persist_fail:" + (err or "")
            return True, msg, params_snapshot()
        msg = "saved"
    return True, msg, params_snapshot()


def _hub_base_candidates():
    """容器内访问宿主机 sensor_hub :18765。"""
    bases = []
    env_url = (os.environ.get("XDZS_SENSOR_HUB_URL") or os.environ.get("SENSOR_HUB_URL") or "").strip()
    if env_url:
        bases.append(env_url.rstrip("/"))
    preferred = (os.environ.get("XDZS_SENSOR_HUB_HOST") or "").strip()
    for h in (preferred, "127.0.0.1", "172.17.0.1"):
        if not h:
            continue
        u = "http://%s:18765" % h
        if u not in bases:
            bases.append(u)
    return bases


def _zone_for_mm(mm):
    p = get_params()
    stop_mm = int(p["stopMm"])
    warn_mm = int(p["warnMm"])
    if mm is None:
        return "unknown"
    try:
        v = int(mm)
    except Exception:
        return "unknown"
    if v <= stop_mm:
        return "stop"
    if v <= warn_mm:
        return "warn"
    return "clear"


def _worst_zone(*zones):
    order = {"stop": 3, "warn": 2, "clear": 1, "unknown": 0}
    best = "unknown"
    for z in zones:
        if order.get(str(z), 0) > order.get(best, 0):
            best = str(z)
    return best


def _channel_sector(ch):
    """按角向四分区：front|rear|left|right（互斥，侧向不再并进前后）。

    front: |θ|≤45°；right: -135°<θ<-45°；rear: |θ|≥135°；left: 45°<θ<135°。
    """
    try:
        ang = float(ch.get("angle_deg", ch.get("angleDeg")))
    except Exception:
        corner = str(ch.get("corner") or "").lower()
        role = str(ch.get("role") or "").lower()
        if role == "side":
            if corner in ("fl", "rl"):
                return "left"
            if corner in ("fr", "rr"):
                return "right"
        if corner in ("fr", "fl"):
            return "front"
        if corner in ("rr", "rl"):
            return "rear"
        return None
    if abs(ang) <= 45.0:
        return "front"
    if abs(ang) >= 135.0:
        return "rear"
    if ang > 45.0:
        return "left"
    if ang < -45.0:
        return "right"
    return None


def _empty(reason="unavailable"):
    p = get_params()
    return {
        "present": False,
        "ok": False,
        "ageMs": None,
        "source": "sensor_hub",
        "layout": "",
        "driver": "",
        "channels": [],
        "minFrontMm": None,
        "minRearMm": None,
        "minLeftMm": None,
        "minRightMm": None,
        "zoneFront": "unknown",
        "zoneRear": "unknown",
        "zoneLeft": "unknown",
        "zoneRight": "unknown",
        "zone": "unknown",
        "warnMm": p["warnMm"],
        "stopMm": p["stopMm"],
        "warnScale": p["warnScale"],
        "gateEnabled": p["gateEnabled"],
        "gateForward": p["gateForward"],
        "error": str(reason or "")[:120],
        "hubUrl": "",
    }


def _http_get_json(url, timeout=HTTP_TIMEOUT_S):
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=float(timeout)) as resp:
        raw = resp.read().decode("utf-8", "replace")
    return json.loads(raw)


def _compact_channels(raw_channels):
    out = []
    for item in raw_channels or []:
        if not isinstance(item, dict):
            continue
        mm = item.get("mm")
        try:
            mm_i = int(mm) if mm is not None else None
        except Exception:
            mm_i = None
        ang = item.get("angle_deg", item.get("angleDeg"))
        try:
            ang_f = float(ang) if ang is not None else None
        except Exception:
            ang_f = None
        out.append(
            {
                "ch": int(item.get("ch") or 0),
                "label": str(item.get("label") or ""),
                "corner": str(item.get("corner") or ""),
                "role": str(item.get("role") or ""),
                "angleDeg": ang_f,
                "mm": mm_i,
                "ok": bool(item.get("ok")) and mm_i is not None,
            }
        )
    return out


def _build_from_hub(frame, hub_url):
    if not isinstance(frame, dict):
        return _empty("bad_frame")
    channels = _compact_channels(frame.get("channels"))
    age_ms = frame.get("age_ms")
    try:
        age_i = int(age_ms) if age_ms is not None else None
    except Exception:
        age_i = None
    hub_ok = bool(frame.get("ok"))
    stale = age_i is not None and age_i > STALE_MS
    present = hub_ok and bool(channels) and not stale

    buckets = {"front": [], "rear": [], "left": [], "right": []}
    for ch in channels:
        if not ch.get("ok") or ch.get("mm") is None:
            continue
        sec = _channel_sector(ch)
        if sec in buckets:
            buckets[sec].append(int(ch["mm"]))

    min_front = min(buckets["front"]) if buckets["front"] else None
    min_rear = min(buckets["rear"]) if buckets["rear"] else None
    min_left = min(buckets["left"]) if buckets["left"] else None
    min_right = min(buckets["right"]) if buckets["right"] else None
    zf = _zone_for_mm(min_front)
    zr = _zone_for_mm(min_rear)
    zl = _zone_for_mm(min_left)
    zri = _zone_for_mm(min_right)
    p = get_params()
    return {
        "present": bool(present),
        "ok": bool(present),
        "ageMs": age_i,
        "source": "sensor_hub",
        "layout": str(frame.get("layout") or ""),
        "driver": str(frame.get("driver") or "")[:64],
        "channels": channels,
        "minFrontMm": min_front,
        "minRearMm": min_rear,
        "minLeftMm": min_left,
        "minRightMm": min_right,
        "zoneFront": zf,
        "zoneRear": zr,
        "zoneLeft": zl,
        "zoneRight": zri,
        "zone": _worst_zone(zf, zr, zl, zri),
        "warnMm": p["warnMm"],
        "stopMm": p["stopMm"],
        "warnScale": p["warnScale"],
        "gateEnabled": p["gateEnabled"],
        "gateForward": p["gateForward"],
        "error": "" if present else str(frame.get("error") or ("stale" if stale else "hub_not_ok"))[:120],
        "hubUrl": str(hub_url or "")[:80],
    }


def fetch_proximity(force=False):
    """拉 sensor_hub 并返回 health 用 proximity 字典（带短缓存）。"""
    now = time.monotonic()
    with _lock:
        cached = _cache.get("payload")
        mono = float(_cache.get("mono") or 0.0)
        if (not force) and cached is not None and (now - mono) < CACHE_TTL_S:
            return dict(cached)

    last = _empty("hub_unreachable")
    for base in _hub_base_candidates():
        url = base.rstrip("/") + "/api/ultrasonic"
        try:
            frame = _http_get_json(url)
            payload = _build_from_hub(frame, base)
            with _lock:
                _cache["mono"] = time.monotonic()
                _cache["payload"] = payload
            return dict(payload)
        except urllib.error.HTTPError as e:
            last = _empty("http_%s" % getattr(e, "code", "?"))
            last["hubUrl"] = base[:80]
        except Exception as e:
            last = _empty(str(e)[:80] or "fetch_fail")
            last["hubUrl"] = base[:80]
            continue

    with _lock:
        _cache["mono"] = time.monotonic()
        _cache["payload"] = last
    return dict(last)


def snapshot_for_health():
    """供 Agent.build_health_snapshot 嵌入。"""
    return fetch_proximity(force=False)


def format_gate_tip(info):
    """给人看的闸门提示（方位 + 距离 + 动作）。"""
    if not isinstance(info, dict) or not info.get("gated"):
        return ""
    side = str(info.get("side") or "")
    side_cn = {
        "rear": "后方",
        "front": "前方",
        "left": "左侧",
        "right": "右侧",
    }.get(side, side or "附近")
    mm = info.get("mm")
    try:
        dist = "%dmm" % int(mm) if mm is not None else "未知"
    except Exception:
        dist = "未知"
    act = str(info.get("action") or "")
    axis = str(info.get("axis") or "linear")
    if act == "stop":
        if axis == "angular":
            return "近距刹停：%s约 %s，已禁止该向转动" % (side_cn, dist)
        return "近距刹停：%s约 %s，已禁止该向线速度" % (side_cn, dist)
    if act == "scale":
        if axis == "angular":
            return "近距减速：%s约 %s，角速度已限速" % (side_cn, dist)
        return "近距减速：%s约 %s，线速度已限速" % (side_cn, dist)
    return "近距介入：%s约 %s" % (side_cn, dist)


def _apply_zone_to_speed(speed, zone, mm, side, axis, cfg, info):
    """按 zone 裁剪单一轴速度；更新 info（取更严动作）。"""
    try:
        v = float(speed or 0.0)
    except Exception:
        v = 0.0
    if zone == "stop":
        info["action"] = "stop"
        info["scale"] = 0.0
        info["gated"] = True
        info["side"] = side
        info["zone"] = zone
        info["mm"] = mm
        info["axis"] = axis
        info["tip"] = format_gate_tip(info)
        return 0.0
    if zone == "warn":
        scale = max(0.05, min(1.0, float(cfg.get("warnScale") or 0.35)))
        # 已有 stop 不降级；已有 scale 取更小 scale
        if info.get("action") != "stop":
            prev = float(info.get("scale") or 1.0)
            use = min(prev, scale) if info.get("action") == "scale" else scale
            info["action"] = "scale"
            info["scale"] = use
            info["gated"] = True
            info["side"] = side
            info["zone"] = zone
            info["mm"] = mm
            info["axis"] = axis
            info["tip"] = format_gate_tip(info)
            return v * use
        return 0.0
    return v


def gate_teleop_cmd(linear, angular, prox=None):
    """遥控速度闸：前后管线速，左右管角速度。

    - linear<0 → zoneRear；linear>0 且 gateForward → zoneFront（warn 减速 / stop 禁行）
    - angular>0（左转）→ zoneLeft；angular<0（右转）→ zoneRight
    返回 (linear, angular, info)。
    无 present / 闸关闭 → 原速放行（fail-open）。
    线速刹停时尽量保留角速度以便拧离；角速刹停时保留线速。
    """
    try:
        lin = float(linear or 0.0)
    except Exception:
        lin = 0.0
    try:
        ang = float(angular or 0.0)
    except Exception:
        ang = 0.0
    info = {
        "action": "pass",
        "side": None,
        "zone": None,
        "mm": None,
        "scale": 1.0,
        "gated": False,
        "tip": "",
        "axis": None,
    }
    cfg = get_params()
    if not cfg.get("gateEnabled"):
        info["action"] = "disabled"
        return lin, ang, info
    if abs(lin) < 1e-6 and abs(ang) < 1e-6:
        return lin, ang, info

    if prox is None:
        try:
            prox = fetch_proximity(force=False)
        except Exception as e:
            info["action"] = "skip_no_sensor"
            info["error"] = str(e)[:80]
            return lin, ang, info
    if not isinstance(prox, dict) or not prox.get("present"):
        info["action"] = "skip_no_sensor"
        return lin, ang, info

    # 线速：前后
    if lin < 0:
        lin = _apply_zone_to_speed(
            lin,
            str(prox.get("zoneRear") or "unknown"),
            prox.get("minRearMm"),
            "rear",
            "linear",
            cfg,
            info,
        )
    elif lin > 0 and cfg.get("gateForward"):
        lin = _apply_zone_to_speed(
            lin,
            str(prox.get("zoneFront") or "unknown"),
            prox.get("minFrontMm"),
            "front",
            "linear",
            cfg,
            info,
        )

    # 角速度：左右（ROS +z 左转看左侧）
    if ang > 1e-6:
        ang = _apply_zone_to_speed(
            ang,
            str(prox.get("zoneLeft") or "unknown"),
            prox.get("minLeftMm"),
            "left",
            "angular",
            cfg,
            info,
        )
    elif ang < -1e-6:
        ang = _apply_zone_to_speed(
            ang,
            str(prox.get("zoneRight") or "unknown"),
            prox.get("minRightMm"),
            "right",
            "angular",
            cfg,
            info,
        )

    return lin, ang, info


# 模块导入时尝试落盘恢复（Agent 重启 / 断电后容器起来）
try:
    load_persisted()
except Exception:
    pass
