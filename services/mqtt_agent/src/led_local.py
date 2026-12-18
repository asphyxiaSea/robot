# -*- coding: utf-8 -*-
"""补光灯本机控制（与 MQTT cmd/led 同源语义）。

发布 `/ugv/led_ctrl`（Float32MultiArray：[chassis, head]，0~255）。
无硬件回读话题 → 以本机落盘为「最后下发态」权威，供 health / 控制页恢复开关。
Debug 台 setLed 与 Agent 共用本模块。
"""
from __future__ import print_function

import json
import os
import threading
import time

_LOCK = threading.Lock()
_STATE_PATH = os.environ.get(
    "XDZS_LED_STATE_PATH",
    "/home/ws/services/mqtt_agent/data/led_state.json",
)
# 内存态：进程内权威；落盘防 Agent 重启丢失
_state = {"chassis": 0.0, "head": 0.0, "updatedAt": 0.0}


def _normalize_level(value, default=0.0):
    """兼容 on/true/1、0~1 比例、0~255 亮度。"""
    if value is None:
        return float(default)
    if isinstance(value, bool):
        return 255.0 if value else 0.0
    try:
        v = float(value)
    except Exception:
        return float(default)
    if v <= 0:
        return 0.0
    if v <= 1.0:
        return 255.0 if v >= 0.5 else max(0.0, v * 255.0)
    if v > 255.0:
        return 255.0
    return v


def parse_levels(payload=None):
    """从 payload 解析 chassis/head。支持 {on} 或 {chassis,head}。"""
    src = payload if isinstance(payload, dict) else {}
    on_flag = src.get("on")
    if on_flag is not None and src.get("chassis") is None and src.get("head") is None:
        level = _normalize_level(on_flag, 0.0)
        return level, level
    default = _normalize_level(on_flag, 0.0) if on_flag is not None else 0.0
    chassis = _normalize_level(src.get("chassis"), default)
    head = _normalize_level(src.get("head"), default)
    return chassis, head


def _load_state_unlocked():
    global _state
    try:
        if not os.path.isfile(_STATE_PATH):
            return
        with open(_STATE_PATH, "r", encoding="utf-8") as f:
            raw = json.load(f)
        if not isinstance(raw, dict):
            return
        _state = {
            "chassis": float(raw.get("chassis") or 0),
            "head": float(raw.get("head") or 0),
            "updatedAt": float(raw.get("updatedAt") or 0),
        }
    except Exception:
        pass


def _save_state_unlocked(chassis, head):
    global _state
    _state = {
        "chassis": float(chassis),
        "head": float(head),
        "updatedAt": time.time(),
    }
    try:
        parent = os.path.dirname(_STATE_PATH) or "."
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        tmp = _STATE_PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(_state, f, ensure_ascii=False)
        os.replace(tmp, _STATE_PATH)
    except Exception:
        pass


def get_led_state():
    """返回最后下发态（无硬件回读）。"""
    with _LOCK:
        if not _state.get("updatedAt"):
            _load_state_unlocked()
        return {
            "chassis": float(_state.get("chassis") or 0),
            "head": float(_state.get("head") or 0),
            "chassisOn": float(_state.get("chassis") or 0) > 0,
            "headOn": float(_state.get("head") or 0) > 0,
            "updatedAt": float(_state.get("updatedAt") or 0),
            "probeable": True,
            "present": True,
            "note": "无回读话题；此为最后下发态（落盘）",
        }


def set_led(payload=None, sim=None):
    """写灯。返回 (ok, data_or_err)。ok 时 data 为 dict。"""
    chassis, head = parse_levels(payload)
    data = {"chassis": chassis, "head": head, "topic": "/ugv/led_ctrl"}
    if sim is None:
        sim = str(os.environ.get("XDZS_SIM") or "").strip().lower() in ("1", "true", "yes")
    if sim:
        data["sim"] = True
        with _LOCK:
            _save_state_unlocked(chassis, head)
        return True, data
    try:
        import ros_prim_local

        client = ros_prim_local.RosbridgeClient()
        try:
            msg = {
                "layout": {"dim": [], "data_offset": 0},
                "data": [float(chassis), float(head)],
            }
            ok = client.publish(
                "/ugv/led_ctrl",
                "std_msgs/Float32MultiArray",
                msg,
            )
            time.sleep(0.03)
        finally:
            try:
                client.close()
            except Exception:
                pass
        if not ok:
            return False, "publish_failed"
        with _LOCK:
            _save_state_unlocked(chassis, head)
        return True, data
    except Exception as e:
        return False, str(e)[:160]


def execute(action, payload=None):
    """dispatch 入口。返回 (ok, msg_or_data)。"""
    action = str(action or "").strip()
    if action in ("setLed", "led.set", "led", "getLed", "led.get"):
        if action in ("getLed", "led.get"):
            return True, get_led_state()
        return set_led(payload or {})
    return False, "unknown_led_action"


# 模块加载时尝试读盘
try:
    with _LOCK:
        _load_state_unlocked()
except Exception:
    pass
