# -*- coding: utf-8 -*-
"""升降台 / 桅杆：能力契约 + 本地状态（Debug HTTP 与 MQTT 共用）。

现行 xdzs_ugv：无独立实控驱动时以 visualOnly 落盘状态并驱动三维示意；
真机驱动到位后改 capabilities()，禁止另写第二套 action。
"""
from __future__ import print_function

import json
import os
import threading
import time

_lock = threading.RLock()

_STATE_PATH = os.environ.get(
    "XDZS_LIFT_STATE",
    "/home/ws/services/mqtt_agent/data/lift_state.json",
)

# 与 layout_manifest mast_lift max=0.25m 对齐（mm）
_DEFAULT_MIN_MM = 0
_DEFAULT_MAX_MM = 250
_DEFAULT_VEL_MPS = 0.05


def _hw_profile():
    try:
        from health_local import hw_profile_name

        return str(hw_profile_name() or "").strip().lower()
    except Exception:
        return (os.environ.get("XDZS_HW_PROFILE") or "weixue_ugv").strip().lower()


def capabilities():
    """全量能力位：UI 全展示，按此禁用。后续真驱动只改这里。"""
    hw = _hw_profile()
    # 原型机：高度/回零/点动/状态可用（示意）；速度实控未接
    if hw in ("xdzs_ugv", "xdzs", "xdzs_ugv_proto"):
        return {
            "present": True,
            "height": True,
            "velocity": False,
            "home": True,
            "stop": True,
            "status": True,
            "jog": True,
            "gimbalPanTilt": True,
            "visualOnly": True,
            "heightMinMm": _DEFAULT_MIN_MM,
            "heightMaxMm": _DEFAULT_MAX_MM,
            "velocityMinMps": 0.01,
            "velocityMaxMps": 0.20,
            "jogStepMm": 10,
        }
    # 其它档案默认全禁（有硬件再开）
    return {
        "present": False,
        "height": False,
        "velocity": False,
        "home": False,
        "stop": False,
        "status": False,
        "jog": False,
        "gimbalPanTilt": True,
        "visualOnly": True,
        "heightMinMm": _DEFAULT_MIN_MM,
        "heightMaxMm": _DEFAULT_MAX_MM,
        "velocityMinMps": 0.01,
        "velocityMaxMps": 0.20,
        "jogStepMm": 10,
    }


def _default_state():
    caps = capabilities()
    return {
        "heightMm": 0,
        "targetMm": 0,
        "velocityMps": _DEFAULT_VEL_MPS,
        "status": "idle",
        "detail": "",
        "updatedAt": 0,
        "heightMinMm": int(caps.get("heightMinMm") or _DEFAULT_MIN_MM),
        "heightMaxMm": int(caps.get("heightMaxMm") or _DEFAULT_MAX_MM),
    }


def _load():
    st = _default_state()
    try:
        if os.path.isfile(_STATE_PATH):
            with open(_STATE_PATH, "r") as f:
                raw = json.load(f) or {}
            if isinstance(raw, dict):
                st.update(raw)
    except Exception:
        pass
    return st


def _save(st):
    st = dict(st or {})
    st["updatedAt"] = int(time.time() * 1000)
    try:
        d = os.path.dirname(_STATE_PATH) or "."
        if not os.path.isdir(d):
            os.makedirs(d)
        tmp = _STATE_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(st, f, ensure_ascii=False, indent=2)
        os.replace(tmp, _STATE_PATH)
    except Exception:
        pass
    return st


def _clamp_mm(v, lo, hi):
    try:
        x = float(v)
    except Exception:
        x = 0.0
    return int(max(lo, min(hi, round(x))))


def snapshot_for_health():
    """health.lift：能力 + 当前高度/状态。"""
    caps = capabilities()
    with _lock:
        st = _load()
    return {
        "present": bool(caps.get("present")),
        "visualOnly": bool(caps.get("visualOnly")),
        "caps": {
            "height": bool(caps.get("height")),
            "velocity": bool(caps.get("velocity")),
            "home": bool(caps.get("home")),
            "stop": bool(caps.get("stop")),
            "status": bool(caps.get("status")),
            "jog": bool(caps.get("jog")),
            "gimbalPanTilt": bool(caps.get("gimbalPanTilt")),
        },
        "heightMm": int(st.get("heightMm") or 0),
        "targetMm": int(st.get("targetMm") or 0),
        "velocityMps": float(st.get("velocityMps") or _DEFAULT_VEL_MPS),
        "status": str(st.get("status") or "idle"),
        "detail": str(st.get("detail") or "")[:120],
        "heightMinMm": int(st.get("heightMinMm") or caps.get("heightMinMm") or 0),
        "heightMaxMm": int(st.get("heightMaxMm") or caps.get("heightMaxMm") or 250),
        "jogStepMm": int(caps.get("jogStepMm") or 10),
        "height01": _height01(st),
    }


def _height01(st):
    lo = float(st.get("heightMinMm") or 0)
    hi = float(st.get("heightMaxMm") or 250)
    if hi <= lo:
        return 0.0
    h = float(st.get("heightMm") or 0)
    return max(0.0, min(1.0, (h - lo) / (hi - lo)))


def _require_cap(cap_key):
    caps = capabilities()
    if not caps.get("present"):
        return False, "lift_not_present"
    if not caps.get(cap_key):
        return False, "lift_cap_disabled:" + str(cap_key)
    return True, caps


def get_status(payload=None):
    return True, snapshot_for_health()


def set_height(payload=None):
    ok, caps_or_err = _require_cap("height")
    if not ok:
        return False, caps_or_err
    caps = caps_or_err
    payload = payload if isinstance(payload, dict) else {}
    lo = int(caps.get("heightMinMm") or 0)
    hi = int(caps.get("heightMaxMm") or 250)
    target = payload.get("heightMm")
    if target is None and payload.get("height01") is not None:
        try:
            target = lo + float(payload.get("height01")) * (hi - lo)
        except Exception:
            target = 0
    mm = _clamp_mm(target if target is not None else 0, lo, hi)
    with _lock:
        st = _load()
        st["targetMm"] = mm
        # 示意/无实驱：瞬时到位；真驱后续改 moving→到位回调
        st["heightMm"] = mm
        st["status"] = "idle"
        st["detail"] = "visual" if caps.get("visualOnly") else "set"
        st["heightMinMm"] = lo
        st["heightMaxMm"] = hi
        _save(st)
    return True, snapshot_for_health()


def set_velocity(payload=None):
    ok, caps_or_err = _require_cap("velocity")
    if not ok:
        return False, caps_or_err
    caps = caps_or_err
    payload = payload if isinstance(payload, dict) else {}
    try:
        v = float(payload.get("velocityMps"))
    except Exception:
        return False, "bad_velocity"
    vmin = float(caps.get("velocityMinMps") or 0.01)
    vmax = float(caps.get("velocityMaxMps") or 0.2)
    v = max(vmin, min(vmax, v))
    with _lock:
        st = _load()
        st["velocityMps"] = v
        st["detail"] = "velocity_set"
        _save(st)
    return True, snapshot_for_health()


def jog(payload=None, direction=1):
    ok, caps_or_err = _require_cap("jog")
    if not ok:
        return False, caps_or_err
    caps = caps_or_err
    payload = payload if isinstance(payload, dict) else {}
    step = payload.get("stepMm")
    if step is None:
        step = caps.get("jogStepMm") or 10
    try:
        step = abs(int(round(float(step))))
    except Exception:
        step = 10
    lo = int(caps.get("heightMinMm") or 0)
    hi = int(caps.get("heightMaxMm") or 250)
    with _lock:
        st = _load()
        cur = int(st.get("heightMm") or 0)
        nxt = _clamp_mm(cur + direction * step, lo, hi)
        st["targetMm"] = nxt
        st["heightMm"] = nxt
        st["status"] = "idle"
        st["detail"] = "jog"
        _save(st)
    return True, snapshot_for_health()


def lift_up(payload=None):
    return jog(payload, direction=1)


def lift_down(payload=None):
    return jog(payload, direction=-1)


def lift_stop(payload=None):
    ok, caps_or_err = _require_cap("stop")
    if not ok:
        return False, caps_or_err
    with _lock:
        st = _load()
        st["targetMm"] = int(st.get("heightMm") or 0)
        st["status"] = "idle"
        st["detail"] = "stopped"
        _save(st)
    return True, snapshot_for_health()


def lift_home(payload=None):
    ok, caps_or_err = _require_cap("home")
    if not ok:
        return False, caps_or_err
    caps = caps_or_err
    lo = int(caps.get("heightMinMm") or 0)
    return set_height({"heightMm": lo})


def execute(action, payload=None):
    """统一入口：与 stack_local 同类。"""
    action = str(action or "").strip()
    payload = payload if isinstance(payload, dict) else {}
    if action in ("getLiftStatus", "liftStatus"):
        return get_status(payload)
    if action in ("setLiftHeight", "liftSetHeight"):
        return set_height(payload)
    if action in ("setLiftVelocity", "liftSetVelocity"):
        return set_velocity(payload)
    if action in ("liftUp", "liftJogUp"):
        return lift_up(payload)
    if action in ("liftDown", "liftJogDown"):
        return lift_down(payload)
    if action in ("liftStop",):
        return lift_stop(payload)
    if action in ("liftHome",):
        return lift_home(payload)
    return False, "unknown_lift_action:" + action
