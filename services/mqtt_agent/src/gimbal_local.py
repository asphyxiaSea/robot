# -*- coding: utf-8 -*-
"""云台期望态（Debug HTTP 与 MQTT 共用）。

权威：本机 pan/tilt 落盘；三维与页面读这一层。
真机：尽力 publish `/ugv/gimbal_joint_cmd`；失败不回滚期望态（visualOnly / 无设备时仍 ok）。
对齐：lift_local 的「期望态中间层」契约。
"""
from __future__ import print_function

import json
import math
import os
import threading
import time

_lock = threading.RLock()

_STATE_PATH = os.environ.get(
    "XDZS_GIMBAL_STATE",
    "/home/ws/services/mqtt_agent/data/gimbal_state.json",
)

_PAN_MIN, _PAN_MAX = -180.0, 180.0
_TILT_MIN, _TILT_MAX = -60.0, 60.0


def _hw_profile():
    try:
        from health_local import hw_profile_name

        return str(hw_profile_name() or "").strip().lower()
    except Exception:
        return (os.environ.get("XDZS_HW_PROFILE") or "weixue_ugv").strip().lower()


def capabilities():
    """能力位：UI 按此禁用；真机不可达时仍允许写期望态。"""
    hw = _hw_profile()
    # 原型机有话题口；无实机时 publish 失败也不挡期望态
    if hw in ("xdzs_ugv", "xdzs", "xdzs_ugv_proto", "weixue_ugv"):
        return {
            "present": True,
            "panTilt": True,
            "visualOnly": False,  # 会尝试实控；失败仍保留期望态
            "panMin": _PAN_MIN,
            "panMax": _PAN_MAX,
            "tiltMin": _TILT_MIN,
            "tiltMax": _TILT_MAX,
        }
    return {
        "present": False,
        "panTilt": False,
        "visualOnly": True,
        "panMin": _PAN_MIN,
        "panMax": _PAN_MAX,
        "tiltMin": _TILT_MIN,
        "tiltMax": _TILT_MAX,
    }


def _default_state():
    return {
        "panDegree": 0.0,
        "tiltDegree": 0.0,
        "status": "idle",
        "detail": "",
        "hwApplied": False,
        "hwError": "",
        "updatedAt": 0,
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


def _clamp(v, lo, hi):
    try:
        x = float(v)
    except Exception:
        x = 0.0
    return max(lo, min(hi, x))


def snapshot_for_health():
    """health.gimbal / getGimbalStatus。"""
    caps = capabilities()
    with _lock:
        st = _load()
    return {
        "present": bool(caps.get("present")),
        "visualOnly": bool(caps.get("visualOnly")),
        "caps": {
            "panTilt": bool(caps.get("panTilt")),
            # 兼容旧 UI data-lift-cap=gimbalPanTilt
            "gimbalPanTilt": bool(caps.get("panTilt")),
        },
        "panDegree": float(st.get("panDegree") or 0),
        "tiltDegree": float(st.get("tiltDegree") or 0),
        "status": str(st.get("status") or "idle"),
        "detail": str(st.get("detail") or "")[:120],
        "hwApplied": bool(st.get("hwApplied")),
        "hwError": str(st.get("hwError") or "")[:160],
        "panMin": float(caps.get("panMin") if caps.get("panMin") is not None else _PAN_MIN),
        "panMax": float(caps.get("panMax") if caps.get("panMax") is not None else _PAN_MAX),
        "tiltMin": float(caps.get("tiltMin") if caps.get("tiltMin") is not None else _TILT_MIN),
        "tiltMax": float(caps.get("tiltMax") if caps.get("tiltMax") is not None else _TILT_MAX),
    }


def _joint_msg(pan_deg, tilt_deg):
    """拼 JointState：UI 抬头为正；关节 pt_link1_to_pt_link2 符号相反故 tilt 取反。"""
    pan_rad = float(pan_deg) * math.pi / 180.0
    tilt_rad = -float(tilt_deg) * math.pi / 180.0
    return {
        "header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": ""},
        "name": [
            "left_up_wheel_link_joint",
            "left_down_wheel_link_joint",
            "right_up_wheel_link_joint",
            "right_down_wheel_link_joint",
            "pt_base_link_to_pt_link1",
            "pt_link1_to_pt_link2",
        ],
        "position": [0.0, 0.0, 0.0, 0.0, pan_rad, tilt_rad],
        "velocity": [],
        "effort": [],
    }


_jsp_ensure_lock = threading.Lock()
_jsp_ensure_at = 0.0


def _jsp_alive():
    """joint_state_publisher 是否在跑（云台实控前置）。"""
    try:
        import subprocess

        out = subprocess.check_output(
            ["pgrep", "-af", "joint_state_publisher"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3,
        )
        for line in (out or "").splitlines():
            if "pgrep" in line:
                continue
            if "joint_state_publisher" in line:
                return True
    except Exception:
        pass
    return False


def _find_ugv_urdf():
    candidates = [
        "/home/ws/third_party/waveshare/ugv/install/ugv_description/share/ugv_description/urdf/ugv_rover.urdf",
        "/home/ws/third_party/waveshare/ugv/install/ugv_description/share/ugv_description/urdf/ugv.urdf",
        "/home/ws/third_party/waveshare/ugv/src/ugv_main/ugv_description/urdf/ugv_rover.urdf",
        "/home/ws/third_party/waveshare/ugv/src/ugv_main/ugv_description/urdf/ugv.urdf",
    ]
    for p in candidates:
        if os.path.isfile(p):
            return p
    return ""


def ensure_gimbal_jsp(force=False):
    """缺 JSP 时带 URDF 拉起（对齐 recover/_start_ugv_gimbal_jsp_115）。

    裸启会卡 Waiting for robot_description；限频，避免拖死 setGimbal。
    """
    global _jsp_ensure_at
    if not force and _jsp_alive():
        return True, "already"
    with _jsp_ensure_lock:
        if not force and _jsp_alive():
            return True, "already"
        now = time.time()
        # 失败重试也限频，避免每次 setGimbal 都 pkill/拉起
        if not force and (now - _jsp_ensure_at) < 8.0:
            return _jsp_alive(), "throttled"
        _jsp_ensure_at = now
        urdf = _find_ugv_urdf()
        if not urdf:
            return False, "urdf_missing"
        try:
            import subprocess

            # 清掉无 URDF 的僵死 JSP
            subprocess.call(
                ["pkill", "-f", "joint_state_publisher"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            time.sleep(0.4)
            bash = (
                "source /opt/ros/humble/setup.bash; "
                "source /home/ws/third_party/waveshare/ugv/install/setup.bash 2>/dev/null || true; "
                "nohup ros2 run joint_state_publisher joint_state_publisher "
                + json.dumps(urdf)
                + " --ros-args -r __ns:=/ugv "
                + "-p source_list:=\"['/ugv/gimbal_joint_cmd']\" "
                + ">/tmp/ugv_jsp.log 2>&1 &"
            )
            subprocess.Popen(
                ["bash", "-lc", bash],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            deadline = time.time() + 3.5
            while time.time() < deadline:
                if _jsp_alive():
                    return True, "started"
                time.sleep(0.25)
            return False, "jsp_start_timeout"
        except Exception as e:
            return False, str(e)[:120]


def _try_publish(pan_deg, tilt_deg, sim=False):
    """尽力实控；返回 (ok, err)。"""
    if sim:
        return True, ""
    # xdzs 云台依赖 JSP 合成 /ugv/joint_states；容器重启后常缺 → 假成功不动
    hw = _hw_profile()
    if hw in ("xdzs_ugv", "xdzs", "xdzs_ugv_proto", "weixue_ugv"):
        ok_jsp, jsp_detail = ensure_gimbal_jsp(force=False)
        if not ok_jsp and not _jsp_alive():
            return False, "jsp_missing:" + str(jsp_detail)
    try:
        import ros_prim_local

        client = ros_prim_local.RosbridgeClient()
        try:
            ok = client.publish(
                "/ugv/gimbal_joint_cmd",
                "sensor_msgs/JointState",
                _joint_msg(pan_deg, tilt_deg),
            )
            time.sleep(0.03)
        finally:
            try:
                client.close()
            except Exception:
                pass
        if not ok:
            return False, "publish_failed"
        return True, ""
    except Exception as e:
        return False, str(e)[:160]


def get_status(payload=None):
    return True, snapshot_for_health()


def set_angle(payload=None, try_hw=True, sim=False):
    """写期望 pan/tilt；可选尝试真机。期望态写入成功即 ok。"""
    caps = capabilities()
    if not caps.get("present") or not caps.get("panTilt"):
        # 仍允许写示意，便于无档案机型预览
        pass
    payload = payload if isinstance(payload, dict) else {}
    pan = _clamp(
        payload.get("panDegree") if payload.get("panDegree") is not None else 0,
        float(caps.get("panMin") if caps.get("panMin") is not None else _PAN_MIN),
        float(caps.get("panMax") if caps.get("panMax") is not None else _PAN_MAX),
    )
    tilt = _clamp(
        payload.get("tiltDegree") if payload.get("tiltDegree") is not None else 0,
        float(caps.get("tiltMin") if caps.get("tiltMin") is not None else _TILT_MIN),
        float(caps.get("tiltMax") if caps.get("tiltMax") is not None else _TILT_MAX),
    )
    # 显式 forceVisual：只改期望态
    if payload.get("forceVisual") in (True, 1, "1", "true", "yes"):
        try_hw = False

    hw_ok = False
    hw_err = ""
    detail = "desired"
    if try_hw and not caps.get("visualOnly"):
        hw_ok, hw_err = _try_publish(pan, tilt, sim=sim)
        detail = "hw" if hw_ok else ("desired+hw_fail" if hw_err else "desired")
    elif caps.get("visualOnly") or not try_hw:
        detail = "visual"

    with _lock:
        st = _load()
        st["panDegree"] = pan
        st["tiltDegree"] = tilt
        st["status"] = "idle"
        st["detail"] = detail
        st["hwApplied"] = bool(hw_ok)
        st["hwError"] = hw_err if not hw_ok else ""
        _save(st)
    return True, snapshot_for_health()


def zero(payload=None, try_hw=True, sim=False):
    body = payload if isinstance(payload, dict) else {}
    body = dict(body)
    body["panDegree"] = 0
    body["tiltDegree"] = 0
    return set_angle(body, try_hw=try_hw, sim=sim)


def execute(action, payload=None, sim=False):
    """统一入口。"""
    action = str(action or "").strip()
    payload = payload if isinstance(payload, dict) else {}
    if action in ("getGimbalStatus", "gimbalStatus"):
        return get_status(payload)
    if action in ("setGimbal", "gimbalSetAngle", "setAngle"):
        try_hw = payload.get("tryHw")
        if try_hw is None:
            try_hw = True
        return set_angle(payload, try_hw=bool(try_hw), sim=sim)
    if action in ("gimbalZero", "zeroGimbal"):
        return zero(payload, try_hw=True, sim=sim)
    return False, "unknown_gimbal_action:" + action
