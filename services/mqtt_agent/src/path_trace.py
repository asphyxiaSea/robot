# -*- coding: utf-8 -*-
"""巡航来时轨迹：AMCL 面包屑落盘，返航可倒序回走再对接。

设计：稀疏记录（≥minDist）；返航优先倒序途经点，失败或点数不足则直接 dock。
"""
from __future__ import print_function

import json
import math
import os
import threading
import time

TRACE_PATH = os.environ.get(
    "XDZS_PATH_TRACE_PATH", "/home/ws/services/mqtt_agent/data/path_trace.json"
)
MIN_DIST_M = float(os.environ.get("XDZS_PATH_TRACE_MIN_DIST", "0.30") or 0.30)
MAX_POINTS = int(os.environ.get("XDZS_PATH_TRACE_MAX", "400") or 400)

_lock = threading.RLock()
_points = []  # [{x,y,theta,ts}]
_active = False


def clear(reason=""):
    """清空内存与落盘。"""
    global _points, _active
    with _lock:
        _points = []
        _active = False
    try:
        if os.path.isfile(TRACE_PATH):
            os.remove(TRACE_PATH)
    except Exception:
        pass
    if reason:
        print("[path_trace] cleared: %s" % reason)


def begin():
    """巡航开跑：清空并开始记录。"""
    global _points, _active
    with _lock:
        _points = []
        _active = True
    _persist()
    print("[path_trace] begin")


def end(keep=True):
    """巡航结束：停止记录；keep=False 则清空。"""
    global _active
    with _lock:
        _active = False
        n = len(_points)
    if keep:
        _persist()
        print("[path_trace] end keep n=%s" % n)
    else:
        clear("end_discard")


def append_pose(pose):
    """记录一帧位姿（活动中且位移够远）。"""
    if not isinstance(pose, dict):
        return False
    with _lock:
        if not _active:
            return False
        try:
            x = float(pose.get("x"))
            y = float(pose.get("y"))
            th = float(pose.get("theta") if pose.get("theta") is not None else 0.0)
        except Exception:
            return False
        if _points:
            last = _points[-1]
            if math.hypot(x - last["x"], y - last["y"]) < MIN_DIST_M:
                return False
        _points.append(
            {"x": x, "y": y, "theta": th, "ts": int(time.time() * 1000)}
        )
        if len(_points) > MAX_POINTS:
            # 均匀抽稀：丢最前若干
            drop = len(_points) - MAX_POINTS
            _points = _points[drop:]
        n = len(_points)
    if n % 8 == 0:
        _persist()
    return True


def snapshot():
    with _lock:
        return [dict(p) for p in _points]


def count():
    with _lock:
        return len(_points)


def _persist():
    with _lock:
        body = {
            "ts": int(time.time() * 1000),
            "minDistM": MIN_DIST_M,
            "points": list(_points),
        }
    try:
        d = os.path.dirname(TRACE_PATH)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        tmp = TRACE_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(body, f, ensure_ascii=False)
            f.write("\n")
        os.replace(tmp, TRACE_PATH)
    except Exception as e:
        print("[path_trace] persist fail: %s" % e)


def load_persisted():
    """Agent 启动：读盘恢复（供断电后单独返航）。"""
    global _points, _active
    if not os.path.isfile(TRACE_PATH):
        return False
    try:
        with open(TRACE_PATH, "r") as f:
            raw = json.load(f)
        pts = raw.get("points") if isinstance(raw, dict) else None
        if not isinstance(pts, list):
            return False
        cleaned = []
        for p in pts:
            if not isinstance(p, dict):
                continue
            try:
                cleaned.append(
                    {
                        "x": float(p["x"]),
                        "y": float(p["y"]),
                        "theta": float(p.get("theta") or 0.0),
                        "ts": int(p.get("ts") or 0),
                    }
                )
            except Exception:
                continue
        with _lock:
            _points = cleaned
            _active = False
        print("[path_trace] loaded n=%s" % len(cleaned))
        return True
    except Exception as e:
        print("[path_trace] load fail: %s" % e)
        return False


def reverse_waypoints(current=None, home=None, min_points=3, skip_near_m=0.45):
    """生成倒序途经点（不含终点泊位对接，由 dock 收尾）。

    - 丢掉距当前过近的点
    - 若有 home，末尾点靠近泊位则保留到接近处即可
    """
    pts = snapshot()
    if len(pts) < int(min_points):
        return []
    rev = list(reversed(pts))
    out = []
    cx = cy = None
    if isinstance(current, dict):
        try:
            cx = float(current.get("x"))
            cy = float(current.get("y"))
        except Exception:
            cx = cy = None
    hx = hy = None
    if isinstance(home, dict):
        try:
            hx = float(home.get("x"))
            hy = float(home.get("y"))
        except Exception:
            hx = hy = None

    for p in rev:
        if cx is not None and math.hypot(p["x"] - cx, p["y"] - cy) < skip_near_m:
            continue
        # 朝向取「回走」航向：指向下一个更近 home 的方向在后续点再定；先用点上 theta+π
        th = float(p.get("theta") or 0.0) + math.pi
        while th > math.pi:
            th -= 2.0 * math.pi
        while th < -math.pi:
            th += 2.0 * math.pi
        out.append({"x": p["x"], "y": p["y"], "theta": th, "name": "trace"})
        if hx is not None and math.hypot(p["x"] - hx, p["y"] - hy) < skip_near_m:
            break
    # 点太密再抽稀到约 0.6m
    if len(out) >= 2:
        dense = [out[0]]
        for p in out[1:]:
            last = dense[-1]
            if math.hypot(p["x"] - last["x"], p["y"] - last["y"]) >= 0.55:
                dense.append(p)
        if dense[-1] is not out[-1]:
            dense.append(out[-1])
        out = dense
    return out


try:
    load_persisted()
except Exception:
    pass
