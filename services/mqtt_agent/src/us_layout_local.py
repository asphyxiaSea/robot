# -*- coding: utf-8 -*-
"""机载超声挂点布局（调试台编辑落盘；三维 postMessage 同源）。"""
from __future__ import print_function

import json
import os

LAYOUT_PATH = os.environ.get(
    "XDZS_US_LAYOUT_PATH",
    "/home/ws/services/mqtt_agent/config/us_layout.json",
)


def _default_channels():
    return [
        {"ch": 1, "corner": "rr", "role": "forward", "label": "后右", "x": -0.26, "y": -0.10, "z": 0.38, "yawDeg": -180},
        {"ch": 2, "corner": "rr", "role": "side", "label": "右后", "x": -0.12, "y": -0.165, "z": 0.38, "yawDeg": -90},
        {"ch": 3, "corner": "fr", "role": "side", "label": "右前", "x": 0.12, "y": -0.165, "z": 0.38, "yawDeg": -90},
        {"ch": 4, "corner": "fr", "role": "forward", "label": "前右", "x": 0.26, "y": -0.10, "z": 0.38, "yawDeg": 0},
        {"ch": 5, "corner": "fl", "role": "forward", "label": "前左", "x": 0.26, "y": 0.10, "z": 0.38, "yawDeg": 0},
        {"ch": 6, "corner": "fl", "role": "side", "label": "左前", "x": 0.12, "y": 0.165, "z": 0.38, "yawDeg": 90},
        {"ch": 7, "corner": "rl", "role": "side", "label": "左后", "x": -0.12, "y": 0.165, "z": 0.38, "yawDeg": 90},
        {"ch": 8, "corner": "rl", "role": "forward", "label": "后左", "x": -0.26, "y": 0.10, "z": 0.38, "yawDeg": 180},
    ]


def _norm_channels(chs):
    out = []
    if not isinstance(chs, list):
        return out
    for c in chs:
        if not isinstance(c, dict):
            continue
        try:
            ch = int(c.get("ch"))
        except Exception:
            continue
        if ch < 1 or ch > 32:
            continue
        out.append(
            {
                "ch": ch,
                "corner": str(c.get("corner") or ""),
                "role": str(c.get("role") or "forward"),
                "label": str(c.get("label") or ("CH%d" % ch)),
                "x": float(c.get("x") or 0),
                "y": float(c.get("y") or 0),
                "z": float(c.get("z") if c.get("z") is not None else 0.38),
                "yawDeg": float(c.get("yawDeg") or 0),
            }
        )
    out.sort(key=lambda r: r["ch"])
    return out


def load_layout():
    """返回 { ok, source, channels }；无文件则默认 8 路。"""
    if os.path.isfile(LAYOUT_PATH):
        try:
            with open(LAYOUT_PATH, "r") as f:
                data = json.load(f)
            chs = _norm_channels(
                data.get("channels") if isinstance(data, dict) else data
            )
            if chs:
                return {
                    "ok": True,
                    "source": "file",
                    "path": LAYOUT_PATH,
                    "channels": chs,
                }
        except Exception as e:
            return {
                "ok": False,
                "error": str(e),
                "source": "file",
                "channels": _default_channels(),
            }
    return {
        "ok": True,
        "source": "default",
        "path": LAYOUT_PATH,
        "channels": _default_channels(),
    }


def save_layout(channels):
    """落盘；channels 为空列表表示「无探头布局」。"""
    chs = _norm_channels(channels)
    # 允许空：显式清空挂点
    if channels is not None and isinstance(channels, list) and len(channels) == 0:
        chs = []
    body = {
        "frame": "base_link",
        "units": "m",
        "layout": "corners_2x4",
        "channels": chs,
    }
    d = os.path.dirname(LAYOUT_PATH)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    tmp = LAYOUT_PATH + ".part"
    with open(tmp, "w") as f:
        json.dump(body, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.rename(tmp, LAYOUT_PATH)
    return {"ok": True, "path": LAYOUT_PATH, "channels": chs, "count": len(chs)}


def reset_layout():
    """删自定义文件，恢复默认。"""
    try:
        if os.path.isfile(LAYOUT_PATH):
            os.remove(LAYOUT_PATH)
    except Exception as e:
        return {"ok": False, "error": str(e)}
    return load_layout()
