# -*- coding: utf-8 -*-
"""雷达可调参数：vendor yaml 只作出厂默认；现场覆盖落盘 lidar_params.json。

设计：
- 首次：把现行 ydlidar_4ros.yaml 拷为 .factory（出厂快照）
- 用户改参 → 写 lidar_params.json，并按「factory + 覆盖」重写 active yaml
- 生效需 lidarRestart（驱动不热改 ignore/angle/range/frequency）
- 仅 xdzs_ugv（YDLidar）；微雪 LD06 返回 unsupported
"""
from __future__ import print_function

import json
import os
import re
import shutil
import threading

# 可手动调节键（其余 port/baud 等仍跟出厂 yaml，调试台不暴露）
TUNABLE_KEYS = (
    "ignore_array",
    "angle_min",
    "angle_max",
    "range_min",
    "range_max",
    "frequency",
)

# 文档/无 yaml 时的保底出厂值（与 prototype snippet / 现场现行一致）
_BUILTIN_FACTORY = {
    "ignore_array": "-180, -125, 115, 180",
    "angle_min": -180.0,
    "angle_max": 180.0,
    "range_min": 0.01,
    "range_max": 64.0,
    "frequency": 10.0,
}

_YD_YAML = os.environ.get(
    "XDZS_YD_PARAMS",
    "/home/ws/third_party/lidar/src/ydlidar_ros2_driver-master/params/ydlidar_4ros.yaml",
)
_YD_FACTORY = os.environ.get(
    "XDZS_YD_FACTORY",
    _YD_YAML + ".factory",
)
PARAMS_PATH = os.environ.get(
    "XDZS_LIDAR_PARAMS_PATH", "/home/ws/services/mqtt_agent/config/lidar_params.json"
)

_lock = threading.RLock()


def _is_xdzs():
    try:
        from stack_local import _is_xdzs as fn

        return bool(fn())
    except Exception:
        pass
    for path in (
        "/home/ws/xdzs_onboard/hw_profile",
        "/home/ws/services/mqtt_agent/config/hw_profile",
    ):
        try:
            if os.path.isfile(path):
                with open(path, "r") as f:
                    if (f.readline() or "").strip() == "xdzs_ugv":
                        return True
        except Exception:
            pass
    return False


def _parse_scalar(raw):
    s = str(raw or "").strip()
    if not s:
        return ""
    if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
        return s[1:-1]
    low = s.lower()
    if low in ("true", "false"):
        return low == "true"
    try:
        if "." in s or "e" in low:
            return float(s)
        return int(s)
    except Exception:
        return s


# YDLidar 驱动声明为 double 的键：yaml 必须带小数点，否则 InvalidParameterTypeException
_DOUBLE_KEYS = frozenset(
    ("angle_min", "angle_max", "range_min", "range_max", "frequency")
)


def _format_scalar(v, key=None):
    """序列化 yaml 值；double 键强制写成 180.0 形态，禁止裸整数。"""
    if key in _DOUBLE_KEYS:
        try:
            fv = float(v)
        except Exception:
            fv = 0.0
        # 整数值也写 .0，满足 rclcpp double 参数类型
        if abs(fv - round(fv)) < 1e-9:
            return "%d.0" % int(round(fv))
        t = ("%.6f" % fv).rstrip("0").rstrip(".")
        if "." not in t:
            t = t + ".0"
        return t
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        t = ("%.6f" % v).rstrip("0").rstrip(".")
        return t if t else "0"
    if isinstance(v, int):
        return str(v)
    # ignore_array 等字符串加引号
    s = str(v)
    if re.search(r"[\s,#:\-]", s) or s == "":
        return json.dumps(s, ensure_ascii=False)
    return s


def _read_yaml_keys(path):
    """粗读 ros__parameters 下扁平键（不依赖 PyYAML）。"""
    out = {}
    if not path or not os.path.isfile(path):
        return out
    try:
        with open(path, "r") as f:
            lines = f.readlines()
    except Exception:
        return out
    for line in lines:
        if "#" in line:
            code, _cmt = line.split("#", 1)
        else:
            code = line
        m = re.match(r"^(\s*)([A-Za-z0-9_]+)\s*:\s*(.*?)\s*$", code)
        if not m:
            continue
        key = m.group(2)
        if key not in TUNABLE_KEYS:
            continue
        out[key] = _parse_scalar(m.group(3))
    return out


def _ensure_factory_locked():
    """无 .factory 时把现行 yaml 拷为出厂快照（只做一次）。"""
    if os.path.isfile(_YD_FACTORY):
        return True, "factory_exists"
    if not os.path.isfile(_YD_YAML):
        return False, "active_yaml_missing"
    try:
        shutil.copy2(_YD_YAML, _YD_FACTORY)
        return True, "factory_created"
    except Exception as e:
        return False, "factory_copy_failed:" + str(e)[:120]


def _load_overlay():
    if not os.path.isfile(PARAMS_PATH):
        return {}
    try:
        with open(PARAMS_PATH, "r") as f:
            raw = json.load(f)
        return raw if isinstance(raw, dict) else {}
    except Exception:
        return {}


def _factory_tunables():
    """出厂可调值：优先 .factory yaml，否则 active yaml，再否则内置。"""
    ok, _msg = _ensure_factory_locked()
    src = _YD_FACTORY if os.path.isfile(_YD_FACTORY) else _YD_YAML
    keys = _read_yaml_keys(src)
    out = dict(_BUILTIN_FACTORY)
    for k in TUNABLE_KEYS:
        if k in keys:
            out[k] = keys[k]
    if not ok and not keys:
        pass
    return out


def _clamp_payload(payload, base):
    out = dict(base)
    if not isinstance(payload, dict):
        return out
    if "ignore_array" in payload and payload.get("ignore_array") is not None:
        out["ignore_array"] = str(payload.get("ignore_array")).strip()
    for k, lo, hi in (
        ("angle_min", -180.0, 180.0),
        ("angle_max", -180.0, 180.0),
        ("range_min", 0.0, 5.0),
        ("range_max", 0.5, 64.0),
        ("frequency", 3.0, 16.0),
    ):
        if k not in payload or payload.get(k) is None:
            continue
        try:
            v = float(payload.get(k))
        except Exception:
            continue
        if v < lo:
            v = lo
        if v > hi:
            v = hi
        out[k] = v
    # 角区/量程合理性
    try:
        if float(out["angle_min"]) > float(out["angle_max"]):
            out["angle_min"], out["angle_max"] = out["angle_max"], out["angle_min"]
        if float(out["range_min"]) > float(out["range_max"]):
            out["range_min"] = max(0.01, float(out["range_max"]) * 0.1)
    except Exception:
        pass
    return out


def _write_overlay(params):
    folder = os.path.dirname(PARAMS_PATH) or "."
    if folder and not os.path.isdir(folder):
        os.makedirs(folder)
    body = {k: params[k] for k in TUNABLE_KEYS if k in params}
    tmp = PARAMS_PATH + ".tmp"
    with open(tmp, "w") as f:
        json.dump(body, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.replace(tmp, PARAMS_PATH)


def _rebuild_active_yaml(params):
    """以 .factory 为底，替换可调键写入 active yaml。"""
    ok, msg = _ensure_factory_locked()
    if not os.path.isfile(_YD_FACTORY):
        return False, msg if not ok else "factory_missing"
    with open(_YD_FACTORY, "r") as f:
        lines = f.readlines()
    replaced = set()
    out_lines = []
    for line in lines:
        raw = line
        code = line.split("#", 1)[0]
        m = re.match(r"^(\s*)([A-Za-z0-9_]+)\s*:\s*(.*?)\s*$", code)
        if m and m.group(2) in params and m.group(2) in TUNABLE_KEYS:
            key = m.group(2)
            indent = m.group(1)
            out_lines.append(
                "%s%s: %s\n" % (indent, key, _format_scalar(params[key], key=key))
            )
            replaced.add(key)
        else:
            out_lines.append(raw)
    # factory 缺键时追加到 ros__parameters 块末
    missing = [k for k in TUNABLE_KEYS if k not in replaced]
    if missing:
        # 找最后一行缩进参数，追加
        insert_at = len(out_lines)
        indent = "    "
        for i in range(len(out_lines) - 1, -1, -1):
            m = re.match(r"^(\s+)[A-Za-z0-9_]+\s*:", out_lines[i])
            if m:
                indent = m.group(1)
                insert_at = i + 1
                break
        for k in missing:
            out_lines.insert(
                insert_at,
                "%s%s: %s\n" % (indent, k, _format_scalar(params[k], key=k)),
            )
            insert_at += 1
    tmp = _YD_YAML + ".tmp"
    with open(tmp, "w") as f:
        f.writelines(out_lines)
    os.replace(tmp, _YD_YAML)
    return True, "yaml_rebuilt"


def params_snapshot():
    """调试台读取：出厂 / 覆盖 / 现行生效。"""
    with _lock:
        if not _is_xdzs():
            return {
                "ok": False,
                "supported": False,
                "error": "unsupported_hw",
                "hint": "仅 xdzs_ugv（YDLidar）支持雷达参数调节；微雪 LD06 改 launch/升级包",
                "hwProfile": "weixue_or_other",
            }
        _ensure_factory_locked()
        factory = _factory_tunables()
        overlay = _load_overlay()
        effective = _clamp_payload(overlay, factory)
        active = _read_yaml_keys(_YD_YAML)
        for k in TUNABLE_KEYS:
            if k in active:
                effective[k] = active[k]
        # 若有 overlay 则以 overlay 合并 factory 为准（active 应已同步；读盘兜底）
        if overlay:
            effective = _clamp_payload(overlay, factory)
        return {
            "ok": True,
            "supported": True,
            "hwProfile": "xdzs_ugv",
            "factory": factory,
            "overlay": {k: overlay[k] for k in TUNABLE_KEYS if k in overlay},
            "params": effective,
            "file": PARAMS_PATH,
            "fileExists": os.path.isfile(PARAMS_PATH),
            "yaml": _YD_YAML,
            "factoryYaml": _YD_FACTORY,
            "factoryYamlExists": os.path.isfile(_YD_FACTORY),
            "restartRequired": True,
            "tunableKeys": list(TUNABLE_KEYS),
        }


def apply_params(payload, persist=True, restart=True):
    """写入覆盖并重写 active yaml；默认重启雷达生效。

    返回 (ok, msg, snapshot)
    """
    with _lock:
        if not _is_xdzs():
            return False, "unsupported_hw", params_snapshot()
        factory = _factory_tunables()
        merged = _clamp_payload(payload or {}, factory)
        if persist:
            try:
                _write_overlay(merged)
            except Exception as e:
                return False, "persist_failed:" + str(e)[:120], None
        ok_y, msg_y = _rebuild_active_yaml(merged)
        if not ok_y:
            return False, msg_y, None
    msg = msg_y
    if restart:
        try:
            from stack_local import lidar_restart

            ok_r, msg_r = lidar_restart()
            msg = msg_y + "; restart=" + ("ok" if ok_r else "fail:" + str(msg_r)[:80])
            if not ok_r:
                snap = params_snapshot()
                return False, msg, snap
        except Exception as e:
            snap = params_snapshot()
            return False, "yaml_ok_restart_failed:" + str(e)[:120], snap
    return True, msg, params_snapshot()


def restore_factory(restart=True):
    """清除现场覆盖，active yaml 恢复出厂快照。"""
    with _lock:
        if not _is_xdzs():
            return False, "unsupported_hw", params_snapshot()
        ok, msg = _ensure_factory_locked()
        if not os.path.isfile(_YD_FACTORY):
            return False, msg if not ok else "factory_missing", None
        try:
            if os.path.isfile(PARAMS_PATH):
                os.remove(PARAMS_PATH)
        except Exception as e:
            return False, "clear_overlay_failed:" + str(e)[:80], None
        try:
            shutil.copy2(_YD_FACTORY, _YD_YAML)
        except Exception as e:
            return False, "restore_yaml_failed:" + str(e)[:120], None
    msg = "factory_restored"
    if restart:
        try:
            from stack_local import lidar_restart

            ok_r, msg_r = lidar_restart()
            msg = msg + "; restart=" + ("ok" if ok_r else "fail:" + str(msg_r)[:80])
            if not ok_r:
                return False, msg, params_snapshot()
        except Exception as e:
            return False, "restored_restart_failed:" + str(e)[:120], params_snapshot()
    return True, msg, params_snapshot()
