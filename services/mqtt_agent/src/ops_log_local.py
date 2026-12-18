# -*- coding: utf-8 -*-
"""整机运维状态日志：边沿 + 处置 + context（机载权威）。

用途：回答「发生了什么」并附带可归因线索（进程/桥/看门狗/人为）。
边界：不做全量遥测；单条 context 控制体积；可选上行 MQTT event/ops。
"""
from __future__ import print_function

import json
import os
import threading
import time
import uuid

_lock = threading.RLock()

_LOG_PATH = os.environ.get(
    "XDZS_OPS_LOG_PATH",
    "/home/ws/services/mqtt_agent/logs/ops_log.jsonl",
)
_MAX_LINES = int(os.environ.get("XDZS_OPS_LOG_MAX", "2000") or "2000")
_MAX_CONTEXT_CHARS = 1200

# 可选：Agent 注入的上行回调 fn(entry_dict)
_uplink_fn = None
_prev_health_bits = {}


def set_uplink(fn):
    """注册上行：Agent 启动时 set_uplink(_publish_ops_event)。"""
    global _uplink_fn
    _uplink_fn = fn


def _now_ms():
    return int(time.time() * 1000)


def _trim_context(ctx):
    if ctx is None:
        return {}
    if not isinstance(ctx, dict):
        return {"raw": str(ctx)[:200]}
    out = {}
    for k, v in list(ctx.items())[:40]:
        if isinstance(v, (str, int, float, bool)) or v is None:
            out[str(k)[:40]] = v if not isinstance(v, str) else v[:160]
        elif isinstance(v, dict):
            out[str(k)[:40]] = _trim_context(v)
        else:
            out[str(k)[:40]] = str(v)[:120]
    raw = json.dumps(out, ensure_ascii=False)
    if len(raw) > _MAX_CONTEXT_CHARS:
        return {"_truncated": raw[:_MAX_CONTEXT_CHARS]}
    return out


def _rotate_file_if_needed():
    """简单裁剪：超限则保留尾部。"""
    try:
        if not os.path.isfile(_LOG_PATH):
            return
        # 按行数粗裁
        with open(_LOG_PATH, "r") as f:
            lines = f.readlines()
        if len(lines) <= _MAX_LINES:
            return
        keep = lines[-_MAX_LINES:]
        tmp = _LOG_PATH + ".tmp"
        with open(tmp, "w") as f:
            f.writelines(keep)
        os.replace(tmp, _LOG_PATH)
    except Exception as e:
        print("[ops_log] rotate err:", e)


def append(module, event, level="info", summary="", context=None, source="onboard"):
    """追加一条运维日志。

    :param module: odom|chassis|nav2|mapping|imu|lidar|agent|lift|gimbal|ops
    :param event: 如 odom.stale / action.ensureChassis / odom.revive
    :param level: info|warn|error
    :param summary: 一句话中文/英文摘要
    :param context: 边沿线索字典
    :return: entry dict
    """
    entry = {
        "id": "ops_" + uuid.uuid4().hex[:12],
        "ts": _now_ms(),
        "module": str(module or "ops")[:32],
        "event": str(event or "ops.note")[:64],
        "level": str(level or "info")[:16],
        "summary": str(summary or "")[:200],
        "source": str(source or "onboard")[:32],
        "context": _trim_context(context),
    }
    line = json.dumps(entry, ensure_ascii=False) + "\n"
    with _lock:
        try:
            d = os.path.dirname(_LOG_PATH) or "."
            if not os.path.isdir(d):
                os.makedirs(d)
            with open(_LOG_PATH, "a") as f:
                f.write(line)
            _rotate_file_if_needed()
        except Exception as e:
            print("[ops_log] append err:", e)
    try:
        if _uplink_fn:
            _uplink_fn(entry)
    except Exception as e:
        print("[ops_log] uplink err:", e)
    return entry


def list_entries(limit=100, module=None, level=None, since_ms=None):
    """读尾部日志（新→旧）。"""
    limit = max(1, min(500, int(limit or 100)))
    rows = []
    with _lock:
        try:
            if not os.path.isfile(_LOG_PATH):
                return []
            with open(_LOG_PATH, "r") as f:
                lines = f.readlines()
        except Exception as e:
            print("[ops_log] list err:", e)
            return []
    for ln in reversed(lines[-(_MAX_LINES):]):
        ln = (ln or "").strip()
        if not ln:
            continue
        try:
            row = json.loads(ln)
        except Exception:
            continue
        if module and str(row.get("module") or "") != str(module):
            continue
        if level and str(row.get("level") or "") != str(level):
            continue
        if since_ms is not None:
            try:
                if int(row.get("ts") or 0) < int(since_ms):
                    continue
            except Exception:
                pass
        rows.append(row)
        if len(rows) >= limit:
            break
    return rows


def note_action(action, ok, msg="", context=None, source="debug_http"):
    """写操作埋点（ensureChassis / reviveOdom 等）。"""
    action = str(action or "").strip()
    level = "info" if ok else "warn"
    module = "chassis"
    if "odom" in action.lower() or "revive" in action.lower():
        module = "odom"
    elif "nav" in action.lower() or "Nav2" in action:
        module = "nav2"
    elif "map" in action.lower() or "Mapping" in action:
        module = "mapping"
    elif "lidar" in action.lower():
        module = "lidar"
    elif "gimbal" in action.lower():
        module = "gimbal"
    elif "lift" in action.lower() or "Lift" in action:
        module = "lift"
    summary = "%s %s" % (action, "ok" if ok else "fail")
    if msg:
        summary = (summary + ": " + str(msg)[:120])[:200]
    ctx = dict(context or {})
    ctx["action"] = action
    ctx["ok"] = bool(ok)
    if msg:
        ctx["msg"] = str(msg)[:160]
    return append(
        module,
        "action." + action,
        level=level,
        summary=summary,
        context=ctx,
        source=source,
    )


def observe_health(health):
    """对比 health 关键位边沿并记日志；返回新增条数。"""
    global _prev_health_bits
    if not isinstance(health, dict):
        return 0
    bits = {
        "odomLive": bool(health.get("odomLive")),
        "imuPresent": bool(health.get("imuPresent")),
        "nav2": bool(health.get("nav2") or health.get("nav2Running")),
        "mappingRunning": bool(health.get("mappingRunning")),
        "stackReady": bool(health.get("stackReady")),
    }
    # 底盘驱动：modules 或字段
    ugv = health.get("ugvDriver")
    if ugv is None:
        ugv = health.get("chassisOnline")
    bits["ugvDriver"] = bool(ugv) if ugv is not None else None

    lidar = health.get("lidar")
    if isinstance(lidar, dict):
        bits["lidar"] = bool(lidar.get("running") or lidar.get("ok"))
    elif lidar is not None:
        bits["lidar"] = bool(lidar)

    n = 0
    prev = dict(_prev_health_bits or {})
    if not prev:
        _prev_health_bits = bits
        return 0

    def _edge(key, label, warn_when_false=True):
        nonlocal n
        if bits.get(key) is None or prev.get(key) is None:
            return
        if bool(bits.get(key)) == bool(prev.get(key)):
            return
        became = bool(bits.get(key))
        level = "info" if became else ("warn" if warn_when_false else "info")
        ev = "%s.%s" % (key, "up" if became else "down")
        ctx = {
            "from": prev.get(key),
            "to": bits.get(key),
            "odomAgeMs": health.get("odomAgeMs") or health.get("odom_age_ms"),
            "odomReviveCount": health.get("odomReviveCount") or health.get("odom_revive_count"),
            "nav2Status": health.get("nav2Status"),
            "mappingStatus": health.get("mappingStatus"),
        }
        mod = "ops"
        if "odom" in key.lower():
            mod = "odom"
        elif "imu" in key.lower():
            mod = "imu"
        elif "nav" in key.lower():
            mod = "nav2"
        elif "map" in key.lower():
            mod = "mapping"
        elif "lidar" in key.lower():
            mod = "lidar"
        elif "ugv" in key.lower() or "stack" in key.lower():
            mod = "chassis"
        append(
            mod,
            ev,
            level=level,
            summary="%s %s" % (label, "恢复" if became else "异常/停止"),
            context=ctx,
            source="health_edge",
        )
        n += 1

    _edge("odomLive", "里程计")
    _edge("ugvDriver", "底盘驱动")
    _edge("imuPresent", "IMU")
    _edge("nav2", "Nav2")
    _edge("mappingRunning", "建图")
    _edge("lidar", "雷达")
    _edge("stackReady", "栈就绪")

    _prev_health_bits = bits
    return n
