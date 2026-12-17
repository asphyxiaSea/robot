#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机载权威态（对齐普维 O_STATUS）：任务占位 / 模式 / 泊位 / 速度链偏好。

落盘：/tmp/xdzs_onboard_state.json（原子写）。
平台经 cmd/mission 读写；health 上行带 busy 字段，减少 Redis/jar 空窗干扰。
"""
from __future__ import print_function

import json
import os
import threading
import time

STATE_PATH = os.environ.get("XDZS_ONBOARD_STATE", "/tmp/xdzs_onboard_state.json")

MODE_IDLE = "IDLE"
MODE_MAPPING = "MAPPING"
MODE_NAV = "NAV"
MODE_MISSION = "MISSION"

PHASE_IDLE = "idle"
PHASE_RUNNING = "running"
PHASE_RETURNING = "returning"

# Nav2 启停生命周期（机载权威；平台读 health 即可，勿靠瞬时 pgrep 猜）
NAV2_STOPPED = "stopped"       # 已关闭
NAV2_STARTING = "starting"     # 开启中
NAV2_RUNNING = "running"       # 已开启
NAV2_STOPPING = "stopping"     # 关闭中
NAV2_FAILED = "failed"         # 启/停失败（detail 带原因）

NAV2_STATUS_LABEL = {
    NAV2_STOPPED: "已关闭",
    NAV2_STARTING: "开启中",
    NAV2_RUNNING: "已开启",
    NAV2_STOPPING: "关闭中",
    NAV2_FAILED: "失败",
}

# 建图会话生命周期（机载权威；对齐 Nav2 态，平台少靠 sticky intent / SSH pgrep）
MAPPING_STOPPED = "stopped"
MAPPING_STARTING = "starting"
MAPPING_RUNNING = "running"
MAPPING_STOPPING = "stopping"
MAPPING_SAVING = "saving"
MAPPING_FAILED = "failed"

MAPPING_STATUS_LABEL = {
    MAPPING_STOPPED: "已关闭",
    MAPPING_STARTING: "开启中",
    MAPPING_RUNNING: "建图中",
    MAPPING_STOPPING: "关闭中",
    MAPPING_SAVING: "保存中",
    MAPPING_FAILED: "失败",
}

_lock = threading.RLock()
# Nav2 状态变更即时回调（Agent 注册后立刻上行 health，避免等 health_period）
_nav2_status_listeners = []
_mapping_status_listeners = []


def add_nav2_status_listener(fn):
    """注册 nav2 状态变更监听：fn(status, label, detail)。"""
    if fn is None or fn in _nav2_status_listeners:
        return
    _nav2_status_listeners.append(fn)


def _notify_nav2_status(status, label, detail):
    for fn in list(_nav2_status_listeners):
        try:
            fn(status, label, detail)
        except Exception:
            pass


def add_mapping_status_listener(fn):
    """注册建图状态变更监听：fn(status, label, detail)。"""
    if fn is None or fn in _mapping_status_listeners:
        return
    _mapping_status_listeners.append(fn)


def _notify_mapping_status(status, label, detail):
    for fn in list(_mapping_status_listeners):
        try:
            fn(status, label, detail)
        except Exception:
            pass


def _default_state():
    return {
        "v": 1,
        "mode": MODE_IDLE,
        "mission": {
            "busy": False,
            "phase": PHASE_IDLE,
            "runId": "",
            "missionId": "",
            "taskName": "",
            "mapId": "",
            "waypointCount": 0,
            "waypoints": [],
            "ts": 0,
        },
        "home": {
            "mapId": "",
            "x": 0.0,
            "y": 0.0,
            "theta": 0.0,
            "ts": 0,
        },
        "velChain": {
            # 无 CM 时保证 Nav2 速度能到 /cmd_vel（smoothed 中继 + 必要时 cmd_vel_nav 直中继）
            "preferCmdVelNavRelay": True,
            "useCollisionMonitor": False,
            "ts": 0,
        },
        "nav2": {
            "status": NAV2_STOPPED,
            "label": NAV2_STATUS_LABEL[NAV2_STOPPED],
            "mapId": "",
            "mapDir": "",
            "detail": "",
            "ts": 0,
        },
        "mapping": {
            "status": MAPPING_STOPPED,
            "label": MAPPING_STATUS_LABEL[MAPPING_STOPPED],
            "dir": "",
            "displayName": "",
            "detail": "",
            "ts": 0,
        },
        "updatedAt": 0,
    }


def _atomic_write(path, obj):
    d = os.path.dirname(path) or "."
    if not os.path.isdir(d):
        try:
            os.makedirs(d)
        except Exception:
            pass
    tmp = path + ".tmp.%s" % os.getpid()
    body = json.dumps(obj, ensure_ascii=False, indent=2)
    with open(tmp, "w") as f:
        f.write(body)
        f.flush()
        try:
            os.fsync(f.fileno())
        except Exception:
            pass
    os.rename(tmp, path)


def load_state():
    """读盘；损坏或缺文件则回默认。"""
    with _lock:
        if not os.path.isfile(STATE_PATH):
            return _default_state()
        try:
            with open(STATE_PATH, "r") as f:
                raw = json.load(f)
            if not isinstance(raw, dict):
                return _default_state()
            base = _default_state()
            base.update({k: raw.get(k, base.get(k)) for k in base.keys()})
            # 子对象合并，避免旧文件缺字段
            for key in ("mission", "home", "velChain", "nav2", "mapping"):
                cur = base.get(key) if isinstance(base.get(key), dict) else {}
                old = raw.get(key) if isinstance(raw.get(key), dict) else {}
                merged = _default_state()[key]
                merged.update(cur)
                merged.update(old)
                base[key] = merged
            return base
        except Exception:
            return _default_state()


def save_state(state):
    with _lock:
        st = state if isinstance(state, dict) else _default_state()
        st["updatedAt"] = int(time.time() * 1000)
        _atomic_write(STATE_PATH, st)
        return st


def snapshot_for_health():
    """供 telemetry/health 嵌入，字段保持短小。"""
    st = load_state()
    m = st.get("mission") or {}
    h = st.get("home") or {}
    v = st.get("velChain") or {}
    n2 = st.get("nav2") or {}
    mp = st.get("mapping") or {}
    busy = bool(m.get("busy")) or str(st.get("mode") or "") == MODE_MISSION
    phase = str(m.get("phase") or PHASE_IDLE)
    if busy and phase == PHASE_IDLE:
        phase = PHASE_RUNNING
    nav2_status = str(n2.get("status") or NAV2_STOPPED)
    if nav2_status not in NAV2_STATUS_LABEL:
        nav2_status = NAV2_STOPPED
    # 兼容旧字段：启停中间态也算栈「在动」，避免 UI 在关闭中闪回「未启动」
    nav2_up = nav2_status in (NAV2_RUNNING, NAV2_STARTING, NAV2_STOPPING)
    mapping_status = str(mp.get("status") or MAPPING_STOPPED)
    if mapping_status not in MAPPING_STATUS_LABEL:
        mapping_status = MAPPING_STOPPED
    mapping_up = mapping_status in (
        MAPPING_RUNNING, MAPPING_STARTING, MAPPING_STOPPING, MAPPING_SAVING
    )
    return {
        "mode": str(st.get("mode") or MODE_IDLE),
        "missionBusy": bool(busy),
        "missionPhase": phase,
        "runId": str(m.get("runId") or ""),
        "missionId": str(m.get("missionId") or ""),
        "taskName": str(m.get("taskName") or ""),
        "mapId": str(m.get("mapId") or h.get("mapId") or n2.get("mapId") or ""),
        # 当前导航用地图目录（map_list 下）；调试台/控制页应对齐此权威
        "mapDir": str(n2.get("mapDir") or ""),
        "homeX": float(h.get("x") or 0.0),
        "homeY": float(h.get("y") or 0.0),
        "homeTheta": float(h.get("theta") or 0.0),
        "preferCmdVelNavRelay": bool(v.get("preferCmdVelNavRelay", True)),
        "useCollisionMonitor": bool(v.get("useCollisionMonitor", False)),
        "nav2Status": nav2_status,
        "nav2StatusLabel": str(n2.get("label") or NAV2_STATUS_LABEL.get(nav2_status) or ""),
        "nav2Detail": str(n2.get("detail") or "")[:160],
        "nav2Ts": int(n2.get("ts") or 0),
        # 布尔仍保留给旧前端；权威以 nav2Status 为准
        "nav2Running": bool(nav2_up),
        "nav2": bool(nav2_up),
        "mappingStatus": mapping_status,
        "mappingStatusLabel": str(mp.get("label") or MAPPING_STATUS_LABEL.get(mapping_status) or ""),
        "mappingDetail": str(mp.get("detail") or "")[:160],
        "mappingDir": str(mp.get("dir") or ""),
        "mappingTs": int(mp.get("ts") or 0),
        # 布尔兼容旧前端；权威以 mappingStatus 为准
        "mappingRunning": bool(mapping_up),
        "stateTs": int(st.get("updatedAt") or 0),
    }


def set_nav2_status(status, detail="", map_id="", map_dir="", extra=None):
    """写入 Nav2 启停态。status=stopped|starting|running|stopping|failed。

    状态变化时触发监听器（Agent 立刻 MQTT 上行），不等 health 周期。
    """
    status = str(status or NAV2_STOPPED).strip().lower()
    if status not in NAV2_STATUS_LABEL:
        return False, "bad_nav2_status"
    changed = False
    label = NAV2_STATUS_LABEL[status]
    detail_s = str(detail or "")[:240]
    with _lock:
        st = load_state()
        n2 = st.get("nav2") if isinstance(st.get("nav2"), dict) else {}
        merged = _default_state()["nav2"]
        merged.update(n2)
        prev = str(merged.get("status") or "")
        merged["status"] = status
        merged["label"] = label
        merged["detail"] = detail_s
        merged["ts"] = int(time.time() * 1000)
        if map_id is not None and str(map_id).strip() != "":
            merged["mapId"] = str(map_id).strip()
        if map_dir is not None and str(map_dir).strip() != "":
            merged["mapDir"] = str(map_dir).strip()
        if isinstance(extra, dict):
            for k in ("mapId", "mapDir", "detail"):
                if extra.get(k) is not None:
                    merged[k] = str(extra.get(k) or "")[:240]
        st["nav2"] = merged
        # 与粗粒度 mode 对齐：running→NAV；stopped 且非任务/建图→IDLE
        if status == NAV2_RUNNING and str(st.get("mode") or "") not in (MODE_MISSION, MODE_MAPPING):
            st["mode"] = MODE_NAV
        if status == NAV2_STOPPED and str(st.get("mode") or "") == MODE_NAV:
            if not bool((st.get("mission") or {}).get("busy")):
                st["mode"] = MODE_IDLE
        save_state(st)
        changed = prev != status
    # 锁外通知，避免监听器里再调 onboard_state 死锁
    if changed:
        _notify_nav2_status(status, label, detail_s)
    return True, load_state()


def get_nav2_status():
    """返回 (status, label, detail)。"""
    n2 = (load_state().get("nav2") or {})
    status = str(n2.get("status") or NAV2_STOPPED)
    if status not in NAV2_STATUS_LABEL:
        status = NAV2_STOPPED
    return status, str(n2.get("label") or NAV2_STATUS_LABEL[status]), str(n2.get("detail") or "")


def set_mapping_status(status, detail="", dir_name="", display_name="", extra=None):
    """写入建图会话态。status=stopped|starting|running|stopping|saving|failed。"""
    status = str(status or MAPPING_STOPPED).strip().lower()
    if status not in MAPPING_STATUS_LABEL:
        return False, "bad_mapping_status"
    changed = False
    label = MAPPING_STATUS_LABEL[status]
    detail_s = str(detail or "")[:240]
    with _lock:
        st = load_state()
        mp = st.get("mapping") if isinstance(st.get("mapping"), dict) else {}
        merged = _default_state()["mapping"]
        merged.update(mp)
        prev = str(merged.get("status") or "")
        merged["status"] = status
        merged["label"] = label
        merged["detail"] = detail_s
        merged["ts"] = int(time.time() * 1000)
        if dir_name is not None and str(dir_name).strip() != "":
            merged["dir"] = str(dir_name).strip()[:128]
        if display_name is not None and str(display_name).strip() != "":
            merged["displayName"] = str(display_name).strip()[:128]
        if isinstance(extra, dict):
            for k in ("dir", "displayName", "detail"):
                if extra.get(k) is not None:
                    merged[k] = str(extra.get(k) or "")[:240]
        st["mapping"] = merged
        if status in (MAPPING_RUNNING, MAPPING_STARTING, MAPPING_SAVING):
            st["mode"] = MODE_MAPPING
        # failed/stopped 都须离开 MAPPING，否则 busy_reason 永久拒启
        if status in (MAPPING_STOPPED, MAPPING_FAILED) and str(st.get("mode") or "") == MODE_MAPPING:
            if not bool((st.get("mission") or {}).get("busy")):
                st["mode"] = MODE_IDLE
        save_state(st)
        changed = prev != status
    if changed:
        _notify_mapping_status(status, label, detail_s)
    return True, load_state()


def get_mapping_status():
    """返回 (status, label, detail)。"""
    mp = (load_state().get("mapping") or {})
    status = str(mp.get("status") or MAPPING_STOPPED)
    if status not in MAPPING_STATUS_LABEL:
        status = MAPPING_STOPPED
    return status, str(mp.get("label") or MAPPING_STATUS_LABEL[status]), str(mp.get("detail") or "")


def busy_reason(st=None):
    """人类可读拒启原因；空闲返回 None。"""
    st = st or load_state()
    mode = str(st.get("mode") or MODE_IDLE)
    m = st.get("mission") or {}
    if bool(m.get("busy")) or mode == MODE_MISSION:
        name = str(m.get("taskName") or "").strip() or "当前任务"
        phase = str(m.get("phase") or PHASE_RUNNING)
        if phase == PHASE_RETURNING:
            return "机器人正在返航（%s），请稍后再启动" % name
        return "机器人正在执行「%s」，请勿重复启动" % name
    if mode == MODE_MAPPING:
        return "机器人正在建图，请先停止建图"
    return None


def claim_mission(payload, force=False):
    """占用任务槽。成功 (True, state)；冲突 (False, reason)。"""
    payload = payload if isinstance(payload, dict) else {}
    with _lock:
        st = load_state()
        reason = busy_reason(st)
        run_id = str(payload.get("runId") or "").strip()
        cur = st.get("mission") or {}
        same = run_id and run_id == str(cur.get("runId") or "")
        if reason and not force and not same:
            return False, reason
        wps = payload.get("waypoints")
        if not isinstance(wps, list):
            wps = []
        # 只留坐标摘要，防文件过大
        slim = []
        for w in wps[:50]:
            if not isinstance(w, dict):
                continue
            slim.append({
                "x": float(w.get("x") or 0.0),
                "y": float(w.get("y") or 0.0),
                "theta": float(w.get("theta") or 0.0),
                "name": str(w.get("name") or "")[:64],
            })
        st["mode"] = MODE_MISSION
        st["mission"] = {
            "busy": True,
            "phase": str(payload.get("phase") or PHASE_RUNNING),
            "runId": run_id,
            "missionId": str(payload.get("missionId") or "").strip(),
            "taskName": str(payload.get("taskName") or "").strip()[:128],
            "mapId": str(payload.get("mapId") or "").strip(),
            "waypointCount": int(payload.get("waypointCount") or len(slim) or 0),
            "waypoints": slim,
            "ts": int(time.time() * 1000),
        }
        if payload.get("home") and isinstance(payload.get("home"), dict):
            _apply_home_unlocked(st, payload.get("home"))
        if payload.get("velChain") and isinstance(payload.get("velChain"), dict):
            _apply_vel_unlocked(st, payload.get("velChain"))
        save_state(st)
        return True, st


def update_mission_phase(phase, extra=None):
    """更新 phase（running/returning）；未占位则忽略。可附带航点摘要/泊位。"""
    phase = str(phase or "").strip() or PHASE_RUNNING
    with _lock:
        st = load_state()
        m = st.get("mission") or {}
        if not bool(m.get("busy")) and str(st.get("mode") or "") != MODE_MISSION:
            return False, "not_busy"
        m["phase"] = phase
        m["ts"] = int(time.time() * 1000)
        if isinstance(extra, dict):
            for k in ("taskName", "mapId", "runId", "missionId"):
                if extra.get(k) is not None:
                    m[k] = str(extra.get(k) or "")
            wps = extra.get("waypoints")
            if isinstance(wps, list):
                slim = []
                for w in wps[:50]:
                    if not isinstance(w, dict):
                        continue
                    slim.append({
                        "x": float(w.get("x") or 0.0),
                        "y": float(w.get("y") or 0.0),
                        "theta": float(w.get("theta") or 0.0),
                        "name": str(w.get("name") or "")[:64],
                    })
                m["waypoints"] = slim
                m["waypointCount"] = int(extra.get("waypointCount") or len(slim) or 0)
            if extra.get("home") and isinstance(extra.get("home"), dict):
                _apply_home_unlocked(st, extra.get("home"))
            if extra.get("velChain") and isinstance(extra.get("velChain"), dict):
                _apply_vel_unlocked(st, extra.get("velChain"))
        st["mission"] = m
        st["mode"] = MODE_MISSION
        st["mission"]["busy"] = True
        save_state(st)
        return True, st


def release_mission(keep_mode=None):
    """清任务占位。keep_mode 为 NAV/IDLE/None（自动：nav 进程在则 NAV）。"""
    with _lock:
        st = load_state()
        st["mission"] = {
            "busy": False,
            "phase": PHASE_IDLE,
            "runId": "",
            "missionId": "",
            "taskName": "",
            "mapId": str((st.get("mission") or {}).get("mapId") or ""),
            "waypointCount": 0,
            "waypoints": [],
            "ts": int(time.time() * 1000),
        }
        if keep_mode in (MODE_IDLE, MODE_NAV, MODE_MAPPING):
            st["mode"] = keep_mode
        elif str(st.get("mode") or "") == MODE_MISSION:
            st["mode"] = MODE_NAV
        save_state(st)
        return True, st


def try_set_mode(mode, allow_from_mission=False):
    """设模式。任务忙时默认拒绝（建图/开导航互斥）。"""
    mode = str(mode or MODE_IDLE).strip().upper()
    if mode not in (MODE_IDLE, MODE_MAPPING, MODE_NAV, MODE_MISSION):
        return False, "bad_mode"
    with _lock:
        st = load_state()
        reason = busy_reason(st)
        if reason and mode != MODE_MISSION and not allow_from_mission:
            # 允许 MISSION→同任务内部；建图/导航被任务挡住
            if mode in (MODE_MAPPING, MODE_NAV, MODE_IDLE):
                return False, reason
        st["mode"] = mode
        if mode != MODE_MISSION:
            # 非任务模式时若仍标 busy 则清掉（异常恢复）
            m = st.get("mission") or {}
            if mode == MODE_IDLE and bool(m.get("busy")) and not allow_from_mission:
                pass
        save_state(st)
        return True, st


def set_home(home):
    with _lock:
        st = load_state()
        _apply_home_unlocked(st, home or {})
        save_state(st)
        return True, st


def set_vel_chain(vel):
    with _lock:
        st = load_state()
        _apply_vel_unlocked(st, vel or {})
        save_state(st)
        return True, st


def _apply_home_unlocked(st, home):
    h = st.get("home") if isinstance(st.get("home"), dict) else {}
    base = _default_state()["home"]
    base.update(h)
    if home.get("mapId") is not None:
        base["mapId"] = str(home.get("mapId") or "")
    for k in ("x", "y", "theta"):
        if home.get(k) is not None:
            try:
                base[k] = float(home.get(k))
            except Exception:
                pass
    base["ts"] = int(time.time() * 1000)
    st["home"] = base


def _apply_vel_unlocked(st, vel):
    v = st.get("velChain") if isinstance(st.get("velChain"), dict) else {}
    base = _default_state()["velChain"]
    base.update(v)
    if "preferCmdVelNavRelay" in vel:
        base["preferCmdVelNavRelay"] = bool(vel.get("preferCmdVelNavRelay"))
    if "useCollisionMonitor" in vel:
        base["useCollisionMonitor"] = bool(vel.get("useCollisionMonitor"))
    base["ts"] = int(time.time() * 1000)
    st["velChain"] = base
