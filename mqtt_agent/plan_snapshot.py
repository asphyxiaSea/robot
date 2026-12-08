# -*- coding: utf-8 -*-
"""边缘任务计划快照：startCruise 整段计划落盘，Agent 重启后续跑或标中断。

落盘：/tmp/xdzs_mission_plan.json（可用 XDZS_MISSION_PLAN 覆盖）。
与 onboard_state 分工：state 管 busy/phase 摘要；本文件管完整 waypoints + 游标。
"""
from __future__ import print_function

import json
import os
import threading
import time

PLAN_PATH = os.environ.get("XDZS_MISSION_PLAN", "/tmp/xdzs_mission_plan.json")

# 进行中（重启后需处理）
ACTIVE_STATUSES = frozenset(
    ("running", "paused", "need_action", "returning", "resuming")
)
# 终态（可保留供诊断，不再自动续跑）
TERMINAL_STATUSES = frozenset(("done", "failed", "interrupted", "aborted"))

_lock = threading.RLock()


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


def _normalize_waypoints(waypoints):
    """保留执行所需字段（含 waitAction/pauseMs），限制条数。"""
    out = []
    if not isinstance(waypoints, list):
        return out
    for w in waypoints[:80]:
        if not isinstance(w, dict):
            continue
        item = {
            "x": float(w.get("x") or 0.0),
            "y": float(w.get("y") or 0.0),
            "theta": float(w.get("theta") or 0.0),
            "name": str(w.get("name") or "")[:64],
        }
        if w.get("waitAction") is not None:
            item["waitAction"] = w.get("waitAction") in (True, 1, "1", "true", "TRUE", "yes")
        pause = w.get("pauseMs")
        if pause is None:
            pause = w.get("pauseDuration")
        if pause is not None:
            try:
                item["pauseMs"] = int(pause)
            except Exception:
                pass
        # 动作仅留类型名摘要（完整 Action 仍靠平台；超时可跳过）
        acts = w.get("actions")
        if isinstance(acts, list) and acts:
            names = []
            for a in acts[:12]:
                if isinstance(a, dict):
                    names.append(str(a.get("type") or a.get("action") or "")[:32])
                else:
                    names.append(str(a)[:32])
            item["actionTypes"] = [n for n in names if n]
            item["waitAction"] = True
        out.append(item)
    return out


def build_plan_from_payload(payload, request_id=""):
    """从 startCruise payload 构造快照对象（未写盘）。"""
    payload = payload if isinstance(payload, dict) else {}
    home = payload.get("home") if isinstance(payload.get("home"), dict) else None
    home_slim = None
    if home:
        home_slim = {
            "x": float(home.get("x") or 0.0),
            "y": float(home.get("y") or 0.0),
            "theta": float(home.get("theta") or 0.0),
            "mapId": str(home.get("mapId") or "")[:64],
        }
    now = int(time.time() * 1000)
    start_index = 0
    try:
        start_index = int(payload.get("startIndex") or 0)
    except Exception:
        start_index = 0
    return {
        "v": 1,
        "status": "running",
        "index": max(0, start_index),
        "requestId": str(request_id or payload.get("requestId") or "").strip(),
        "runId": str(payload.get("runId") or "").strip(),
        "missionId": str(payload.get("missionId") or "").strip(),
        "taskName": str(payload.get("taskName") or "").strip()[:128],
        "mapId": str(payload.get("mapId") or "").strip(),
        "waypoints": _normalize_waypoints(payload.get("waypoints")),
        "autoReturnHome": payload.get("autoReturnHome") in (True, 1, "1", "true", "TRUE", "yes"),
        "home": home_slim,
        "timeoutMsPerWp": int(payload.get("timeoutMsPerWp") or 1_800_000),
        "nearTol": float(payload.get("nearTol") if payload.get("nearTol") is not None else 0.30),
        "dockTol": float(payload.get("dockTol") if payload.get("dockTol") is not None else 0.10),
        "actionWaitTimeoutMs": int(payload.get("actionWaitTimeoutMs") or 120_000),
        "createdAt": now,
        "updatedAt": now,
        "detail": "",
    }


def save_plan(plan):
    """原子写完整计划。"""
    if not isinstance(plan, dict):
        return False
    with _lock:
        p = dict(plan)
        p["updatedAt"] = int(time.time() * 1000)
        try:
            _atomic_write(PLAN_PATH, p)
            return True
        except Exception as e:
            print("[plan_snapshot] save fail:", e)
            return False


def load_plan():
    """读盘；损坏或缺文件返回 None。"""
    with _lock:
        if not os.path.isfile(PLAN_PATH):
            return None
        try:
            with open(PLAN_PATH, "r") as f:
                raw = json.load(f)
            if not isinstance(raw, dict):
                return None
            return raw
        except Exception:
            return None


def clear_plan():
    """删除快照文件。"""
    with _lock:
        try:
            if os.path.isfile(PLAN_PATH):
                os.remove(PLAN_PATH)
            return True
        except Exception as e:
            print("[plan_snapshot] clear fail:", e)
            return False


def is_active(plan=None):
    plan = plan if plan is not None else load_plan()
    if not isinstance(plan, dict):
        return False
    return str(plan.get("status") or "") in ACTIVE_STATUSES


def update_progress(index=None, status=None, detail="", request_id=None):
    """更新游标/状态；无文件则 no-op。"""
    with _lock:
        plan = load_plan()
        if not isinstance(plan, dict):
            return False
        if index is not None:
            try:
                plan["index"] = max(0, int(index))
            except Exception:
                pass
        if status is not None and str(status).strip():
            plan["status"] = str(status).strip()
        if detail is not None:
            plan["detail"] = str(detail or "")[:240]
        if request_id is not None and str(request_id).strip():
            plan["requestId"] = str(request_id).strip()
        plan["updatedAt"] = int(time.time() * 1000)
        return save_plan(plan)


def mark_terminal(status, detail=""):
    """写终态并保留文件（便于平台重连读 health）；不删。"""
    status = str(status or "done").strip() or "done"
    if status not in TERMINAL_STATUSES:
        status = "done"
    return update_progress(status=status, detail=detail)


def snapshot_for_health(plan=None):
    """嵌入 health 的短字段。"""
    plan = plan if plan is not None else load_plan()
    if not isinstance(plan, dict):
        return {
            "planActive": False,
            "planStatus": "",
            "planIndex": -1,
            "planRunId": "",
            "planMissionId": "",
            "planWpCount": 0,
        }
    st = str(plan.get("status") or "")
    wps = plan.get("waypoints") if isinstance(plan.get("waypoints"), list) else []
    return {
        "planActive": st in ACTIVE_STATUSES,
        "planStatus": st,
        "planIndex": int(plan.get("index") if plan.get("index") is not None else -1),
        "planRunId": str(plan.get("runId") or ""),
        "planMissionId": str(plan.get("missionId") or ""),
        "planWpCount": len(wps),
        "planAutoReturn": bool(plan.get("autoReturnHome")),
        "planTs": int(plan.get("updatedAt") or 0),
        "planDetail": str(plan.get("detail") or "")[:120],
    }


def to_resume_payload(plan):
    """把快照还原为可喂给 _start_cruise 的 payload。"""
    if not isinstance(plan, dict):
        return None
    wps = plan.get("waypoints")
    if not isinstance(wps, list) or not wps:
        return None
    idx = 0
    try:
        idx = int(plan.get("index") or 0)
    except Exception:
        idx = 0
    # returning 阶段：航点已跑完，只续 dock
    st = str(plan.get("status") or "")
    if st == "returning":
        idx = len(wps)
    payload = {
        "waypoints": wps,
        "startIndex": max(0, min(idx, len(wps))),
        "timeoutMsPerWp": int(plan.get("timeoutMsPerWp") or 1_800_000),
        "nearTol": float(plan.get("nearTol") if plan.get("nearTol") is not None else 0.30),
        "dockTol": float(plan.get("dockTol") if plan.get("dockTol") is not None else 0.10),
        "actionWaitTimeoutMs": int(plan.get("actionWaitTimeoutMs") or 120_000),
        "autoReturnHome": bool(plan.get("autoReturnHome")),
        "home": plan.get("home") if isinstance(plan.get("home"), dict) else None,
        "runId": str(plan.get("runId") or ""),
        "missionId": str(plan.get("missionId") or ""),
        "taskName": str(plan.get("taskName") or ""),
        "mapId": str(plan.get("mapId") or ""),
        "resumeFromSnapshot": True,
    }
    return payload
