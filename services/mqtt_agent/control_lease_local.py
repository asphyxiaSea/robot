# -*- coding: utf-8 -*-
"""多端控制租约（机载权威）。

用途：识别下行信封中的 serviceId（from）；自动 claim；测试/线上同级只看先后（后到挤先到）。
前置：平台 mqtt.service-id 写入信封 from；Agent 订 cmd/*。
禁止：用 Redis/网关代替本模块；不做产>测优先级。

结果语义：
  granted   — 空闲或过期后首次获得
  renewed   — 持约方续租
  preempted — 挤掉原持约方（调用方须发 control.lost 并中止任务）
  rejected  — 无 from 且已有持约（兼容期拒盲令）
  bypass    — 急停等破租约放行（可顺带夺权）
"""
from __future__ import print_function

import os
import threading
import time


def _env_bool(name, default=True):
    v = os.environ.get(name)
    if v is None or str(v).strip() == "":
        return bool(default)
    return str(v).strip().lower() not in ("0", "false", "no", "off")


def extract_service_id(root, payload=None):
    """从信封取服务身份；优先 root.from。"""
    root = root if isinstance(root, dict) else {}
    payload = payload if isinstance(payload, dict) else {}
    for key in ("from", "serviceId", "service_id"):
        v = root.get(key)
        if v is not None and str(v).strip():
            return str(v).strip()
    for key in ("from", "serviceId", "service_id"):
        v = payload.get(key)
        if v is not None and str(v).strip():
            return str(v).strip()
    return ""


def is_bypass_action(rel_cmd, action):
    """可不持约也执行（并可破租约夺权）的动作。"""
    act = str(action or "").strip()
    rel = str(rel_cmd or "").strip()
    if rel.endswith("cmd/control") or rel == "cmd/control":
        # query 不夺权；claim/release 走专用路径
        return act in ("queryControl", "query", "releaseControl", "release")
    if act in ("emergencyStop", "abortCruise"):
        return True
    return False


def needs_lease(rel_cmd, action):
    """写通道是否需要租约（query 类除外）。"""
    act = str(action or "").strip()
    rel = str(rel_cmd or "")
    if act in (
        "queryVersion",
        "query",
        "queryControl",
        "listMaps",
        "getLiveScan",
        "getMapPreviewMode",
        "getProximityParams",
        "getVoiceAudioParams",
        "getOdomCalib",
        "getLiftStatus",
        "listVisualModels",
        "listCameras",
    ):
        return False
    if "cmd/control" in rel and act in ("queryControl", "query"):
        return False
    return True


class ControlLease(object):
    """进程内控制租约；权威在机载。"""

    def __init__(self, ttl_ms=None, enabled=None):
        if enabled is None:
            enabled = _env_bool("XDZS_CONTROL_LEASE", True)
        if ttl_ms is None:
            try:
                ttl_ms = int(os.environ.get("XDZS_CONTROL_LEASE_TTL_MS", "15000") or 15000)
            except Exception:
                ttl_ms = 15000
        self.enabled = bool(enabled)
        self.ttl_ms = max(1000, int(ttl_ms))
        self._lock = threading.Lock()
        self.active_peer = None
        self.until_mono = 0.0
        self.seq = 0
        self._pinned = False  # 任务/巡航期间钉住，防空闲 TTL 误放

    def snapshot(self):
        """供 health / queryControl。"""
        with self._lock:
            now = time.time()
            peer = self.active_peer
            alive = bool(peer) and (self._pinned or now < self.until_mono)
            if not alive:
                peer = None
            remain_ms = 0
            if alive and not self._pinned:
                remain_ms = max(0, int((self.until_mono - now) * 1000))
            return {
                "controlLeaseEnabled": bool(self.enabled),
                "activePeer": peer or "",
                "controlOwner": peer or "",
                "controlPinned": bool(self._pinned and peer),
                "controlRemainMs": int(remain_ms),
                "controlSeq": int(self.seq),
                "controlTtlMs": int(self.ttl_ms),
            }

    def snapshot_for_health(self):
        return self.snapshot()

    def _expired_unlocked(self, now=None):
        now = time.time() if now is None else now
        if not self.active_peer:
            return True
        if self._pinned:
            return False
        return now >= self.until_mono

    def current_peer(self):
        with self._lock:
            if self._expired_unlocked():
                self.active_peer = None
                self._pinned = False
                return None
            return self.active_peer

    def set_pinned(self, pinned):
        """巡航/闭环任务期间钉住租约；结束解除。"""
        with self._lock:
            self._pinned = bool(pinned)
            if self.active_peer and not self._pinned:
                self.until_mono = time.time() + (self.ttl_ms / 1000.0)

    def release(self, service_id=None):
        """持约方主动释放；service_id 空则强制清空。"""
        with self._lock:
            if service_id and self.active_peer and service_id != self.active_peer:
                return False, self.active_peer
            old = self.active_peer
            self.active_peer = None
            self._pinned = False
            self.until_mono = 0.0
            return True, old

    def ensure(self, service_id, bypass=False, pin=False, steal=False):
        """自动获取/续租/抢占。

        :param steal: bypass 时是否夺权（急停 True；abortCruise False，避免丢失方二次 abort 抢回）
        :return: (allowed: bool, info: dict)
        info.kind: granted|renewed|preempted|rejected|bypass|disabled|legacy
        info.preempted_from: 被挤掉的 serviceId（若有）
        """
        info = {
            "kind": "",
            "peer": "",
            "preempted_from": "",
            "msg": "",
        }
        if not self.enabled:
            info["kind"] = "disabled"
            info["peer"] = service_id or ""
            return True, info

        sid = (service_id or "").strip()
        now = time.time()

        with self._lock:
            if self._expired_unlocked(now):
                self.active_peer = None
                self._pinned = False

            old = self.active_peer

            # 急停/中止：一律放行；仅 steal 时夺权（emergencyStop）
            if bypass:
                if sid and steal:
                    preempted = old if old and old != sid else ""
                    self.active_peer = sid
                    self.seq += 1
                    self._pinned = bool(pin) if pin else False
                    self.until_mono = now + (self.ttl_ms / 1000.0)
                    info["kind"] = "bypass"
                    info["peer"] = sid
                    info["preempted_from"] = preempted
                    info["msg"] = "bypass_steal"
                    return True, info
                if sid and old == sid:
                    self.until_mono = now + (self.ttl_ms / 1000.0)
                info["kind"] = "bypass"
                info["peer"] = old or sid
                info["msg"] = "bypass_no_steal"
                return True, info

            # 无身份：兼容旧平台——仅当无人持约时放行
            if not sid:
                if not old:
                    info["kind"] = "legacy"
                    info["msg"] = "no_from_idle"
                    return True, info
                info["kind"] = "rejected"
                info["peer"] = old
                info["msg"] = "missing_from_owner=%s" % old
                return False, info

            # 持约续租
            if old == sid:
                self.until_mono = now + (self.ttl_ms / 1000.0)
                if pin:
                    self._pinned = True
                info["kind"] = "renewed"
                info["peer"] = sid
                return True, info

            # 空闲获取
            if not old:
                self.active_peer = sid
                self.seq += 1
                self._pinned = bool(pin)
                self.until_mono = now + (self.ttl_ms / 1000.0)
                info["kind"] = "granted"
                info["peer"] = sid
                return True, info

            # 同级先后：后到挤先到
            preempted = old
            self.active_peer = sid
            self.seq += 1
            self._pinned = bool(pin)
            self.until_mono = now + (self.ttl_ms / 1000.0)
            info["kind"] = "preempted"
            info["peer"] = sid
            info["preempted_from"] = preempted
            info["msg"] = "preempt %s -> %s" % (preempted, sid)
            return True, info
