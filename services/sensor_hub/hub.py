# -*- coding: utf-8 -*-
"""sensor_hub 核心：注册串口、挂插件、对外快照。"""
from __future__ import annotations

import os
import threading
import time
from typing import Any, Dict, Optional

from plugins.e09 import E09Plugin
from port_resolve import parse_vid_pid_list, resolve_e09_port
from serial_session import PortConfig, SerialRegistry


class SensorHub:
    """机载传感器常驻枢纽（当前：E09；预留 IMU）。"""

    def __init__(self, config=None):  # type: (Optional[Dict[str, Any]]) -> None
        cfg = config or {}
        self.started_at = time.time()
        self.registry = SerialRegistry()
        self._resolve_lock = threading.RLock()
        self._last_resolve = {}  # type: Dict[str, Any]
        self._last_resolve_mono = 0.0
        self._resolve_cooldown_s = float(
            os.environ.get("E09_RESOLVE_COOLDOWN_S", "8") or 8
        )

        e09_cfg = cfg.get("e09") or {}
        self._e09_cfg = dict(e09_cfg)
        prefer = e09_cfg.get("port") or os.environ.get("E09_PORT", "")
        # 默认自动识别：口序会漂；显式 E09_PORT_AUTO=0 / auto=false 可关
        auto_env = os.environ.get("E09_PORT_AUTO", "").strip().lower()
        if auto_env in ("0", "false", "no", "off"):
            auto = False
        elif auto_env in ("1", "true", "yes", "on"):
            auto = True
        else:
            auto = bool(e09_cfg.get("auto", True))
        baud = int(e09_cfg.get("baud") or os.environ.get("E09_BAUD", "9600"))
        slave = int(e09_cfg.get("slave") or os.environ.get("E09_SLAVE", "1"))
        e09_hz = float(e09_cfg.get("poll_hz") or os.environ.get("E09_POLL_HZ", "5"))
        beam_cfg = cfg.get("beam") or e09_cfg.get("beam") or {}
        allow_vp = parse_vid_pid_list(
            e09_cfg.get("vid_pid") or os.environ.get("E09_VID_PID")
        )
        exclude_names = e09_cfg.get("exclude_names") or None
        exclude_by_id = e09_cfg.get("exclude_by_id_substr") or None

        self._e09_baud = baud
        self._e09_slave = slave
        self._e09_auto = auto
        self._e09_prefer = str(prefer or "").strip()
        self._allow_vid_pid = allow_vp
        self._exclude_names = exclude_names
        self._exclude_by_id = exclude_by_id

        resolved = self._resolve(force_probe=True)
        e09_path = str(resolved.get("path") or prefer or "/dev/ttyACM0")

        self.registry.register(
            PortConfig(
                name="e09",
                path=e09_path,
                baudrate=baud,
                owner="e09",
            ),
            open_now=True,
        )
        self.e09 = E09Plugin(
            self.registry,
            port_name="e09",
            slave=slave,
            poll_hz=e09_hz,
            beam_cfg=beam_cfg,
            on_transport_fail=self.maybe_reresolve_e09,
        )

    def _resolve(self, force_probe=True):
        # type: (bool) -> Dict[str, Any]
        with self._resolve_lock:
            info = resolve_e09_port(
                prefer=self._e09_prefer or None,
                baud=self._e09_baud,
                slave=self._e09_slave,
                auto=self._e09_auto,
                probe=bool(force_probe),
                exclude_names=self._exclude_names,
                exclude_by_id_substr=self._exclude_by_id,
                allow_vid_pid=self._allow_vid_pid,
            )
            self._last_resolve = dict(info)
            self._last_resolve_mono = time.monotonic()
            return info

    def maybe_reresolve_e09(self, reason=""):
        # type: (str) -> Optional[Dict[str, Any]]
        """读失败 / 开失败时热重绑。冷却期内跳过，避免狂扫占口。"""
        if not self._e09_auto:
            return None
        now = time.monotonic()
        with self._resolve_lock:
            if (now - self._last_resolve_mono) < self._resolve_cooldown_s:
                return None
        info = self._resolve(force_probe=True)
        path = str(info.get("path") or "").strip()
        if not path:
            return info
        try:
            old = self.registry.get("e09").cfg.path
        except Exception:  # noqa: BLE001
            old = ""
        if path != old or not self.registry.get("e09").is_open:
            self.registry.rebind("e09", path, baudrate=self._e09_baud)
            info = dict(info)
            info["rebound_from"] = old
            info["rebound_reason"] = str(reason or "")[:80]
            with self._resolve_lock:
                self._last_resolve = dict(info)
        return info

    def start(self) -> None:
        self.e09.start()

    def stop(self) -> None:
        self.e09.stop()
        self.registry.close_all()

    def health(self) -> Dict[str, Any]:
        ports = [p.__dict__ for p in self.registry.list_states()]
        ultra = self.e09.snapshot()
        resolve = dict(self._last_resolve or {})
        # 精简 tried，避免 /health 过大
        tried = resolve.get("tried") or []
        if isinstance(tried, list) and len(tried) > 6:
            resolve = dict(resolve)
            resolve["tried"] = tried[:6]
            resolve["tried_truncated"] = True
        return {
            "ok": True,
            "service": "xdzs-sensor-hub",
            "uptime_s": int(time.time() - self.started_at),
            "ports": ports,
            "e09_ok": bool(ultra.get("ok")),
            "e09_age_ms": ultra.get("age_ms"),
            "e09_port": ultra.get("port") or (ports[0]["path"] if ports else ""),
            "e09_port_source": resolve.get("source"),
            "e09_resolve": resolve,
            "ts": int(time.time()),
        }

    def ports(self) -> Dict[str, Any]:
        resolve = dict(self._last_resolve or {})
        return {
            "ok": True,
            "ports": [p.__dict__ for p in self.registry.list_states()],
            "e09_resolve": resolve,
            "ts": int(time.time()),
        }

    def ultrasonic(self, force: bool = False) -> Dict[str, Any]:
        if force:
            frame = self.e09.read_once()
        else:
            frame = self.e09.snapshot()
        # 附带最近一次口位解析摘要，便于调试台
        resolve = self._last_resolve or {}
        frame = dict(frame)
        frame["port_source"] = resolve.get("source")
        frame["port_auto"] = bool(self._e09_auto)
        frame["port_resolve_ok"] = bool(resolve.get("ok"))
        return frame
