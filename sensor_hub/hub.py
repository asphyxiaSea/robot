# -*- coding: utf-8 -*-
"""sensor_hub 核心：注册串口、挂插件、对外快照。"""
from __future__ import annotations

import os
import time
from typing import Any, Dict, Optional

from plugins.e09 import E09Plugin
from serial_session import PortConfig, SerialRegistry


class SensorHub:
    """机载传感器常驻枢纽（当前：E09；预留 IMU）。"""

    def __init__(self, config=None):  # type: (Optional[Dict[str, Any]]) -> None
        cfg = config or {}
        self.started_at = time.time()
        self.registry = SerialRegistry()

        e09_cfg = cfg.get("e09") or {}
        e09_path = e09_cfg.get("port") or os.environ.get("E09_PORT", "/dev/ttyACM0")
        e09_baud = int(e09_cfg.get("baud") or os.environ.get("E09_BAUD", "9600"))
        e09_slave = int(e09_cfg.get("slave") or os.environ.get("E09_SLAVE", "1"))
        e09_hz = float(e09_cfg.get("poll_hz") or os.environ.get("E09_POLL_HZ", "5"))
        beam_cfg = cfg.get("beam") or e09_cfg.get("beam") or {}

        self.registry.register(
            PortConfig(
                name="e09",
                path=e09_path,
                baudrate=e09_baud,
                owner="e09",
            ),
            open_now=True,
        )
        self.e09 = E09Plugin(
            self.registry,
            port_name="e09",
            slave=e09_slave,
            poll_hz=e09_hz,
            beam_cfg=beam_cfg,
        )

    def start(self) -> None:
        self.e09.start()

    def stop(self) -> None:
        self.e09.stop()
        self.registry.close_all()

    def health(self) -> Dict[str, Any]:
        ports = [p.__dict__ for p in self.registry.list_states()]
        ultra = self.e09.snapshot()
        return {
            "ok": True,
            "service": "xdzs-sensor-hub",
            "uptime_s": int(time.time() - self.started_at),
            "ports": ports,
            "e09_ok": bool(ultra.get("ok")),
            "e09_age_ms": ultra.get("age_ms"),
            "ts": int(time.time()),
        }

    def ports(self) -> Dict[str, Any]:
        return {
            "ok": True,
            "ports": [p.__dict__ for p in self.registry.list_states()],
            "ts": int(time.time()),
        }

    def ultrasonic(self, force: bool = False) -> Dict[str, Any]:
        if force:
            return self.e09.read_once()
        return self.e09.snapshot()
