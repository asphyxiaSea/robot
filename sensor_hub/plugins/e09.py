# -*- coding: utf-8 -*-
"""DYP-E09 八合一：经 SerialSession 读 0x0106×8，附实装角位布局。"""
from __future__ import annotations

import threading
import time
from typing import Any, Dict, List, Optional

from serial_session import SerialRegistry, SerialSessionError

# 实装确认：四角各 2 探头（CH 序）
# 1后右 2右后 | 3右前 4前右 | 5前左 6左前 | 7左后 8后左
# 角向：车头=0°，逆时针为正
E09_LAYOUT = [
    {"ch": 1, "corner": "rr", "role": "forward", "label": "后右", "angle_deg": -160},
    {"ch": 2, "corner": "rr", "role": "side", "label": "右后", "angle_deg": -110},
    {"ch": 3, "corner": "fr", "role": "side", "label": "右前", "angle_deg": -70},
    {"ch": 4, "corner": "fr", "role": "forward", "label": "前右", "angle_deg": -20},
    {"ch": 5, "corner": "fl", "role": "forward", "label": "前左", "angle_deg": 20},
    {"ch": 6, "corner": "fl", "role": "side", "label": "左前", "angle_deg": 70},
    {"ch": 7, "corner": "rl", "role": "side", "label": "左后", "angle_deg": 110},
    {"ch": 8, "corner": "rl", "role": "forward", "label": "后左", "angle_deg": 160},
]

REG_DATA_START = 0x0106
CHANNEL_COUNT = 8


def _crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc


def _append_crc(payload: bytes) -> bytes:
    c = _crc16(payload)
    return payload + bytes((c & 0xFF, (c >> 8) & 0xFF))


def _check_crc(frame: bytes) -> bool:
    if len(frame) < 3:
        return False
    return _crc16(frame[:-2]) == (frame[-2] | (frame[-1] << 8))


def _hx(b: bytes) -> str:
    return " ".join("%02X" % x for x in b)


def build_read_all(slave: int = 1) -> bytes:
    start = REG_DATA_START
    count = CHANNEL_COUNT
    return _append_crc(
        bytes(
            [
                slave & 0xFF,
                0x03,
                (start >> 8) & 0xFF,
                start & 0xFF,
                (count >> 8) & 0xFF,
                count & 0xFF,
            ]
        )
    )


def expected_read_len() -> int:
    return 5 + CHANNEL_COUNT * 2  # 21


def parse_values(rx: bytes, slave: int = 1):
    """返回 (ok, crc_ok, values:list[int]|None, error)。"""
    if not rx:
        return False, False, None, "empty_rx"
    if len(rx) < 5:
        return False, False, None, "short_rx"
    crc_ok = _check_crc(rx)
    if rx[0] != (slave & 0xFF):
        return False, crc_ok, None, "slave_mismatch"
    if rx[1] != 0x03:
        return False, crc_ok, None, "fc_mismatch"
    if not crc_ok:
        return False, False, None, "crc_fail"
    n = rx[2]
    data = rx[3 : 3 + n]
    vals = []
    for j in range(0, len(data), 2):
        if j + 1 < len(data):
            vals.append((data[j] << 8) | data[j + 1])
    if len(vals) != CHANNEL_COUNT:
        return False, True, vals, "count_mismatch"
    return True, True, vals, None


def channels_from_values(vals: Optional[List[int]]) -> List[Dict[str, Any]]:
    channels = []
    for i, meta in enumerate(E09_LAYOUT):
        v = vals[i] if vals is not None and i < len(vals) else None
        mm = None if v is None or v == 0xFFFF else int(v)
        item = dict(meta)
        item.update(
            {
                "raw": v,
                "mm": mm,
                "m": None if mm is None else round(mm / 1000.0, 3),
                "ok": mm is not None,
            }
        )
        channels.append(item)
    return channels


class E09Plugin:
    """常驻轮询 E09，缓存最近一帧供 API 瞬时返回。"""

    def __init__(
        self,
        registry: SerialRegistry,
        port_name: str = "e09",
        slave: int = 1,
        poll_hz: float = 5.0,
        response_timeout: float = 0.5,
    ):
        self.registry = registry
        self.port_name = port_name
        self.slave = slave
        self.poll_period = 1.0 / max(0.5, poll_hz)
        self.response_timeout = response_timeout
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None  # type: Optional[threading.Thread]
        self._frame = self._empty_frame("not_started")

    def _empty_frame(self, error: Optional[str] = None) -> Dict[str, Any]:
        cfg = None
        try:
            cfg = self.registry.get(self.port_name).cfg
        except Exception:  # noqa: BLE001
            pass
        return {
            "ok": False,
            "driver": "DYP-E09 Modbus-RTU",
            "layout": "corners_2x4",
            "port": cfg.path if cfg else "",
            "baud": cfg.baudrate if cfg else 9600,
            "slave": self.slave,
            "guess_port": cfg.path if cfg else "/dev/ttyACM0",
            "tx_hex": "",
            "rx_hex": "",
            "crc_ok": False,
            "channels": channels_from_values(None),
            "error": error,
            "note": "",
            "probe": "",
            "source": "sensor_hub",
            "ts": int(time.time()),
            "age_ms": None,
        }

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._loop, name="e09-poll", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            out = dict(self._frame)
            ts = out.get("_mono")
            if ts is not None:
                out["age_ms"] = int((time.monotonic() - ts) * 1000)
            out.pop("_mono", None)
            return out

    def read_once(self) -> Dict[str, Any]:
        """同步读一帧并刷新缓存（调试「读一帧」用）。"""
        frame = self._do_read()
        with self._lock:
            self._frame = frame
        return self.snapshot()

    def _loop(self) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                frame = self._do_read()
                with self._lock:
                    self._frame = frame
            except Exception as exc:  # noqa: BLE001
                with self._lock:
                    self._frame = self._empty_frame(str(exc))
                    self._frame["_mono"] = time.monotonic()
            elapsed = time.monotonic() - t0
            self._stop.wait(max(0.05, self.poll_period - elapsed))

    def _do_read(self) -> Dict[str, Any]:
        frame = self._empty_frame(None)
        frame["_mono"] = time.monotonic()
        tx = build_read_all(self.slave)
        frame["tx_hex"] = _hx(tx)
        expect = expected_read_len()
        try:
            sess = self.registry.ensure_open(self.port_name)
        except SerialSessionError as exc:
            frame["error"] = str(exc)
            frame["note"] = "串口未打开 · 查供电 / udev / dialout"
            frame["probe"] = "TX %s\nRX (none)\nCRC=False" % frame["tx_hex"]
            return frame

        frame["port"] = sess.cfg.path
        frame["baud"] = sess.cfg.baudrate
        frame["guess_port"] = sess.cfg.path
        rx = b""
        try:
            sess.flush_input()
            sess.write(tx)

            def _done(buf):
                if len(buf) < 5:
                    return False
                if buf[1] != 0x03:
                    return len(buf) >= 5
                need = 3 + buf[2] + 2
                return len(buf) >= need

            rx = sess.read_until(_done, self.response_timeout)
        except SerialSessionError as exc:
            frame["error"] = str(exc)
            frame["rx_hex"] = _hx(rx) if rx else ""
            frame["probe"] = "TX %s\nRX %s\nCRC=False" % (
                frame["tx_hex"],
                frame["rx_hex"] or "(empty)",
            )
            frame["note"] = "读失败 · %s" % exc
            return frame

        frame["rx_hex"] = _hx(rx) if rx else ""
        ok, crc_ok, vals, err = parse_values(rx, self.slave)
        frame["ok"] = ok
        frame["crc_ok"] = crc_ok
        frame["channels"] = channels_from_values(vals)
        frame["error"] = err
        frame["probe"] = "TX %s\nRX %s\nCRC=%s" % (
            frame["tx_hex"],
            frame["rx_hex"] or "(empty)",
            crc_ok,
        )
        if ok:
            frame["note"] = (
                "八合一模组 · %s @ %s · 寄存器 0x0106×8 · hub 缓存"
                % (sess.cfg.path, sess.cfg.baudrate)
            )
        else:
            frame["note"] = (
                "无应答/CRC 失败，查供电与 A/B · %s" % (err or "")
            ).strip()
        return frame
