# -*- coding: utf-8 -*-
"""DYP-E09 八合一：经 SerialSession 读 0x0106×8，附实装角位 + 圆锥波束模型。

重要语义：
- 每路 mm = 探头波束**圆锥内最近回波**距离，不是沿某射线的距离；
- angle_deg = 安装光轴朝向（车头 0°、逆时针正），不是测角；
- 探头「检测角/降噪/量程」三档在探头侧说明书，**不在 E09 Modbus 映射**，
  现行用 config/环境假定，读回真实档位前 source=assumed。
"""
from __future__ import annotations

import os
import threading
import time
from typing import Any, Dict, List, Optional

from serial_session import SerialRegistry, SerialSessionError

# 实装确认：四角各 2 探头（CH 序）
# 1后右 2右后 | 3右前 4前右 | 5前左 6左前 | 7左后 8后左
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
REG_OUTPUT_MODE = 0x0202
REG_TIMEOUT = 0x0215
REG_WORK_MODE = 0x0216
REG_IFACE_MASK = 0x0228

# 探头说明书常见档（假定；非 E09 寄存器实测）
ANGLE_LEVEL_FULL_DEG = {1: 30, 2: 40, 3: 50, 4: 60}
RANGE_LEVEL_MAX_MM = {1: 500, 2: 1500, 3: 2500, 4: 3000}
RANGE_LEVEL_PROC_MS = {1: 150, 2: 200, 3: 250, 4: 300}


def default_beam_profile(cfg=None):
    """从 config.beam / 环境变量构造波束档案。"""
    b = dict(cfg or {})
    angle_lv = int(b.get("level_angle") or os.environ.get("E09_BEAM_ANGLE_LEVEL", "4"))
    noise_lv = int(b.get("level_noise") or os.environ.get("E09_BEAM_NOISE_LEVEL", "1"))
    range_lv = int(b.get("level_range") or os.environ.get("E09_BEAM_RANGE_LEVEL", "4"))
    angle_lv = max(1, min(4, angle_lv))
    noise_lv = max(1, min(5, noise_lv))
    range_lv = max(1, min(4, range_lv))
    full = float(
        b.get("full_deg")
        or os.environ.get("E09_BEAM_FULL_DEG")
        or ANGLE_LEVEL_FULL_DEG[angle_lv]
    )
    half = float(b.get("half_deg") or (full / 2.0))
    range_max = int(
        b.get("range_max_mm")
        or os.environ.get("E09_RANGE_MAX_MM")
        or RANGE_LEVEL_MAX_MM[range_lv]
    )
    return {
        "sensing_model": "cone",
        "source": str(b.get("source") or "assumed_default"),
        "note": str(
            b.get("note")
            or "探头检测角/降噪/量程不在 E09 Modbus；此为假定档，改 config.beam 或确认后改 source=configured"
        ),
        "level_angle": angle_lv,
        "level_noise": noise_lv,
        "level_range": range_lv,
        "full_deg": full,
        "half_deg": half,
        "range_max_mm": range_max,
        "response_proc_ms_est": int(
            b.get("response_proc_ms_est") or RANGE_LEVEL_PROC_MS[range_lv]
        ),
    }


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


def build_read(slave: int, reg: int, count: int = 1) -> bytes:
    return _append_crc(
        bytes(
            [
                slave & 0xFF,
                0x03,
                (reg >> 8) & 0xFF,
                reg & 0xFF,
                (count >> 8) & 0xFF,
                count & 0xFF,
            ]
        )
    )


def build_read_all(slave: int = 1) -> bytes:
    return build_read(slave, REG_DATA_START, CHANNEL_COUNT)


def expected_read_len(count: int = CHANNEL_COUNT) -> int:
    return 5 + count * 2


def parse_values(rx: bytes, slave: int = 1, count: int = CHANNEL_COUNT):
    """返回 (ok, crc_ok, values, error)。"""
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
    if len(vals) != count:
        return False, True, vals, "count_mismatch"
    return True, True, vals, None


def channels_from_values(vals, beam=None):
    # type: (Optional[List[int]], Optional[Dict[str, Any]]) -> List[Dict[str, Any]]
    half = float((beam or {}).get("half_deg") or 30.0)
    full = float((beam or {}).get("full_deg") or (half * 2.0))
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
                # 显式：角 = 光轴，不是测角
                "axis_deg": meta["angle_deg"],
                "beam_half_deg": half,
                "beam_full_deg": full,
                "sensing": "cone_nearest",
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
        beam_cfg=None,
        module_cfg_period_s: float = 10.0,
        on_transport_fail=None,
        fail_reresolve_after: int = 3,
    ):
        self.registry = registry
        self.port_name = port_name
        self.slave = slave
        self.poll_period = 1.0 / max(0.5, poll_hz)
        self.response_timeout = response_timeout
        self.beam = default_beam_profile(beam_cfg)
        self.module_cfg_period_s = max(3.0, float(module_cfg_period_s))
        # USB 口序漂移：连续传输失败后回调 hub 重扫（可为 None）
        self.on_transport_fail = on_transport_fail
        self.fail_reresolve_after = max(1, int(fail_reresolve_after))
        self._fail_streak = 0
        self._module_cfg = None  # type: Optional[Dict[str, Any]]
        self._module_cfg_mono = 0.0
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None  # type: Optional[threading.Thread]
        self._frame = self._empty_frame("not_started")

    def _empty_frame(self, error=None):
        # type: (Optional[str]) -> Dict[str, Any]
        cfg = None
        try:
            cfg = self.registry.get(self.port_name).cfg
        except Exception:  # noqa: BLE001
            pass
        return {
            "ok": False,
            "driver": "DYP-E09 Modbus-RTU",
            "layout": "corners_2x4",
            "sensing_model": "cone",
            "beam": dict(self.beam),
            "module_cfg": self._module_cfg,
            "port": cfg.path if cfg else "",
            "baud": cfg.baudrate if cfg else 9600,
            "slave": self.slave,
            "guess_port": cfg.path if cfg else "/dev/ttyACM0",
            "port_source": "",
            "tx_hex": "",
            "rx_hex": "",
            "crc_ok": False,
            "channels": channels_from_values(None, self.beam),
            "error": error,
            "note": "",
            "probe": "",
            "source": "sensor_hub",
            "ts": int(time.time()),
            "age_ms": None,
        }

    def _note_transport_result(self, ok: bool, reason: str = "") -> None:
        if ok:
            self._fail_streak = 0
            return
        self._fail_streak += 1
        if self._fail_streak < self.fail_reresolve_after:
            return
        cb = self.on_transport_fail
        if not callable(cb):
            return
        try:
            info = cb(reason or "transport_fail")
            if isinstance(info, dict) and info.get("path"):
                # 重绑后清零，给新口一轮机会
                self._fail_streak = 0
        except Exception:  # noqa: BLE001
            pass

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
        frame = self._do_read(force_module_cfg=True)
        with self._lock:
            self._frame = frame
        return self.snapshot()

    def _loop(self) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                frame = self._do_read(force_module_cfg=False)
                with self._lock:
                    self._frame = frame
            except Exception as exc:  # noqa: BLE001
                with self._lock:
                    self._frame = self._empty_frame(str(exc))
                    self._frame["_mono"] = time.monotonic()
            elapsed = time.monotonic() - t0
            self._stop.wait(max(0.05, self.poll_period - elapsed))

    def _transact_read(self, sess, reg, count=1):
        tx = build_read(self.slave, reg, count)
        expect = expected_read_len(count)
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
        ok, crc_ok, vals, err = parse_values(rx, self.slave, count)
        return ok, crc_ok, vals, err, tx, rx

    def _maybe_refresh_module_cfg(self, sess, force=False):
        now = time.monotonic()
        if (
            not force
            and self._module_cfg is not None
            and (now - self._module_cfg_mono) < self.module_cfg_period_s
        ):
            return
        out = {"ok": False, "error": None, "regs": {}}
        try:
            for name, reg in (
                ("output_mode", REG_OUTPUT_MODE),
                ("timeout_code", REG_TIMEOUT),
                ("work_mode", REG_WORK_MODE),
                ("iface_mask", REG_IFACE_MASK),
            ):
                ok, crc_ok, vals, err, _tx, _rx = self._transact_read(sess, reg, 1)
                if ok and vals:
                    out["regs"][name] = int(vals[0])
                else:
                    out["error"] = err or ("crc" if not crc_ok else "read_fail")
                    break
            if "work_mode" in out["regs"]:
                wm = out["regs"]["work_mode"]
                out["work_mode_name"] = {1: "mode1", 2: "mode2", 3: "mode3"}.get(
                    wm, "unknown"
                )
            if "timeout_code" in out["regs"]:
                out["timeout_ms"] = int(out["regs"]["timeout_code"]) * 10
            out["ok"] = "work_mode" in out["regs"] and not out.get("error")
        except Exception as exc:  # noqa: BLE001
            out["error"] = str(exc)
        self._module_cfg = out
        self._module_cfg_mono = now

    def _do_read(self, force_module_cfg=False):
        frame = self._empty_frame(None)
        frame["_mono"] = time.monotonic()
        tx = build_read_all(self.slave)
        frame["tx_hex"] = _hx(tx)
        try:
            sess = self.registry.ensure_open(self.port_name)
        except SerialSessionError as exc:
            frame["error"] = str(exc)
            frame["note"] = "串口未打开 · 将自动重扫 USB / 查供电·udev·dialout"
            frame["probe"] = "TX %s\nRX (none)\nCRC=False" % frame["tx_hex"]
            self._note_transport_result(False, "open_fail")
            return frame

        frame["port"] = sess.cfg.path
        frame["baud"] = sess.cfg.baudrate
        frame["guess_port"] = sess.cfg.path

        # 先偶尔读模组配置（与测距错开，避免抢帧）
        try:
            self._maybe_refresh_module_cfg(sess, force=force_module_cfg)
        except Exception:  # noqa: BLE001
            pass
        frame["module_cfg"] = self._module_cfg
        frame["beam"] = dict(self.beam)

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
            self._note_transport_result(False, "read_fail")
            return frame

        frame["rx_hex"] = _hx(rx) if rx else ""
        ok, crc_ok, vals, err = parse_values(rx, self.slave)
        frame["ok"] = ok
        frame["crc_ok"] = crc_ok
        frame["channels"] = channels_from_values(vals, self.beam)
        frame["error"] = err
        frame["probe"] = "TX %s\nRX %s\nCRC=%s" % (
            frame["tx_hex"],
            frame["rx_hex"] or "(empty)",
            crc_ok,
        )
        half = self.beam.get("half_deg")
        rmax = self.beam.get("range_max_mm")
        if ok:
            frame["note"] = (
                "圆锥最近距 · 半角≈%s° · 量程假定≤%smm · %s @ %s · 0x0106×8"
                % (half, rmax, sess.cfg.path, sess.cfg.baudrate)
            )
            self._note_transport_result(True)
        else:
            frame["note"] = (
                "无应答/CRC 失败，查供电与 A/B · 将自动重扫 · %s" % (err or "")
            ).strip()
            self._note_transport_result(False, err or "modbus_fail")
        return frame
