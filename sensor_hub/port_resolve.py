# -*- coding: utf-8 -*-
"""E09 USB 串口解析：口序漂移时按软链 / by-id / VID·PID + Modbus 探测自动选口。

优先级（高→低）：
1. 显式配置/环境（存在且可开；auto 模式下探测失败则继续找）
2. `/dev/ttyE09`（udev 软链）
3. `/dev/serial/by-id` 命中 CH340（1a86:7523）等白名单
4. 枚举 `ttyACM*` / `ttyUSB*`，排除雷达/IMU 保留口后 Modbus 探测

不做全总线「万能自适应」：只认 E09 期望协议（9600 默认读 0x0106×1 探活）。
"""
from __future__ import annotations

import glob
import os
import re
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

# CH340（常见 USB-RS485）；可配置追加。勿默认放 CP210x（雷达/部分 IMU）
DEFAULT_VID_PID = (
    ("1a86", "7523"),  # QinHeng CH340
    ("1a86", "5523"),  # QinHeng 变体
)

# 绝对不要抢的口（软链 basename）
DEFAULT_EXCLUDE_NAMES = ("ydlidar",)
DEFAULT_EXCLUDE_BY_ID_SUBSTR = (
    "IG2CAN",
    "IG2",
    "ydlidar",
    "YDLidar",
    "CP2102",  # 微雪雷达常见；E09 用 CH340
)

# 探测：读 1 个测距寄存器即可确认从机应答（比读满 8 路更快）
_REG_PROBE = 0x0106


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


def build_probe_request(slave: int = 1) -> bytes:
    """Modbus 读保持寄存器 0x0106×1。"""
    return _append_crc(
        bytes(
            [
                slave & 0xFF,
                0x03,
                (_REG_PROBE >> 8) & 0xFF,
                _REG_PROBE & 0xFF,
                0x00,
                0x01,
            ]
        )
    )


def parse_probe_response(rx: bytes, slave: int = 1) -> bool:
    if not rx or len(rx) < 7:
        return False
    if rx[0] != (slave & 0xFF) or rx[1] != 0x03:
        return False
    if not _check_crc(rx):
        return False
    return True


def _realpath(path: str) -> str:
    try:
        return os.path.realpath(path)
    except Exception:  # noqa: BLE001
        return path


def _exists(path: str) -> bool:
    try:
        return bool(path) and os.path.exists(path)
    except Exception:  # noqa: BLE001
        return False


def _read_sysfs_id(tty_dev: str) -> Tuple[str, str]:
    """从 sysfs 读 tty 对应 USB idVendor/idProduct；失败返回 ('','')."""
    base = os.path.basename(tty_dev)
    # /sys/class/tty/ttyACM0/device → …/usb…/
    sys_tty = "/sys/class/tty/%s/device" % base
    try:
        cur = os.path.realpath(sys_tty)
    except Exception:  # noqa: BLE001
        return "", ""
    for _ in range(8):
        vid_p = os.path.join(cur, "idVendor")
        pid_p = os.path.join(cur, "idProduct")
        if os.path.isfile(vid_p) and os.path.isfile(pid_p):
            try:
                with open(vid_p, "r", encoding="utf-8") as f:
                    vid = f.read().strip().lower()
                with open(pid_p, "r", encoding="utf-8") as f:
                    pid = f.read().strip().lower()
                return vid, pid
            except Exception:  # noqa: BLE001
                return "", ""
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return "", ""


def _by_id_links() -> List[Tuple[str, str]]:
    """返回 [(by_id路径, 解析后真实路径), ...]。"""
    out = []
    for link in sorted(glob.glob("/dev/serial/by-id/*")):
        out.append((link, _realpath(link)))
    return out


def _is_excluded_path(
    path: str,
    exclude_names: Sequence[str],
    exclude_by_id_substr: Sequence[str],
) -> bool:
    if not path:
        return True
    base = os.path.basename(path)
    real = _realpath(path)
    real_base = os.path.basename(real)
    for name in exclude_names:
        n = str(name or "").strip()
        if not n:
            continue
        if base == n or real_base == n:
            return True
        if path.endswith("/" + n) or real.endswith("/" + n):
            return True
    # ydlidar 软链目标
    if _exists("/dev/ydlidar"):
        yd = _realpath("/dev/ydlidar")
        if real == yd or path == yd:
            return True
    # by-id 名线索
    for link, target in _by_id_links():
        if target != real and link != path:
            continue
        low = link.lower()
        for sub in exclude_by_id_substr:
            if sub and sub.lower() in low:
                return True
    return False


def _vid_pid_match(
    path: str,
    allow_vid_pid: Sequence[Tuple[str, str]],
) -> bool:
    vid, pid = _read_sysfs_id(path)
    if not vid or not pid:
        return False
    for a, b in allow_vid_pid:
        if vid == str(a).lower() and pid == str(b).lower():
            return True
    return False


def list_candidate_paths(
    prefer: Optional[str] = None,
    exclude_names: Optional[Sequence[str]] = None,
    exclude_by_id_substr: Optional[Sequence[str]] = None,
    allow_vid_pid: Optional[Sequence[Tuple[str, str]]] = None,
) -> List[Dict[str, Any]]:
    """枚举候选口（不去重探测，仅列路径与来源线索）。"""
    exclude_names = tuple(exclude_names or DEFAULT_EXCLUDE_NAMES)
    exclude_by_id_substr = tuple(exclude_by_id_substr or DEFAULT_EXCLUDE_BY_ID_SUBSTR)
    allow_vid_pid = tuple(allow_vid_pid or DEFAULT_VID_PID)

    ordered: List[Dict[str, Any]] = []
    seen_real = set()

    def _add(path: str, source: str, score: int, skip_exclude: bool = False) -> None:
        if not path or not _exists(path):
            return
        if (not skip_exclude) and _is_excluded_path(
            path, exclude_names, exclude_by_id_substr
        ):
            return
        real = _realpath(path)
        if real in seen_real:
            return
        seen_real.add(real)
        vid, pid = _read_sysfs_id(real if _exists(real) else path)
        ordered.append(
            {
                "path": path,
                "real": real,
                "source": source,
                "score": score,
                "idVendor": vid,
                "idProduct": pid,
                "vidPidMatch": bool(vid and pid and _vid_pid_match(path, allow_vid_pid)),
            }
        )

    # 配置口 / udev 软链：即使误入排除表也保留（运维显式意图）
    if prefer:
        _add(prefer, "config", 100, skip_exclude=True)
    if _exists("/dev/ttyE09"):
        _add("/dev/ttyE09", "symlink_ttyE09", 90, skip_exclude=True)

    for link, target in _by_id_links():
        low = os.path.basename(link).lower()
        if any(s.lower() in low for s in exclude_by_id_substr if s):
            continue
        score = 70
        if "ch340" in low or "1a86" in low or "usb_serial" in low or "usb-serial" in low:
            score = 80
        if _vid_pid_match(target, allow_vid_pid):
            score = max(score, 85)
        _add(link, "by-id", score)

    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        for path in sorted(glob.glob(pattern)):
            score = 40
            if _vid_pid_match(path, allow_vid_pid):
                score = 75
            _add(path, "enumerate", score)

    ordered.sort(key=lambda x: (-int(x["score"]), str(x["path"])))
    return ordered


def probe_e09_port(
    path: str,
    baud: int = 9600,
    slave: int = 1,
    timeout_s: float = 0.35,
) -> Dict[str, Any]:
    """对单口做短事务探测；返回 {ok, error, ...}。"""
    out = {"ok": False, "path": path, "error": "", "baud": int(baud), "slave": int(slave)}
    if not _exists(path):
        out["error"] = "not_found"
        return out
    try:
        import serial  # type: ignore
    except ModuleNotFoundError:
        out["error"] = "pyserial_missing"
        return out
    ser = None
    try:
        ser = serial.Serial(
            port=path,
            baudrate=int(baud),
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.05,
            write_timeout=0.2,
        )
        try:
            ser.reset_input_buffer()
        except Exception:  # noqa: BLE001
            pass
        tx = build_probe_request(slave)
        ser.write(tx)
        ser.flush()
        deadline = time.monotonic() + max(0.08, float(timeout_s))
        buf = bytearray()
        while time.monotonic() < deadline:
            n = getattr(ser, "in_waiting", 0) or 0
            if n:
                chunk = ser.read(n)
                if chunk:
                    buf.extend(chunk)
                    if len(buf) >= 7 and parse_probe_response(bytes(buf), slave):
                        out["ok"] = True
                        out["rx_len"] = len(buf)
                        return out
                    # 异常功能码短帧
                    if len(buf) >= 5 and buf[1] != 0x03:
                        break
            else:
                time.sleep(0.01)
        out["error"] = "no_modbus_reply"
        out["rx_len"] = len(buf)
        return out
    except Exception as exc:  # noqa: BLE001
        out["error"] = str(exc)[:120]
        return out
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:  # noqa: BLE001
                pass


def resolve_e09_port(
    prefer: Optional[str] = None,
    baud: int = 9600,
    slave: int = 1,
    auto: bool = True,
    probe: bool = True,
    exclude_names: Optional[Sequence[str]] = None,
    exclude_by_id_substr: Optional[Sequence[str]] = None,
    allow_vid_pid: Optional[Sequence[Tuple[str, str]]] = None,
) -> Dict[str, Any]:
    """解析 E09 应用口。

    - auto=False：只用 prefer（缺省 /dev/ttyACM0），不扫不探
    - auto=True：按优先级探测；prefer 仍最优先尝试
    """
    prefer_s = (prefer or "").strip()
    if prefer_s.lower() in ("auto", "scan", "*"):
        prefer_s = ""
        auto = True

    result = {
        "ok": False,
        "path": prefer_s or "/dev/ttyACM0",
        "source": "fallback",
        "auto": bool(auto),
        "probed": bool(probe),
        "candidates": [],
        "tried": [],
        "error": "",
    }

    if not auto:
        path = prefer_s or "/dev/ttyACM0"
        result["path"] = path
        result["source"] = "config" if prefer_s else "default"
        if probe:
            pr = probe_e09_port(path, baud=baud, slave=slave)
            result["tried"].append(pr)
            result["ok"] = bool(pr.get("ok"))
            if not result["ok"]:
                result["error"] = str(pr.get("error") or "probe_fail")
        else:
            result["ok"] = _exists(path)
            if not result["ok"]:
                result["error"] = "not_found"
        return result

    cands = list_candidate_paths(
        prefer=prefer_s or None,
        exclude_names=exclude_names,
        exclude_by_id_substr=exclude_by_id_substr,
        allow_vid_pid=allow_vid_pid,
    )
    # 显式 prefer / ttyE09 若被 enum 排除逻辑挡住，强行置顶
    if prefer_s and _exists(prefer_s):
        if not any(_realpath(c["path"]) == _realpath(prefer_s) for c in cands):
            cands.insert(
                0,
                {
                    "path": prefer_s,
                    "real": _realpath(prefer_s),
                    "source": "config",
                    "score": 100,
                    "idVendor": "",
                    "idProduct": "",
                    "vidPidMatch": False,
                },
            )
    if _exists("/dev/ttyE09"):
        if not any(c["path"] == "/dev/ttyE09" for c in cands):
            cands.insert(
                0 if not prefer_s else 1,
                {
                    "path": "/dev/ttyE09",
                    "real": _realpath("/dev/ttyE09"),
                    "source": "symlink_ttyE09",
                    "score": 90,
                    "idVendor": "",
                    "idProduct": "",
                    "vidPidMatch": False,
                },
            )

    result["candidates"] = [
        {"path": c["path"], "source": c["source"], "score": c["score"], "vidPidMatch": c.get("vidPidMatch")}
        for c in cands
    ]

    if not cands:
        result["error"] = "no_candidates"
        result["path"] = prefer_s or "/dev/ttyACM0"
        result["source"] = "fallback"
        return result

    if not probe:
        top = cands[0]
        result["ok"] = True
        result["path"] = top["path"]
        result["source"] = top["source"]
        return result

    for c in cands:
        pr = probe_e09_port(c["path"], baud=baud, slave=slave)
        pr["source"] = c["source"]
        result["tried"].append(pr)
        if pr.get("ok"):
            result["ok"] = True
            result["path"] = c["path"]
            result["source"] = c["source"]
            result["error"] = ""
            return result

    # 全败：仍返回最高分候选供打开重试（热插拔瞬断）
    top = cands[0]
    result["path"] = top["path"]
    result["source"] = top["source"]
    result["error"] = "probe_all_failed"
    result["ok"] = False
    return result


def parse_vid_pid_list(raw) -> List[Tuple[str, str]]:
    """解析 '1a86:7523,1a86:5523' 或 [[vid,pid],...]。"""
    if not raw:
        return list(DEFAULT_VID_PID)
    if isinstance(raw, (list, tuple)):
        out = []
        for item in raw:
            if isinstance(item, (list, tuple)) and len(item) >= 2:
                out.append((str(item[0]).lower(), str(item[1]).lower()))
            elif isinstance(item, str) and ":" in item:
                a, b = item.split(":", 1)
                out.append((a.strip().lower(), b.strip().lower()))
        return out or list(DEFAULT_VID_PID)
    s = str(raw).strip()
    out = []
    for part in re.split(r"[,;\s]+", s):
        if ":" not in part:
            continue
        a, b = part.split(":", 1)
        out.append((a.strip().lower(), b.strip().lower()))
    return out or list(DEFAULT_VID_PID)
