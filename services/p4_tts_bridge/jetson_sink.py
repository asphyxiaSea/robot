# -*- coding: utf-8 -*-
"""Jetson 侧：把 WAV/PCM 经串口发给 ESP32-P4 播放。

依赖：pyserial（apt: python3-serial）。无口或超时时抛 RuntimeError。
"""
from __future__ import print_function

import glob
import json
import os
import time
import uuid
import wave

try:
    import serial  # type: ignore
except Exception:  # pragma: no cover
    serial = None


def _baud():
    try:
        return int(os.environ.get("XDZS_P4_TTS_BAUD") or "921600")
    except Exception:
        return 921600


def _timeout_s():
    try:
        return float(os.environ.get("XDZS_P4_TTS_TIMEOUT_S") or "30")
    except Exception:
        return 30.0


def _blocked(path):
    """排除雷达/IMU 等已占用口。"""
    low = path.lower()
    for bad in ("ydlidar", "ig2", "lidar"):
        if bad in low:
            return True
    return False


def resolve_port():
    """解析 P4 串口：环境变量优先，否则枚举 ACM/USB 并排除雷达口。"""
    preferred = (os.environ.get("XDZS_P4_TTS_PORT") or "").strip()
    if preferred:
        return preferred
    # by-id 优先找 Espressif / P4 / USB Single Serial（现场常为转接）
    for link in sorted(glob.glob("/dev/serial/by-id/*")):
        low = link.lower()
        if _blocked(low):
            continue
        if any(k in low for k in ("espressif", "esp32", "p4", "usb_single_serial", "1a86")):
            try:
                return os.path.realpath(link)
            except Exception:
                return link
    cands = []
    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        cands.extend(sorted(glob.glob(pattern)))
    for p in cands:
        if _blocked(p):
            continue
        # CP2102 多为雷达/IMU，默认跳过 unless 显式 env
        try:
            real = os.path.realpath(p)
        except Exception:
            real = p
        # 无 by-id 时仍允许 ACM（沁恒常作调试串口）
        if "ttyACM" in p:
            return p
    if cands:
        # 最后手段：第一个非 blocked
        for p in cands:
            if not _blocked(p):
                return p
    return ""


def wav_to_pcm_s16le_mono(path, target_sr=16000):
    """读 WAV → (pcm_bytes, sample_rate, channels)。必要时只取左声道。

    不做重采样（合成侧已是目标率）；若 sr 不符仍原样下发并在头里声明真实 sr。
    """
    with wave.open(str(path), "rb") as wf:
        ch = wf.getnchannels()
        sw = wf.getsampwidth()
        sr = wf.getframerate()
        n = wf.getnframes()
        raw = wf.readframes(n)
    if sw != 2:
        raise RuntimeError("wav bits=%s only s16 supported" % (sw * 8))
    if ch == 2:
        # 交织 LRLR → 抽 L
        out = bytearray()
        for i in range(0, len(raw), 4):
            out.extend(raw[i : i + 2])
        raw = bytes(out)
        ch = 1
    elif ch != 1:
        raise RuntimeError("wav channels=%s unsupported" % ch)
    return raw, sr, ch


def play_pcm_bytes(pcm, sample_rate, channels=1, volume=0.8, port=None):
    """下发 play_pcm 并等应答。成功返回 dict。"""
    if serial is None:
        raise RuntimeError("pyserial missing (apt install python3-serial)")
    port = (port or resolve_port() or "").strip()
    if not port:
        raise RuntimeError("XDZS_P4_TTS_PORT not set and no serial candidate")
    if not os.path.exists(port):
        raise RuntimeError("serial port missing: %s" % port)

    play_id = uuid.uuid4().hex[:12]
    n = len(pcm)
    header = {
        "v": 1,
        "cmd": "play_pcm",
        "id": play_id,
        "sr": int(sample_rate),
        "ch": int(channels),
        "bits": 16,
        "n": n,
        "vol": float(max(0.0, min(1.0, volume))),
    }
    line = (json.dumps(header, separators=(",", ":")) + "\n").encode("utf-8")
    baud = _baud()
    deadline = time.time() + _timeout_s()
    ser = serial.Serial(port, baudrate=baud, timeout=0.2, write_timeout=10)
    try:
        # 清输入残留
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
        ser.write(line)
        # 分块写，避免一次过大
        off = 0
        chunk = 4096
        while off < n:
            ser.write(pcm[off : off + chunk])
            off += chunk
        ser.flush()
        buf = b""
        while time.time() < deadline:
            chunk_in = ser.read(256)
            if chunk_in:
                buf += chunk_in
                while b"\n" in buf:
                    one, buf = buf.split(b"\n", 1)
                    one = one.strip()
                    if not one:
                        continue
                    try:
                        resp = json.loads(one.decode("utf-8", "replace"))
                    except Exception:
                        continue
                    if not isinstance(resp, dict):
                        continue
                    if resp.get("id") and resp.get("id") != play_id:
                        continue
                    if resp.get("ok") is True:
                        return {
                            "via": "p4_uart",
                            "port": port,
                            "baud": baud,
                            "id": play_id,
                            "bytes": n,
                            "ms": resp.get("ms"),
                        }
                    err = str(resp.get("err") or resp.get("error") or "p4_nack")
                    raise RuntimeError("p4 nack: %s" % err[:120])
            else:
                time.sleep(0.02)
        raise RuntimeError("p4 ack timeout port=%s bytes=%s" % (port, n))
    finally:
        try:
            ser.close()
        except Exception:
            pass


def play_wav_file(path, volume=0.8, port=None):
    """WAV 文件 → P4。"""
    pcm, sr, ch = wav_to_pcm_s16le_mono(path)
    return play_pcm_bytes(pcm, sr, ch, volume=volume, port=port)


def ping(port=None):
    """探活 P4。返回应答 dict。"""
    if serial is None:
        raise RuntimeError("pyserial missing")
    port = (port or resolve_port() or "").strip()
    if not port or not os.path.exists(port):
        raise RuntimeError("no p4 port")
    ser = serial.Serial(port, baudrate=_baud(), timeout=0.5, write_timeout=2)
    try:
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
        ser.write(b'{"v":1,"cmd":"ping"}\n')
        ser.flush()
        deadline = time.time() + 2.0
        buf = b""
        while time.time() < deadline:
            buf += ser.read(256)
            if b"\n" in buf:
                line = buf.split(b"\n", 1)[0].strip()
                return json.loads(line.decode("utf-8", "replace"))
        raise RuntimeError("ping timeout")
    finally:
        ser.close()


if __name__ == "__main__":
    import sys

    if len(sys.argv) < 2:
        print("usage: jetson_sink.py ping|play <wav> [volume]")
        raise SystemExit(2)
    op = sys.argv[1]
    if op == "ping":
        print(json.dumps(ping(), ensure_ascii=False))
    elif op == "play" and len(sys.argv) >= 3:
        print(json.dumps(play_wav_file(sys.argv[2], volume=float(sys.argv[3]) if len(sys.argv) > 3 else 0.8), ensure_ascii=False))
    else:
        raise SystemExit(2)
