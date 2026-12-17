#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ASR 前端增强（常听切句 + 转写前降噪）— 与机载样例同源。

权威实现（避免再分叉）：
  - 切句：sherpa Silero VAD（filters/silero_vad.onnx）
  - 整句降噪：原生 librnnoise.so（16k↔48k sinc），干湿比 0.85/0.15

环境：
  XDZS_ASR_ENHANCE=0  关闭整句 RNNoise（切句仍可用 Silero，若模型在）
  filters/disabled    放置空文件则前端全关

偏好：voice_audio.micDenoiseEnabled=false 时不做 RNNoise（切句仍可用）。
"""
from __future__ import annotations

import ctypes as C
import os
from pathlib import Path
from typing import Iterator, Optional

import numpy as np

ROOT = Path(__file__).resolve().parent / "filters"
_SILERO = ROOT / "silero_vad.onnx"
_RNNOISE = ROOT / "librnnoise.so"

# 16↔48k 窗函数低通（与机上一致）
_k = np.arange(-48, 49)
_FIR = np.sinc(_k * 0.31) * np.hamming(len(_k))
_FIR = (_FIR / _FIR.sum()).astype("f")


def available() -> bool:
    """Silero 模型是否在位（切句最低条件）。"""
    return _SILERO.is_file()


def rnnoise_available() -> bool:
    return _RNNOISE.is_file()


def enhance_enabled() -> bool:
    """是否做整句 RNNoise（受环境变量 + 偏好 + so 在位约束）。"""
    if (ROOT / "disabled").exists():
        return False
    if (os.environ.get("XDZS_ASR_ENHANCE") or "1").strip() == "0":
        return False
    if not rnnoise_available():
        return False
    try:
        from voice_audio import ensure_loaded

        if not bool(ensure_loaded().get("micDenoiseEnabled", True)):
            return False
    except Exception:
        pass
    return True


def enabled() -> bool:
    """兼容旧调用：有 Silero 且未禁用目录即视为前端可用。"""
    if (ROOT / "disabled").exists():
        return False
    if (os.environ.get("XDZS_ASR_ENHANCE") or "1").strip() == "0" and not available():
        return False
    return available()


def detector():
    """新建 Silero VAD 实例（常听循环持有一个即可）。"""
    import sherpa_onnx as sh  # type: ignore

    if not available():
        raise RuntimeError("缺少 silero_vad.onnx：%s" % _SILERO)
    cfg = sh.VadModelConfig()
    cfg.silero_vad.model = str(_SILERO)
    cfg.silero_vad.threshold = 0.40
    cfg.silero_vad.min_speech_duration = 0.13
    cfg.silero_vad.min_silence_duration = 0.70
    cfg.silero_vad.max_speech_duration = 8
    return sh.VoiceActivityDetector(cfg, buffer_size_in_seconds=30)


def segments(vad, raw: bytes) -> Iterator[bytes]:
    """喂入 s16le 原始块，产出完整语音段（s16le bytes）。"""
    if not raw:
        return
    vad.accept_waveform(np.frombuffer(raw, dtype="<i2").astype("f") / 32768.0)
    while not vad.empty():
        x = np.asarray(vad.front.samples)
        vad.pop()
        yield np.clip(x * 32768.0, -32768, 32767).astype("<i2").tobytes()


def flush_segments(vad) -> Iterator[bytes]:
    """结束采音时冲刷残留段。"""
    try:
        vad.flush()
    except Exception:
        return
    while not vad.empty():
        x = np.asarray(vad.front.samples)
        vad.pop()
        yield np.clip(x * 32768.0, -32768, 32767).astype("<i2").tobytes()


def speech(x: np.ndarray) -> bool:
    """整段 float32 波形是否含语音（单次 ASR 门禁）。"""
    v = detector()
    for i in range(0, len(x), 1600):
        v.accept_waveform(x[i : i + 1600])
        if not v.empty():
            return True
    try:
        v.flush()
    except Exception:
        pass
    return not v.empty()


def clean(x: np.ndarray) -> np.ndarray:
    """整句 RNNoise；输入/输出 float32 [-1,1]，16 kHz mono。"""
    if not rnnoise_available():
        return x
    lib = C.CDLL(str(_RNNOISE))
    ptr = C.c_void_p
    lib.rnnoise_create.argtypes = [ptr]
    lib.rnnoise_create.restype = ptr
    lib.rnnoise_destroy.argtypes = [ptr]
    lib.rnnoise_destroy.restype = None
    lib.rnnoise_process_frame.argtypes = [ptr, ptr, ptr]
    lib.rnnoise_process_frame.restype = C.c_float
    if int(lib.rnnoise_get_frame_size()) != 480:
        raise RuntimeError("librnnoise frame_size != 480")
    # 末尾垫帧冲掉约 20ms 延迟，保持时长
    up = np.zeros(((len(x) + 159) // 160 + 2) * 480, dtype="f")
    up[: len(x) * 3 : 3] = x * (32768.0 * 3.0)
    up = np.convolve(up, _FIR, "same")
    out = np.empty_like(up)
    state = lib.rnnoise_create(None)
    if not state:
        raise RuntimeError("rnnoise_create failed")
    try:
        for i in range(0, len(up), 480):
            lib.rnnoise_process_frame(
                state, out.ctypes.data + i * 4, up.ctypes.data + i * 4
            )
    finally:
        lib.rnnoise_destroy(state)
    wet = np.convolve(out, _FIR, "same")[960 : 960 + len(x) * 3 : 3] / 32768.0
    return np.clip(0.85 * wet + 0.15 * x, -1.0, 1.0).astype("f")


def clean_pcm_s16(pcm: bytes, rate: int = 16000) -> Optional[bytes]:
    """s16le → RNNoise → s16le；失败返回 None。"""
    if rate != 16000 or not pcm or not enhance_enabled():
        return None
    try:
        x = np.frombuffer(pcm, dtype="<i2").astype("f") / 32768.0
        y = clean(x)
        return np.clip(y * 32768.0, -32768, 32767).astype("<i2").tobytes()
    except Exception:
        return None
