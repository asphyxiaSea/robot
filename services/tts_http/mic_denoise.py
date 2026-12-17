#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MIC 降噪回退（回声 / 无 asr_frontend 时）。

ASR 主路径请用 asr_frontend（Silero + librnnoise.so），避免双套。
本模块仅：
  1. 能量 VAD 回退时的流式高通+噪声门
  2. 回声试听；若 asr_frontend 可用且 strength=rnnoise|auto，优先委托 frontend.clean

偏好：voice_audio.micDenoiseEnabled / micDenoiseStrength(light|medium|strong|rnnoise)
"""
from __future__ import annotations

import array
import math
import os
from typing import Optional, Tuple

_STRENGTH = {
    # cutoff_hz, gate_floor(相对噪声底倍数), atten(关门衰减 0~1), attack, release
    "light": (80.0, 2.2, 0.35, 0.35, 0.08),
    "medium": (120.0, 1.8, 0.18, 0.45, 0.12),
    "strong": (160.0, 1.5, 0.08, 0.55, 0.18),
}


def _prefs() -> Tuple[bool, str]:
    try:
        from voice_audio import ensure_loaded

        snap = ensure_loaded()
        en = bool(snap.get("micDenoiseEnabled"))
        st = str(snap.get("micDenoiseStrength") or "medium").strip().lower()
        if st not in ("light", "medium", "strong", "rnnoise", "auto"):
            st = "medium"
        return en, st
    except Exception:
        return False, "medium"


def strength_params(strength: str):
    key = strength if strength in _STRENGTH else "medium"
    if strength in ("rnnoise", "auto"):
        key = "medium"  # 内置段仍用 medium；RNNoise 另走
    return _STRENGTH[key]


class StreamingDenoiser:
    """流式：高通 + 噪声底估计 + 软噪声门（按 100ms 块调用）。"""

    def __init__(self, rate: int = 16000, strength: str = "medium"):
        self.rate = int(rate) or 16000
        self.set_strength(strength)
        self._hp_x1 = 0.0
        self._hp_y1 = 0.0
        self._noise_rms = 400.0
        self._gain = 1.0

    def set_strength(self, strength: str) -> None:
        self.strength = str(strength or "medium")
        cutoff, floor, atten, attack, release = strength_params(self.strength)
        self.cutoff = float(cutoff)
        self.gate_floor = float(floor)
        self.atten = float(atten)
        self.attack = float(attack)
        self.release = float(release)
        # 一阶高通系数
        rc = 1.0 / (2.0 * math.pi * max(20.0, self.cutoff))
        dt = 1.0 / float(self.rate)
        self._hp_a = rc / (rc + dt)

    def reset(self) -> None:
        self._hp_x1 = 0.0
        self._hp_y1 = 0.0
        self._noise_rms = 400.0
        self._gain = 1.0

    def process(self, pcm: bytes) -> bytes:
        if not pcm or len(pcm) < 2:
            return pcm
        samples = array.array("h")
        samples.frombytes(pcm[: len(pcm) - (len(pcm) % 2)])
        if not samples:
            return pcm
        a = self._hp_a
        x1 = self._hp_x1
        y1 = self._hp_y1
        acc = 0.0
        # 高通
        for i, s in enumerate(samples):
            x = float(s)
            y = a * (y1 + x - x1)
            x1, y1 = x, y
            samples[i] = int(max(-32768, min(32767, round(y))))
            acc += y * y
        self._hp_x1, self._hp_y1 = x1, y1
        n = len(samples)
        rms = math.sqrt(acc / n) if n else 0.0
        # 噪声底：慢升快降（只在相对安静时跟踪）
        if rms < self._noise_rms * 1.35:
            self._noise_rms = 0.92 * self._noise_rms + 0.08 * max(80.0, rms)
        else:
            self._noise_rms = 0.995 * self._noise_rms + 0.005 * rms
        thr = max(120.0, self._noise_rms * self.gate_floor)
        target = 1.0 if rms >= thr else self.atten
        # 软切换增益
        if target < self._gain:
            self._gain = (1.0 - self.attack) * self._gain + self.attack * target
        else:
            self._gain = (1.0 - self.release) * self._gain + self.release * target
        g = self._gain
        if g < 0.98:
            for i, s in enumerate(samples):
                samples[i] = int(max(-32768, min(32767, round(s * g))))
        return samples.tobytes()


def _denoise_builtin(pcm: bytes, rate: int, strength: str) -> bytes:
    """整段：流式器一次跑完（切句 / 回声文件）。"""
    d = StreamingDenoiser(rate=rate, strength=strength)
    # 分块处理，保持与在线一致
    chunk = max(2, int(rate * 0.1) * 2)  # 100ms bytes
    out = bytearray()
    for i in range(0, len(pcm) - (len(pcm) % 2), chunk):
        out.extend(d.process(pcm[i : i + chunk]))
    return bytes(out)


def _denoise_rnnoise(pcm: bytes, rate: int) -> Optional[bytes]:
    """可选 RNNoise（需 pyrnnoise；内部 48k）。失败返回 None。"""
    try:
        import numpy as np
        from pyrnnoise import RNNoise  # type: ignore
    except Exception:
        return None
    if rate <= 0 or len(pcm) < 4:
        return None
    try:
        mono = np.frombuffer(pcm, dtype=np.int16).astype(np.float32)
        if mono.size < 16:
            return None
        # 升到 48k（线性插值，避免强依赖 scipy）
        if rate != 48000:
            n_out = int(round(mono.size * 48000.0 / float(rate)))
            if n_out < 16:
                return None
            x_old = np.linspace(0.0, 1.0, num=mono.size, endpoint=False)
            x_new = np.linspace(0.0, 1.0, num=n_out, endpoint=False)
            audio48 = np.interp(x_new, x_old, mono).astype(np.float32)
        else:
            audio48 = mono
        denoiser = RNNoise(sample_rate=48000)
        # [channels, samples]
        chunk = audio48.reshape(1, -1)
        parts = []
        for _prob, frame in denoiser.denoise_chunk(chunk):
            if frame is None:
                continue
            arr = np.asarray(frame).reshape(-1)
            parts.append(arr)
        if not parts:
            return None
        clean48 = np.concatenate(parts).astype(np.float32)
        if rate != 48000:
            n_back = int(round(clean48.size * float(rate) / 48000.0))
            x_old = np.linspace(0.0, 1.0, num=clean48.size, endpoint=False)
            x_new = np.linspace(0.0, 1.0, num=n_back, endpoint=False)
            clean = np.interp(x_new, x_old, clean48)
        else:
            clean = clean48
        clean = np.clip(np.round(clean), -32768, 32767).astype(np.int16)
        return clean.tobytes()
    except Exception:
        return None


def denoise_pcm(
    pcm: bytes,
    rate: int = 16000,
    enabled: Optional[bool] = None,
    strength: Optional[str] = None,
) -> Tuple[bytes, dict]:
    """对 s16le mono PCM 降噪。返回 (pcm, meta)。"""
    pref_en, pref_st = _prefs()
    en = pref_en if enabled is None else bool(enabled)
    st = (strength or pref_st or "medium").strip().lower()
    meta = {"denoise": False, "strength": st, "backend": "off"}
    if not en or not pcm:
        return pcm, meta
    force_env = (os.environ.get("XDZS_MIC_DENOISE") or "").strip().lower()
    if force_env in ("0", "false", "off"):
        return pcm, meta

    want_rnn = st in ("rnnoise", "auto")
    if want_rnn:
        # 优先与 asr_frontend 同一 librnnoise.so，避免 pyrnnoise 第二套
        try:
            import asr_frontend as af

            out_fe = af.clean_pcm_s16(pcm, rate=rate)
            if out_fe is not None:
                meta.update({"denoise": True, "backend": "rnnoise", "via": "asr_frontend"})
                return out_fe, meta
        except Exception:
            pass
        out = _denoise_rnnoise(pcm, rate)
        if out is not None:
            meta.update({"denoise": True, "backend": "rnnoise", "via": "pyrnnoise"})
            return out, meta
        if st == "rnnoise":
            # 显式 rnnoise 但未装 → 回退 medium 内置
            st = "medium"

    out = _denoise_builtin(pcm, rate, st)
    meta.update({"denoise": True, "backend": "builtin", "strength": st})
    return out, meta


def upgrade_rnnoise_if_configured(pcm: bytes, rate: int = 16000) -> Tuple[bytes, dict]:
    """流式已内置降噪后，若偏好 rnnoise/auto 再尝试 RNNoise。"""
    en, st = _prefs()
    meta = {"denoise": False, "backend": "off"}
    if not en or st not in ("rnnoise", "auto"):
        return pcm, meta
    out = _denoise_rnnoise(pcm, rate)
    if out is None:
        return pcm, meta
    return out, {"denoise": True, "backend": "rnnoise", "strength": st}


def denoise_wav_file(path, enabled: Optional[bool] = None, strength: Optional[str] = None) -> dict:
    """就地处理 wav（s16 mono）。"""
    import wave
    from pathlib import Path

    p = Path(path)
    meta = {"ok": False, "denoise": False}
    try:
        with wave.open(str(p), "rb") as wf:
            params = wf.getparams()
            raw = wf.readframes(wf.getnframes())
            rate = int(wf.getframerate())
        if params.sampwidth != 2 or params.nchannels != 1:
            meta["error"] = "need s16 mono"
            return meta
        cleaned, info = denoise_pcm(raw, rate=rate, enabled=enabled, strength=strength)
        meta.update(info)
        if info.get("denoise"):
            with wave.open(str(p), "wb") as wf:
                wf.setparams(params)
                wf.writeframes(cleaned)
        meta["ok"] = True
        return meta
    except Exception as exc:
        meta["error"] = str(exc)[:160]
        return meta


def make_stream_denoiser(rate: int = 16000) -> Optional[StreamingDenoiser]:
    """常听循环用：开关开则返回流式器，否则 None。"""
    en, st = _prefs()
    if not en:
        return None
    if st in ("rnnoise", "auto"):
        st = "medium"  # 流式实时用内置；RNNoise 留给整句
    return StreamingDenoiser(rate=rate, strength=st)
