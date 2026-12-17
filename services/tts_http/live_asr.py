#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""常开语音转写：Silero VAD（asr_frontend）切句 + SenseVoice。

边界：
- V0.5：只转写；V1：可选 on_utterance 回调做唤醒+意图（由 voice_control 挂接）
- 切句/整句 RNNoise 与 asr_frontend 同源；缺模型时回退能量 VAD + mic_denoise
- Mic Playback 保持 mute；播 TTS / 单次回声时自动暂停采音
- 结果写入近窗环，供 HTTP 轮询

环境：
  XDZS_LIVE_ASR_RMS     能量回退起说阈值（默认 450，s16）
  XDZS_LIVE_ASR_GAIN    切句后数字增益（默认 3.0）
  XDZS_ASR_ENHANCE      见 asr_frontend
"""
from __future__ import annotations

import array
import collections
import os
import subprocess
import tempfile
import threading
import time
import wave
from pathlib import Path
from typing import Callable, Deque, Dict, List, Optional

# 延迟导入，避免未装 sherpa 时拖垮 TTS 主进程
_infer_wav = None


def _get_infer():
    global _infer_wav
    if _infer_wav is None:
        from asr_infer import infer_wav  # type: ignore

        _infer_wav = infer_wav
    return _infer_wav


def _rms_s16(chunk: bytes) -> float:
    if len(chunk) < 2:
        return 0.0
    samples = array.array("h")
    samples.frombytes(chunk[: len(chunk) - (len(chunk) % 2)])
    if not samples:
        return 0.0
    acc = 0.0
    for s in samples:
        acc += float(s) * float(s)
    return (acc / len(samples)) ** 0.5


def _write_wav(path: Path, pcm: bytes, rate: int = 16000) -> None:
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(pcm)


def _apply_gain_file(path: Path, gain: float) -> None:
    if abs(gain - 1.0) < 0.05:
        return
    with wave.open(str(path), "rb") as wf:
        params = wf.getparams()
        raw = wf.readframes(wf.getnframes())
    if params.sampwidth != 2:
        return
    samples = array.array("h")
    samples.frombytes(raw)
    g = float(gain)
    for i, s in enumerate(samples):
        v = int(s * g)
        if v > 32767:
            v = 32767
        elif v < -32768:
            v = -32768
        samples[i] = v
    with wave.open(str(path), "wb") as wf:
        wf.setparams(params)
        wf.writeframes(samples.tobytes())


class LiveAsrWorker:
    """常听工作器（单例由 get_worker 持有）。"""

    def __init__(self):
        self._lock = threading.RLock()
        self._enabled = False
        self._thread = None  # type: Optional[threading.Thread]
        self._stop_evt = threading.Event()
        self._pause_until = 0.0
        self._rec_proc = None  # type: Optional[subprocess.Popen]
        self._recent = collections.deque(maxlen=40)  # type: Deque[dict]
        self._last_error = ""
        self._utterance_count = 0
        self._started_ms = 0
        self._device_resolver = None  # type: Optional[Callable[[], str]]
        self._boost_hw = None  # type: Optional[Callable]
        self._on_utterance = None  # type: Optional[Callable[[str], Optional[dict]]]
        self._denoiser = None  # StreamingDenoiser | None

    def configure(self, device_resolver, boost_hw=None, on_utterance=None):
        self._device_resolver = device_resolver
        self._boost_hw = boost_hw
        if on_utterance is not None:
            self._on_utterance = on_utterance

    def set_on_utterance(self, callback) -> None:
        """注册出句回调：callback(text) -> 可选 dict，并入近窗条目。"""
        self._on_utterance = callback

    def pause_for(self, seconds: float = 2.0) -> None:
        """播报/单次录音期间暂停切句，并释放 arecord 设备。"""
        with self._lock:
            self._pause_until = max(self._pause_until, time.time() + float(seconds))
        # 让出声卡给 aplay/arecord 一次性操作
        self._kill_rec()

    def status(self) -> dict:
        with self._lock:
            return {
                "enabled": self._enabled,
                "running": bool(self._thread and self._thread.is_alive()),
                "utteranceCount": self._utterance_count,
                "lastError": self._last_error or None,
                "recentCount": len(self._recent),
                "paused": time.time() < self._pause_until,
                "startedMs": self._started_ms or None,
                "note": "常听转写；意图由 voice_control 门禁；可开 MIC 降噪",
                "micDenoise": bool(self._denoiser is not None),
            }

    def recent(self, since_ms: int = 0, limit: int = 20) -> List[dict]:
        with self._lock:
            items = list(self._recent)
        if since_ms:
            items = [x for x in items if int(x.get("tsMs") or 0) > int(since_ms)]
        return items[-max(1, min(40, int(limit))) :]

    def set_enabled(self, enabled: bool) -> dict:
        enabled = bool(enabled)
        with self._lock:
            if enabled and self._enabled and self._thread and self._thread.is_alive():
                return self.status()
            if not enabled and not self._enabled:
                return self.status()
            self._enabled = enabled
            if enabled:
                self._stop_evt.clear()
                self._last_error = ""
                self._started_ms = int(time.time() * 1000)
                self._thread = threading.Thread(
                    target=self._run_loop, name="live-asr", daemon=True
                )
                self._thread.start()
            else:
                self._stop_evt.set()
                self._kill_rec()
        if not enabled and self._thread:
            self._thread.join(timeout=3.0)
        return self.status()

    def _kill_rec(self) -> None:
        proc = self._rec_proc
        self._rec_proc = None
        if not proc:
            return
        try:
            proc.terminate()
        except Exception:
            pass
        try:
            proc.kill()
        except Exception:
            pass

    def _resolve_device(self) -> str:
        if self._device_resolver:
            try:
                return str(self._device_resolver() or "plughw:2,0")
            except Exception:
                pass
        return "plughw:2,0"

    def _run_loop(self) -> None:
        try:
            self._loop_body()
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)[:200]
                self._enabled = False
        finally:
            self._kill_rec()

    def _loop_body(self) -> None:
        rate = 16000
        # 100ms 一块
        chunk_bytes = int(rate * 0.1) * 2
        try:
            rms_th = float(os.environ.get("XDZS_LIVE_ASR_RMS") or "450")
        except Exception:
            rms_th = 450.0
        try:
            dig = float(os.environ.get("XDZS_LIVE_ASR_GAIN") or "3.0")
        except Exception:
            dig = 3.0
        dig = max(1.0, min(6.0, dig))
        hangover = 8  # 能量回退：静音帧数后切句（~0.8s）
        min_speech_chunks = 6  # 最短 ~0.6s
        max_speech_chunks = 80  # 最长 ~8s
        device = self._resolve_device()
        if self._boost_hw:
            try:
                self._boost_hw(device, speaker_pct=100.0, mic_capture_pct=100.0)
            except Exception:
                pass

        while not self._stop_evt.is_set():
            device = self._resolve_device()
            # 优先 Silero（与 asr_frontend / 机载同源）；否则能量 VAD + mic_denoise 回退
            use_silero = False
            vad = None
            af = None
            try:
                import asr_frontend as af_mod

                af = af_mod
                if af.available():
                    vad = af.detector()
                    use_silero = True
            except Exception as exc:
                with self._lock:
                    self._last_error = "silero_vad: %s" % str(exc)[:120]
                use_silero = False
                vad = None
            self._denoiser = None
            if not use_silero:
                try:
                    from mic_denoise import make_stream_denoiser

                    self._denoiser = make_stream_denoiser(rate)
                except Exception:
                    self._denoiser = None
            try:
                proc = subprocess.Popen(
                    [
                        "arecord",
                        "-D",
                        device,
                        "-f",
                        "S16_LE",
                        "-r",
                        str(rate),
                        "-c",
                        "1",
                        "-t",
                        "raw",
                        "-q",
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    bufsize=chunk_bytes * 4,
                )
            except Exception as exc:
                with self._lock:
                    self._last_error = "arecord start: %s" % str(exc)[:160]
                time.sleep(1.5)
                continue
            self._rec_proc = proc
            speaking = False
            silence = 0
            buf = bytearray()
            assert proc.stdout is not None
            while not self._stop_evt.is_set():
                if time.time() < self._pause_until:
                    # 播报中：丢弃音频，重置切句
                    speaking = False
                    silence = 0
                    buf = bytearray()
                    if use_silero and vad is not None and af is not None:
                        try:
                            vad = af.detector()
                        except Exception:
                            pass
                    try:
                        proc.stdout.read(chunk_bytes)
                    except Exception:
                        break
                    continue
                raw = proc.stdout.read(chunk_bytes)
                if not raw:
                    break
                if use_silero and vad is not None and af is not None:
                    # 同一套 Silero：出段即推理（RNNoise 在 asr_infer 内一次完成）
                    try:
                        for seg in af.segments(vad, raw):
                            self._emit_utterance(
                                seg, rate, dig, segmented=True, frontend="silero"
                            )
                    except Exception as exc:
                        with self._lock:
                            self._last_error = "silero_seg: %s" % str(exc)[:160]
                    continue
                # —— 回退：能量 VAD + mic_denoise ——
                frame = raw
                if self._denoiser is not None:
                    try:
                        frame = self._denoiser.process(raw)
                    except Exception:
                        frame = raw
                energy = _rms_s16(frame)
                if not speaking:
                    if energy >= rms_th:
                        speaking = True
                        silence = 0
                        buf = bytearray(frame)
                    continue
                buf.extend(frame)
                chunks = len(buf) // chunk_bytes
                if energy < rms_th * 0.7:
                    silence += 1
                else:
                    silence = 0
                if silence >= hangover and chunks >= min_speech_chunks:
                    self._emit_utterance(bytes(buf), rate, dig, segmented=False, frontend="energy")
                    speaking = False
                    silence = 0
                    buf = bytearray()
                elif chunks >= max_speech_chunks:
                    self._emit_utterance(bytes(buf), rate, dig, segmented=False, frontend="energy")
                    speaking = False
                    silence = 0
                    buf = bytearray()
            if use_silero and vad is not None and af is not None:
                try:
                    for seg in af.flush_segments(vad):
                        self._emit_utterance(
                            seg, rate, dig, segmented=True, frontend="silero"
                        )
                except Exception:
                    pass
            self._kill_rec()
            if self._stop_evt.is_set():
                break
            time.sleep(0.4)

    def _emit_utterance(
        self,
        pcm: bytes,
        rate: int,
        dig: float,
        segmented: bool = False,
        frontend: str = "",
    ) -> None:
        if len(pcm) < int(rate * 0.35):  # Silero 最短约 0.13s，略留余量
            return
        denoise_tag = None
        # Silero 路径：禁止再走 mic_denoise/pyrnnoise，避免双套降噪
        if not segmented:
            denoise_tag = "builtin" if self._denoiser is not None else None
            try:
                from mic_denoise import upgrade_rnnoise_if_configured

                pcm2, meta = upgrade_rnnoise_if_configured(pcm, rate=rate)
                if meta.get("denoise"):
                    pcm = pcm2
                    denoise_tag = meta.get("backend") or "rnnoise"
            except Exception:
                pass
        fd, tmp = tempfile.mkstemp(prefix="xdzs_live_", suffix=".wav")
        os.close(fd)
        path = Path(tmp)
        try:
            _write_wav(path, pcm, rate)
            if dig > 1.05:
                _apply_gain_file(path, dig)
            result = _get_infer()(str(path), segmented=bool(segmented))
            text = ""
            if isinstance(result, dict) and result.get("ok"):
                text = str(result.get("text") or "").strip()
            else:
                err = ""
                if isinstance(result, dict):
                    err = str(result.get("error") or "")[:160]
                with self._lock:
                    if err:
                        self._last_error = err
                return
            # 过滤纯标点/单字噪声
            compact = "".join(ch for ch in text if ch.isalnum() or ("\u4e00" <= ch <= "\u9fff"))
            if len(compact) < 1:
                return
            entry = {
                "tsMs": int(time.time() * 1000),
                "text": text[:200],
                "engine": (result or {}).get("engine") or "SenseVoice/sherpa-onnx",
                "elapsedMs": (result or {}).get("elapsedMs"),
            }
            fe = (result or {}).get("frontend") or frontend
            if fe:
                entry["frontend"] = fe
            if denoise_tag:
                entry["denoise"] = denoise_tag
            elif fe and "RNNoise" in str(fe):
                entry["denoise"] = "rnnoise"
            cb = self._on_utterance
            if cb:
                try:
                    extra = cb(text[:200])
                    if isinstance(extra, dict):
                        for k in (
                            "wake",
                            "intent",
                            "intentOk",
                            "intentMsg",
                            "intentSource",
                            "skipped",
                            "armedSec",
                            "matched",
                            "bypassWake",
                        ):
                            if k in extra:
                                entry[k] = extra[k]
                except Exception as cb_exc:
                    entry["intentOk"] = False
                    entry["intentMsg"] = "intent_err:%s" % str(cb_exc)[:80]
            with self._lock:
                self._recent.append(entry)
                self._utterance_count += 1
                self._last_error = ""
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)[:200]
        finally:
            try:
                path.unlink(missing_ok=True)
            except Exception:
                pass


_worker = LiveAsrWorker()


def get_worker() -> LiveAsrWorker:
    return _worker
