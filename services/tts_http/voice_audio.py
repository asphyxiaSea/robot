#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语音/音频偏好（机载运行权威）。

字段（逻辑名，不写死 plughw 卡号）：
  captureSource      board|camera
  digitalGain        TTS/回声数字增益 0.5~8
  micCapturePct      采集 % 10~100
  ttsVolume          0~2（>1 软件放大）
  ttsSpeaker         AISHELL3 说话人 id 0~173（音色）
  liveAsrEnabled     常听转写偏好
  voiceControlEnabled 业务「语音控制」总开关（关则强制停常听、禁止意图控车）
  wakeWord           唤醒词（默认「小智」；空串=关闭唤醒门禁，仅开发用）
  wakeAliases        唤醒别名列表（默认「你好小智」「嘿小智」）
  wakeSessionSec     先喊后令会话窗秒数（默认 8，范围 3～30）
  micDenoiseEnabled  MIC 降噪开关（常听/回声/ASR）
  micDenoiseStrength light|medium|strong|rnnoise|auto（默认 medium）
  intentBackend      rules|hybrid|ollama（默认 rules；hybrid/ollama 规则未命中才调本机 Ollama）
  ollamaModel        Ollama 模型名（默认 qwen2.5:3b 或环境变量）
  ollamaUrl          Ollama HTTP 根（默认 http://127.0.0.1:11434）
  ollamaTimeoutSec   Ollama 超时秒（默认 2.0，范围 0.5～8）

落盘：config/voice_audio.json；平台库为断电权威，上线回推。
"""
from __future__ import annotations

import json
import os
import threading
from pathlib import Path
from typing import Any, Dict, List, Tuple

_PARAMS_PATH = Path(
    os.environ.get(
        "XDZS_VOICE_AUDIO_PATH",
        str(Path(__file__).resolve().parent / "config" / "voice_audio.json"),
    )
)

# 业务/调试台常用音色（全量 174；此处精选，label 不臆造性别）
TTS_SPEAKER_PRESETS: List[Dict[str, Any]] = [
    {"id": 10, "code": "SSB0073", "label": "默认"},
    {"id": 0, "code": "SSB0005", "label": "音色 A"},
    {"id": 6, "code": "SSB0033", "label": "音色 B"},
    {"id": 20, "code": "SSB0197", "label": "音色 C"},
    {"id": 167, "code": "SSB1863", "label": "音色 D"},
]

_DEFAULT_SPEAKER = int(os.environ.get("XDZS_TTS_SPEAKER", "10") or 10)

_DEFAULT_WAKE_ALIASES = ["你好小智", "嘿小智"]

_DEFAULTS = {
    "captureSource": "board",
    "digitalGain": 2.5,
    "micCapturePct": 100,
    "ttsVolume": 1.0,
    "ttsSpeaker": _DEFAULT_SPEAKER if 0 <= _DEFAULT_SPEAKER <= 173 else 10,
    "liveAsrEnabled": False,
    "voiceControlEnabled": False,
    "wakeWord": "小智",
    "wakeAliases": list(_DEFAULT_WAKE_ALIASES),
    "wakeSessionSec": 8,
    "micDenoiseEnabled": True,
    "micDenoiseStrength": "medium",
    "intentBackend": "rules",
    "ollamaModel": os.environ.get("XDZS_OLLAMA_MODEL") or "qwen3:4b",
    "ollamaUrl": (
        os.environ.get("XDZS_OLLAMA_URL")
        or os.environ.get("OLLAMA_HOST")
        or "http://127.0.0.1:11434"
    ),
    "ollamaTimeoutSec": 2.0,
}

_lock = threading.RLock()
_runtime = dict(_DEFAULTS)
_loaded = False


def _as_bool(v, default=False):
    if v is None:
        return bool(default)
    if isinstance(v, bool):
        return v
    s = str(v).strip().lower()
    if s in ("1", "true", "yes", "on"):
        return True
    if s in ("0", "false", "no", "off"):
        return False
    return bool(default)


def _clamp_float(v, lo, hi, default):
    try:
        x = float(v)
    except Exception:
        return float(default)
    if x < lo:
        return float(lo)
    if x > hi:
        return float(hi)
    return x


def _normalize(src: Dict[str, Any], base: Dict[str, Any] = None) -> Dict[str, Any]:
    """以 base（默认完整默认值）为底合并 src；禁止依赖可能被 clear 的 _runtime。"""
    out = dict(base if isinstance(base, dict) and base else _DEFAULTS)
    if not isinstance(src, dict):
        return out
    cs = str(src.get("captureSource") or out["captureSource"]).strip().lower()
    if cs in ("pnp", "board_mic", "mic_r"):
        cs = "board"
    if cs in ("cam", "usb_camera", "xitech"):
        cs = "camera"
    if cs not in ("board", "camera"):
        cs = "board"
    out["captureSource"] = cs
    out["digitalGain"] = _clamp_float(src.get("digitalGain"), 0.5, 8.0, out["digitalGain"])
    out["micCapturePct"] = int(
        round(_clamp_float(src.get("micCapturePct"), 10, 100, out["micCapturePct"]))
    )
    out["ttsVolume"] = _clamp_float(src.get("ttsVolume"), 0.0, 2.0, out["ttsVolume"])
    # AISHELL3：0～173；兼容 speaker / spkId / sid
    spk_raw = src.get("ttsSpeaker")
    if spk_raw is None:
        spk_raw = src.get("speaker")
    if spk_raw is None:
        spk_raw = src.get("spkId")
    if spk_raw is None:
        spk_raw = src.get("sid")
    out["ttsSpeaker"] = int(
        round(_clamp_float(spk_raw, 0, 173, out.get("ttsSpeaker", 10)))
    )
    out["liveAsrEnabled"] = _as_bool(src.get("liveAsrEnabled"), out["liveAsrEnabled"])
    out["voiceControlEnabled"] = _as_bool(
        src.get("voiceControlEnabled"), out["voiceControlEnabled"]
    )
    # 唤醒词：显式空串=关闭门禁；缺省保留 base
    if "wakeWord" in src:
        out["wakeWord"] = str(src.get("wakeWord") or "").strip()[:32]
    elif src.get("wake_word") is not None:
        out["wakeWord"] = str(src.get("wake_word") or "").strip()[:32]
    aliases_raw = src.get("wakeAliases")
    if aliases_raw is None:
        aliases_raw = src.get("wake_aliases")
    if aliases_raw is not None:
        aliases = []
        if isinstance(aliases_raw, str):
            parts = [p.strip() for p in aliases_raw.replace("，", ",").split(",")]
            aliases = [p for p in parts if p]
        elif isinstance(aliases_raw, (list, tuple)):
            for item in aliases_raw:
                s = str(item or "").strip()
                if s:
                    aliases.append(s[:32])
        out["wakeAliases"] = aliases[:8]
    out["wakeSessionSec"] = int(
        round(
            _clamp_float(
                src.get("wakeSessionSec")
                if src.get("wakeSessionSec") is not None
                else src.get("wake_session_sec"),
                3,
                30,
                out.get("wakeSessionSec", 8),
            )
        )
    )
    if "micDenoiseEnabled" in src or src.get("mic_denoise_enabled") is not None:
        raw_en = src.get("micDenoiseEnabled")
        if raw_en is None:
            raw_en = src.get("mic_denoise_enabled")
        out["micDenoiseEnabled"] = _as_bool(raw_en, out.get("micDenoiseEnabled", True))
    st = src.get("micDenoiseStrength")
    if st is None:
        st = src.get("mic_denoise_strength")
    if st is not None:
        s = str(st).strip().lower()
        if s in ("light", "medium", "strong", "rnnoise", "auto"):
            out["micDenoiseStrength"] = s
    # 意图后端：rules|hybrid|ollama
    ib = src.get("intentBackend")
    if ib is None:
        ib = src.get("intent_backend")
    if ib is not None:
        s = str(ib).strip().lower()
        if s in ("rules", "hybrid", "ollama"):
            out["intentBackend"] = s
    if "ollamaModel" in src or src.get("ollama_model") is not None:
        raw_m = src.get("ollamaModel")
        if raw_m is None:
            raw_m = src.get("ollama_model")
        out["ollamaModel"] = str(raw_m or "").strip()[:64] or out.get(
            "ollamaModel", "qwen2.5:3b"
        )
    if "ollamaUrl" in src or src.get("ollama_url") is not None:
        raw_u = src.get("ollamaUrl")
        if raw_u is None:
            raw_u = src.get("ollama_url")
        u = str(raw_u or "").strip().rstrip("/")[:128]
        if u.startswith("http://") or u.startswith("https://"):
            out["ollamaUrl"] = u
    if "ollamaTimeoutSec" in src or src.get("ollama_timeout_sec") is not None:
        raw_t = src.get("ollamaTimeoutSec")
        if raw_t is None:
            raw_t = src.get("ollama_timeout_sec")
        out["ollamaTimeoutSec"] = _clamp_float(
            raw_t, 0.5, 8.0, out.get("ollamaTimeoutSec", 2.0)
        )
    return out


def _persist_locked(data: Dict[str, Any]) -> None:
    path = _PARAMS_PATH
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with open(str(tmp), "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.replace(str(tmp), str(path))


def load_from_disk() -> Dict[str, Any]:
    global _loaded
    with _lock:
        merged = dict(_DEFAULTS)
        try:
            if _PARAMS_PATH.is_file():
                with open(str(_PARAMS_PATH), "r", encoding="utf-8") as f:
                    raw = json.load(f)
                if isinstance(raw, dict):
                    # 先以默认值为底再叠文件，避免 clear 后 normalize 丢字段
                    merged = _normalize(raw, base=_DEFAULTS)
        except Exception:
            merged = dict(_DEFAULTS)
        _runtime.clear()
        _runtime.update(merged)
        _loaded = True
        return dict(_runtime)


def ensure_loaded() -> Dict[str, Any]:
    if not _loaded:
        return load_from_disk()
    with _lock:
        return dict(_runtime)


def speaker_presets() -> List[Dict[str, Any]]:
    """精选音色列表（供 UI）。"""
    return [dict(x) for x in TTS_SPEAKER_PRESETS]


def snapshot() -> Dict[str, Any]:
    data = ensure_loaded()
    data = dict(data)
    data["effectiveLiveAsr"] = bool(
        data.get("voiceControlEnabled") and data.get("liveAsrEnabled")
    )
    data["ttsSpeakerPresets"] = speaker_presets()
    data["paramsPath"] = str(_PARAMS_PATH)
    return data


def apply(payload: Dict[str, Any] = None, persist: bool = True) -> Tuple[bool, str, Dict[str, Any]]:
    """合并写入运行态；由 tts_http_bridge 再驱动 MIC/常听。"""
    global _loaded
    src = payload if isinstance(payload, dict) else {}
    with _lock:
        ensure_loaded()
        merged = _normalize({**_runtime, **src}, base=_DEFAULTS)
        _runtime.clear()
        _runtime.update(merged)
        _loaded = True
        if persist:
            try:
                _persist_locked(dict(_runtime))
            except Exception as exc:
                return False, "persist fail: %s" % exc, snapshot()
    return True, "ok", snapshot()
