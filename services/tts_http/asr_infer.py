#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SenseVoice 离线转写（V0 调试用）— 对齐机载 asr_ws（sherpa-onnx）。

用法：
  python asr_infer.py /path/to.wav
  → stdout JSON：{"ok":true,"text":"...","engine":"SenseVoice/sherpa-onnx",...}

环境（可选）：
  XDZS_ASR_MODEL_DIR  含 model.int8.onnx + tokens.txt（默认 …/asr_ws/models/sensevoice）
  XDZS_ASR_LANG       zh|en|auto…（默认 zh）
  XDZS_ASR_THREADS    默认 2
  XDZS_ASR_PROVIDER   cpu|cuda（默认 cpu）

不控车；仅转写。缺模型/依赖时 ok=false。
"""
from __future__ import annotations

import json
import os
import re
import sys
import time
from pathlib import Path

_TAG_RE = re.compile(r"<\|[^|>]+\|>")


def _strip_sense_tags(text: str) -> str:
    t = _TAG_RE.sub("", text or "")
    return " ".join(t.split()).strip()


def _model_dir() -> Path:
    forced = (os.environ.get("XDZS_ASR_MODEL_DIR") or "").strip()
    if forced:
        return Path(forced).expanduser()
    root = Path(os.environ.get("XDZS_TTS_ROOT") or "/home/jetson/robot").expanduser()
    # 机载重构：asr_ws → data/models/asr；兼容旧路径
    for cand in (
        root / "data" / "models" / "asr" / "sensevoice",
        root / "modules" / "asr" / "models" / "sensevoice",
        root / "asr_ws" / "models" / "sensevoice",
    ):
        if (cand / "model.int8.onnx").is_file():
            return cand
    return root / "data" / "models" / "asr" / "sensevoice"


_recognizer = None
_recognizer_err = None


def _load_recognizer():
    global _recognizer, _recognizer_err
    if _recognizer is not None:
        return _recognizer
    if _recognizer_err is not None:
        raise RuntimeError(_recognizer_err)
    model_dir = _model_dir()
    onnx = model_dir / "model.int8.onnx"
    tokens = model_dir / "tokens.txt"
    if not onnx.is_file() or not tokens.is_file():
        _recognizer_err = "缺少模型：%s（需 model.int8.onnx + tokens.txt）" % model_dir
        raise RuntimeError(_recognizer_err)
    try:
        import sherpa_onnx  # type: ignore
    except Exception as exc:
        _recognizer_err = (
            "sherpa_onnx 未安装：%s（在 asr_ws/.venv: pip install sherpa-onnx==1.10.30 soundfile）"
            % exc
        )
        # 版本以机上 requirements 为准；上面提示可改
        raise RuntimeError(_recognizer_err)
    try:
        threads = int(os.environ.get("XDZS_ASR_THREADS") or "2")
    except Exception:
        threads = 2
    lang = (os.environ.get("XDZS_ASR_LANG") or "zh").strip() or "zh"
    provider = (os.environ.get("XDZS_ASR_PROVIDER") or "cpu").strip() or "cpu"
    try:
        _recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
            model=str(onnx),
            tokens=str(tokens),
            num_threads=max(1, threads),
            provider=provider,
            language=lang,
            use_itn=True,
            debug=False,
        )
    except Exception as exc:
        _recognizer_err = "SenseVoice 加载失败：%s" % str(exc)[:200]
        raise RuntimeError(_recognizer_err)
    return _recognizer


def infer_wav(wav_path: str, segmented: bool = False) -> dict:
    """转写 wav。

    segmented=True：调用方已用 Silero 切好句，跳过二次 VAD 门禁，仍可走 RNNoise。
    """
    path = Path(wav_path)
    if not path.is_file() or path.stat().st_size < 500:
        return {"ok": False, "error": "wav missing or too small"}
    t0 = time.time()
    try:
        recognizer = _load_recognizer()
    except Exception as exc:
        return {"ok": False, "error": str(exc)[:240]}
    try:
        import soundfile as sf  # type: ignore
    except Exception as exc:
        return {"ok": False, "error": "soundfile 未安装：%s" % exc}
    try:
        audio, sample_rate = sf.read(str(path), dtype="float32", always_2d=True)
        audio = audio[:, 0]
        frontend = "off"
        try:
            import asr_frontend as af

            if int(sample_rate) == 16000 and af.enabled():
                # 未切句：无语音则直接空结果，避免噪声整段进模型
                if (not segmented) and af.available() and (not af.speech(audio)):
                    return {
                        "ok": True,
                        "text": "",
                        "textRaw": "",
                        "speechDetected": False,
                        "frontend": "Silero VAD",
                        "engine": "SenseVoice/sherpa-onnx",
                        "elapsedMs": int((time.time() - t0) * 1000),
                    }
                if af.enhance_enabled():
                    audio = af.clean(audio)
                    frontend = "Silero VAD + RNNoise"
                else:
                    frontend = "Silero VAD"
        except Exception as exc:
            frontend = "fallback: %s" % str(exc)[:120]
            sys.stderr.write(frontend + "\n")
        stream = recognizer.create_stream()
        stream.accept_waveform(int(sample_rate), audio)
        recognizer.decode_stream(stream)
        result = stream.result
        text_raw = str(getattr(result, "text", None) or result or "")
        text = _strip_sense_tags(text_raw)
        return {
            "ok": True,
            "text": text,
            "frontend": frontend,
            "speechDetected": bool(text),
            "textRaw": text_raw[:500],
            "engine": "SenseVoice/sherpa-onnx",
            "model": str(_model_dir()),
            "sampleRate": int(sample_rate),
            "elapsedMs": int((time.time() - t0) * 1000),
        }
    except Exception as exc:
        return {"ok": False, "error": "infer fail: %s" % str(exc)[:200]}


def main():
    if len(sys.argv) < 2:
        print(json.dumps({"ok": False, "error": "usage: asr_infer.py <wav>"}, ensure_ascii=False))
        return 2
    out = infer_wav(sys.argv[1])
    print(json.dumps(out, ensure_ascii=False))
    return 0 if out.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
