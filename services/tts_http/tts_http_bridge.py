#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""宿主机 TTS HTTP 桥：兼容 Agent 契约 :8020。

对外：
  GET  /healthz
  POST /robot_platform/tts/play  body {"text":"...","volume":0~2}（>1 为软件放大）

引擎：机上 AISHELL3（modules/tts + modules/asr/.venv；兼容旧 tts_ws/asr_ws），
经 HTTP 暴露，不走 ROS /tts/* 话题，避免双栈替换主路径。
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(os.environ.get("XDZS_TTS_ROOT", "/home/jetson/robot")).expanduser()


def _resolve_tts_ws() -> Path:
    """AISHELL3 工作区：机载重构后 tts_ws → modules/tts，兼容旧路径。"""
    forced = (os.environ.get("XDZS_TTS_WS") or "").strip()
    if forced:
        return Path(forced).expanduser()
    for cand in (
        ROOT / "modules" / "tts",
        ROOT / "tts_ws",
        ROOT / "services" / "tts_http" / "tts_ws",
    ):
        if (cand / "scripts" / "aishell3.py").is_file() or (cand / "models").exists():
            return cand
    return ROOT / "modules" / "tts"


TTS_WS = _resolve_tts_ws()
VENV_PY = Path(
    os.environ.get(
        "XDZS_TTS_PYTHON",
        str(ROOT / "modules" / "asr" / ".venv" / "bin" / "python"),
    )
)
PORT = int(os.environ.get("XDZS_TTS_PORT", "8020"))
SPEAKER = int(os.environ.get("XDZS_TTS_SPEAKER", "10"))

_play_lock = threading.Lock()
_tts = None
_tts_err = None
_live_asr_ready = False
# 采集源：board=音频板 PnP；camera=Xitech USB 相机麦。播报仍走 board。
_capture_source_id = (os.environ.get("XDZS_TTS_CAPTURE_SOURCE") or "board").strip() or "board"
_capture_source_lock = threading.Lock()


def _voice_utterance_hook(text: str):
    """常听出句 → 唤醒+意图（失败不影响转写落窗）。"""
    try:
        from voice_control import handle_utterance

        return handle_utterance(text, bypass_wake=False)
    except Exception as exc:
        return {
            "intentOk": False,
            "intentMsg": "hook_err:%s" % str(exc)[:80],
        }


def _live_asr():
    """常听工作器（失败时返回 None，不拖垮 TTS）。"""
    global _live_asr_ready
    try:
        from live_asr import get_worker

        w = get_worker()
        if not _live_asr_ready:
            w.configure(
                _resolve_capture_device,
                boost_hw=_boost_hw_volume,
                on_utterance=_voice_utterance_hook,
            )
            _live_asr_ready = True
        else:
            # 热更后确保回调仍挂着
            try:
                w.set_on_utterance(_voice_utterance_hook)
            except Exception:
                pass
        return w
    except Exception as exc:
        print("[tts-http] live_asr unavailable: %s" % exc, flush=True)
        return None


def _pause_live_asr(seconds: float = 2.5) -> None:
    w = _live_asr()
    if w:
        try:
            w.pause_for(seconds)
        except Exception:
            pass


def _load_tts():
    global _tts, _tts_err
    if _tts is not None:
        return _tts
    if _tts_err is not None:
        raise RuntimeError(_tts_err)
    try:
        scripts = str(TTS_WS / "scripts")
        if scripts not in sys.path:
            sys.path.insert(0, scripts)
        from aishell3 import Aishell3, MODEL_NAME  # type: ignore

        model_dir = TTS_WS / "models" / MODEL_NAME
        _tts = Aishell3(model_dir, speaker=SPEAKER)
        return _tts
    except Exception as exc:
        _tts_err = str(exc)
        raise


def _current_tts_speaker() -> int:
    """运行态音色；缺省回退环境变量。"""
    try:
        from voice_audio import ensure_loaded

        sid = int(ensure_loaded().get("ttsSpeaker"))
        if 0 <= sid <= 173:
            return sid
    except Exception:
        pass
    return int(SPEAKER) if 0 <= int(SPEAKER) <= 173 else 10


def _apply_tts_speaker(speaker_id: int = None) -> int:
    """热改 AISHELL3 sid（不重载模型）。"""
    sid = int(speaker_id) if speaker_id is not None else _current_tts_speaker()
    if sid < 0:
        sid = 0
    if sid > 173:
        sid = 173
    try:
        tts = _load_tts()
        # aishell3.Aishell3 用 _speaker；generate 时传 sid=
        setattr(tts, "_speaker", sid)
    except Exception:
        pass
    return sid


def _soft_limit_f(x: float, drive: float = 1.35) -> float:
    """tanh 软限幅，减轻硬削波嘶哑；drive 越大压缩越早。"""
    import math

    d = max(0.8, float(drive))
    return float(math.tanh(float(x) * d) / math.tanh(d))


def _synthesize_wav(text: str, volume: float, out_path: Path, speaker=None) -> float:
    """合成 WAV。播报响度由 play_text 一次软增益处理；此处 volume 仅作 0~1 线性衰减。"""
    import soundfile  # noqa: WPS433 — venv 内依赖

    tts = _load_tts()
    # 显式 speaker 优先；勿用偏好把试听覆盖掉
    sid = _apply_tts_speaker(speaker if speaker is not None else _current_tts_speaker())
    # 直接传 sid，避免仅靠成员被覆盖
    try:
        audio = tts._tts.generate(text, sid=int(sid))
    except Exception:
        setattr(tts, "_speaker", int(sid))
        audio = tts.generate(text)
    samples = audio.samples
    vol = max(0.0, min(1.0, float(volume)))
    if abs(vol - 1.0) > 1e-6:
        samples = [float(s) * vol for s in samples]
    soundfile.write(str(out_path), samples, audio.sample_rate, subtype="PCM_16")
    return len(samples) / float(audio.sample_rate)



def _play_env():
    """补齐用户会话音频环境（system 服务默认没有）。"""
    env = os.environ.copy()
    uid = os.getuid() if hasattr(os, "getuid") else 1000
    runtime = env.get("XDG_RUNTIME_DIR") or ("/run/user/%s" % uid)
    env["XDG_RUNTIME_DIR"] = runtime
    env.setdefault("PIPEWIRE_RUNTIME_DIR", runtime)
    pulse = os.path.join(runtime, "pulse", "native")
    if os.path.exists(pulse):
        env.setdefault("PULSE_SERVER", "unix:%s" % pulse)
    return env


def _default_sink_is_dummy(env: dict) -> bool:
    """PipeWire 默认 sink 若为 Dummy Output，pw-play 会假成功无声。"""
    try:
        r = subprocess.run(
            ["wpctl", "inspect", "@DEFAULT_AUDIO_SINK@"],
            env=env,
            timeout=3,
            capture_output=True,
        )
        text = ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "replace").lower()
        return "dummy" in text
    except Exception:
        return False


def _tts_sink() -> str:
    """alsa | p4 | both。喇叭在 ESP32-P4 时用 p4/both。"""
    return (os.environ.get("XDZS_TTS_SINK") or "alsa").strip().lower()


def _digital_gain() -> float:
    """软件增益：优先 voice_audio 运行态，其次环境变量。"""
    try:
        from voice_audio import ensure_loaded

        g = float(ensure_loaded().get("digitalGain") or 0)
        if g > 0:
            return max(0.5, min(8.0, g))
    except Exception:
        pass
    try:
        g = float(os.environ.get("XDZS_TTS_DIGITAL_GAIN") or "2.5")
    except Exception:
        g = 2.5
    return max(0.5, min(8.0, g))


def _asr_script() -> Path:
    return Path(__file__).resolve().parent / "asr_infer.py"


def _asr_python() -> str:
    """优先专用 ASR 解释器，否则与 TTS 同 venv（asr_ws/.venv）。"""
    return (
        os.environ.get("XDZS_ASR_PYTHON")
        or os.environ.get("XDZS_TTS_PYTHON")
        or str(VENV_PY)
    )


def _asr_probe() -> dict:
    """轻探：脚本 + sherpa_onnx（机载 SenseVoice ONNX，不加载权重）。"""
    script = _asr_script()
    py = _asr_python()
    out = {"asrScript": str(script), "asrPython": py, "asrReady": False}
    if not script.is_file():
        out["asrHint"] = "缺少 asr_infer.py"
        return out
    root = Path(os.environ.get("XDZS_TTS_ROOT") or "/home/jetson/robot")
    model = None
    for cand in (
        root / "data" / "models" / "asr" / "sensevoice" / "model.int8.onnx",
        root / "modules" / "asr" / "models" / "sensevoice" / "model.int8.onnx",
        root / "asr_ws" / "models" / "sensevoice" / "model.int8.onnx",
    ):
        if cand.is_file():
            model = cand
            break
    if model is None:
        model = root / "data" / "models" / "asr" / "sensevoice" / "model.int8.onnx"
    try:
        r = subprocess.run(
            [py, "-c", "import sherpa_onnx, soundfile; print('ok')"],
            timeout=8,
            capture_output=True,
        )
        if r.returncode == 0 and model.is_file():
            out["asrReady"] = True
            out["asrHint"] = "sherpa-onnx SenseVoice · V0 转写"
        elif r.returncode == 0:
            out["asrHint"] = "sherpa_onnx ok，缺模型 %s" % model
        else:
            err = (r.stderr or r.stdout or b"").decode("utf-8", "replace")[:160]
            out["asrHint"] = "sherpa_onnx 不可用：" + (err or "import fail")
    except Exception as exc:
        out["asrHint"] = "asr probe: %s" % str(exc)[:120]
    return out


def _record_wav(
    path: Path,
    seconds: float,
    device: str,
    mic_capture: float = 100.0,
) -> dict:
    """arecord 到 path；返回 {ok,error?}。Mic Playback 保持 mute。"""
    _boost_hw_volume(device, speaker_pct=100.0, mic_capture_pct=mic_capture)
    sec = max(1.0, min(12.0, float(seconds)))
    rec = subprocess.run(
        [
            "arecord",
            "-D",
            device,
            "-f",
            "S16_LE",
            "-r",
            "16000",
            "-c",
            "1",
            "-d",
            str(int(round(sec))),
            str(path),
        ],
        timeout=sec + 5,
        capture_output=True,
    )
    if rec.returncode != 0 or not path.is_file() or path.stat().st_size < 1000:
        err = (rec.stderr or b"").decode("utf-8", "replace")[:160]
        return {"ok": False, "error": err or "arecord failed", "device": device}
    return {"ok": True, "device": device, "seconds": sec, "bytes": path.stat().st_size}


def _asound_cards_text() -> str:
    try:
        return Path("/proc/asound/cards").read_text(encoding="utf-8", errors="replace")
    except Exception:
        return ""


def _find_card_plughw(*needles: str, default: str = "") -> str:
    text = _asound_cards_text()
    for line in text.splitlines():
        low = line.lower()
        if any(n.lower() in low for n in needles):
            num = line.strip().split(" ", 1)[0]
            if num.isdigit():
                return "plughw:%s,0" % num
    return default


def _resolve_pnp_plughw() -> str:
    """播报/喇叭：按卡名解析 USB PnP（音频板）。

    USB 重枚举后 card 号会变（曾 plughw:2,0，现常为 plughw:1,0），
    故不可死盯环境变量里的旧卡号。XDZS_TTS_ALSA_DEVICE：
    - 空 / auto / pnp：只用卡名发现
    - 显式 plughw:N,M：仅当与当前 PnP 一致时采用；否则忽略过期值
    """
    discovered = _find_card_plughw(
        "USB PnP Audio",
        "Solid State",
        "USB PnP Audio Device",
        default="",
    )
    forced = (os.environ.get("XDZS_TTS_ALSA_DEVICE") or "").strip()
    if forced.lower() in ("", "auto", "pnp", "discover"):
        return discovered or "default"
    if discovered:
        if forced == discovered:
            return forced
        print(
            "[tts-http] ALSA_DEVICE=%s 过期（非当前 PnP），改用 %s" % (forced, discovered),
            flush=True,
        )
        return discovered
    return forced


def _resolve_camera_capture() -> str:
    """Xitech USB Camera 上的 USB Audio 采集。"""
    forced = (os.environ.get("XDZS_TTS_CAMERA_CAPTURE") or "").strip()
    if forced:
        return forced
    return _find_card_plughw("USB Camera", "Xitech", default="plughw:0,0")


def list_mic_sources() -> dict:
    """可切换的 MIC 采集源（播报设备单独列出）。"""
    board_dev = _resolve_pnp_plughw()
    cam_dev = _resolve_camera_capture()
    text = _asound_cards_text()
    board_ok = ("PnP" in text) or ("Solid State" in text) or ("Device" in text and "USB" in text)
    cam_ok = ("USB Camera" in text) or ("Xitech" in text) or ("Camera" in text)
    sources = [
        {
            "id": "board",
            "label": "音频板 MIC-R（USB PnP）",
            "device": board_dev,
            "present": bool(board_ok),
            "hint": "现行默认；与喇叭同卡",
        },
        {
            "id": "camera",
            "label": "USB 相机麦（Xitech）",
            "device": cam_dev,
            "present": bool(cam_ok),
            "hint": "镜头侧麦；播报仍走音频板",
        },
    ]
    with _capture_source_lock:
        cur = _capture_source_id
    return {
        "ok": True,
        "captureSource": cur,
        "captureDevice": _resolve_capture_device(),
        "playbackDevice": _resolve_pnp_plughw(),
        "sources": sources,
    }


def set_mic_source(source_id: str, persist_prefs: bool = True) -> dict:
    """切换采集源；常听开启时会重启采音线程以换设备。"""
    global _capture_source_id
    sid = str(source_id or "").strip().lower()
    if sid in ("pnp", "board_mic", "mic_r"):
        sid = "board"
    if sid in ("cam", "usb_camera", "xitech"):
        sid = "camera"
    if sid not in ("board", "camera"):
        return {"ok": False, "error": "source must be board|camera"}
    info = list_mic_sources()
    matched = None
    for s in info.get("sources") or []:
        if s.get("id") == sid:
            matched = s
            break
    if matched and not matched.get("present"):
        return {"ok": False, "error": "source not present: %s" % sid, **info}
    with _capture_source_lock:
        _capture_source_id = sid
    if persist_prefs:
        try:
            from voice_audio import apply as va_apply

            va_apply({"captureSource": sid}, persist=True)
        except Exception:
            pass
    # 常听换源：停再开
    w = _live_asr()
    live = None
    if w:
        st = w.status()
        if st.get("enabled"):
            w.set_enabled(False)
            live = w.set_enabled(True)
        else:
            live = st
    out = list_mic_sources()
    out["liveAsr"] = live
    return out


# 机载改参后待 Agent 上行 event/voiceAudio（跨进程：调试台→:8020→Agent 轮询）
_voice_audio_changed_lock = threading.Lock()
_voice_audio_changed_seq = 0
_voice_audio_changed_snap = None  # type: ignore


def _mark_voice_audio_changed(snap: dict) -> None:
    """落盘成功后挂待同步快照，供 Agent 拉走并上行平台落库。"""
    global _voice_audio_changed_seq, _voice_audio_changed_snap
    if not isinstance(snap, dict):
        return
    # 只带偏好字段，去掉 liveAsr/micSources 等大块
    keys = (
        "captureSource",
        "digitalGain",
        "micCapturePct",
        "ttsVolume",
        "ttsSpeaker",
        "liveAsrEnabled",
        "voiceControlEnabled",
        "wakeWord",
        "wakeAliases",
        "wakeSessionSec",
        "micDenoiseEnabled",
        "micDenoiseStrength",
        "intentBackend",
        "ollamaModel",
        "ollamaUrl",
        "ollamaTimeoutSec",
    )
    body = {k: snap.get(k) for k in keys if k in snap}
    with _voice_audio_changed_lock:
        _voice_audio_changed_seq += 1
        _voice_audio_changed_snap = {
            "seq": _voice_audio_changed_seq,
            "tsMs": int(time.time() * 1000),
            "params": body,
        }


def take_voice_audio_changed(since_seq: int = 0) -> dict:
    """Agent 轮询：有更新则返回快照并清除；无则 changed=false。"""
    global _voice_audio_changed_snap
    with _voice_audio_changed_lock:
        cur = _voice_audio_changed_snap
        if not cur or int(cur.get("seq") or 0) <= int(since_seq or 0):
            return {"ok": True, "changed": False, "seq": int(since_seq or 0)}
        out = {
            "ok": True,
            "changed": True,
            "seq": cur.get("seq"),
            "tsMs": cur.get("tsMs"),
            "params": cur.get("params") or {},
        }
        _voice_audio_changed_snap = None
        return out


def apply_voice_audio_params(payload=None, persist=True) -> dict:
    """应用语音/音频偏好：采集源 + 增益 + 语音控制/常听开关。"""
    try:
        from voice_audio import apply as va_apply, snapshot as va_snapshot
    except Exception as exc:
        return {"ok": False, "error": "voice_audio module: %s" % exc}
    ok, msg, snap = va_apply(payload or {}, persist=bool(persist))
    if not ok:
        return {"ok": False, "error": msg, **(snap or {})}
    # 同步采集源（不再二次落盘，避免递归）
    try:
        set_mic_source(str(snap.get("captureSource") or "board"), persist_prefs=False)
    except Exception as exc:
        snap["captureApplyError"] = str(exc)[:120]
    # 同步音色
    try:
        snap["ttsSpeakerApplied"] = _apply_tts_speaker(int(snap.get("ttsSpeaker")))
    except Exception as exc:
        snap["ttsSpeakerApplyError"] = str(exc)[:120]
    # 常听：须 voiceControlEnabled ∧ liveAsrEnabled
    want_live = bool(snap.get("effectiveLiveAsr"))
    w = _live_asr()
    live = None
    if w:
        try:
            live = w.set_enabled(want_live)
        except Exception as exc:
            live = {"error": str(exc)[:120]}
    snap = va_snapshot()
    snap["ok"] = True
    snap["liveAsr"] = live
    snap["micSources"] = list_mic_sources()
    # 落盘成功 → 挂变更，供 Agent 上行平台双向同步
    if persist:
        try:
            _mark_voice_audio_changed(snap)
        except Exception:
            pass
    return snap


def _voice_control_allows_live() -> bool:
    try:
        from voice_audio import snapshot as va_snapshot

        return bool(va_snapshot().get("voiceControlEnabled"))
    except Exception:
        return True  # 未装偏好模块时不拦调试


def _resolve_capture_device() -> str:
    """录音/常听/回声录：按当前采集源。"""
    forced = (os.environ.get("XDZS_TTS_CAPTURE_DEVICE") or "").strip()
    if forced:
        return forced
    with _capture_source_lock:
        sid = _capture_source_id
    if sid == "camera":
        return _resolve_camera_capture()
    return _resolve_pnp_plughw()


def _card_num(device: str) -> str:
    card = "2"
    if ":" in device:
        try:
            card = device.split(":", 1)[1].split(",", 1)[0]
        except Exception:
            pass
    return card


def _boost_hw_volume(
    device: str,
    speaker_pct: float = 100.0,
    mic_capture_pct: float = 80.0,
) -> None:
    """抬 Speaker（仅音频板）；MIC 只开 Capture，严禁开 Mic Playback（硬件侧听会啸叫）。"""
    card = _card_num(device)
    sp = int(round(max(0.0, min(100.0, float(speaker_pct)))))
    mc = int(round(max(0.0, min(100.0, float(mic_capture_pct)))))
    play_card = _card_num(_resolve_pnp_plughw())
    # 喇叭永远在 PnP 卡上
    cmds = [
        ["amixer", "-c", play_card, "set", "Speaker", "%d%%" % sp, "unmute"],
        ["amixer", "-c", play_card, "sset", "Mic", "playback", "0%", "mute"],
    ]
    # 采集卡：PnP 有 Mic capture；相机卡控件名可能不同，失败忽略
    cmds.append(["amixer", "-c", card, "sset", "Mic", "capture", "%d%%" % mc, "unmute"])
    if card == play_card:
        cmds.append(["amixer", "-c", card, "sset", "Mic", "playback", "0%", "mute"])
    for args in cmds:
        try:
            subprocess.run(args, timeout=3, capture_output=True)
        except Exception:
            pass


def stop_audio() -> dict:
    """打断 aplay/arecord，并关掉 Mic Playback 防啸叫。常听仍 enabled 时会自行重开 arecord。"""
    _pause_live_asr(1.5)
    killed = []
    for name in ("aplay", "arecord", "pw-play", "paplay"):
        try:
            r = subprocess.run(["pkill", "-9", name], timeout=2, capture_output=True)
            if r.returncode == 0:
                killed.append(name)
        except Exception:
            pass
    device = _resolve_pnp_plughw()
    card = _card_num(device)
    try:
        subprocess.run(
            ["amixer", "-c", card, "sset", "Mic", "playback", "0%", "mute"],
            timeout=3,
            capture_output=True,
        )
    except Exception:
        pass
    live = None
    w = _live_asr()
    if w:
        live = w.status()
    return {"ok": True, "killed": killed, "micPlayback": "muted", "liveAsr": live}


def _apply_wav_gain(path: Path, gain: float) -> None:
    """就地放大 s16 WAV（硬限幅；回声等仍可用）。"""
    _apply_wav_gain_soft(path, gain, soft=False)


def _apply_wav_gain_soft(path: Path, gain: float, soft: bool = True) -> None:
    """就地放大 s16 WAV；soft=True 时按增益分段限幅，避免 100% 整段进 tanh 发糊/破音。

    - gain≤1：线性缩放；仅对越界尖峰做轻软限（drive≈1.05）
    - gain>1：增强后用中等 soft（drive≈1.15），再硬夹
    """
    g = float(gain)
    if abs(g - 1.0) < 0.02 and not soft:
        return
    import wave
    import array

    with wave.open(str(path), "rb") as wf:
        params = wf.getparams()
        raw = wf.readframes(wf.getnframes())
    if params.sampwidth != 2:
        return
    samples = array.array("h")
    samples.frombytes(raw)
    for i, s in enumerate(samples):
        x = (float(s) / 32768.0) * g
        if soft:
            if g > 1.0:
                x = _soft_limit_f(x, drive=1.15)
            elif abs(x) > 0.98:
                x = _soft_limit_f(x, drive=1.05)
        if x > 1.0:
            x = 1.0
        elif x < -1.0:
            x = -1.0
        samples[i] = int(x * 32767.0)
    with wave.open(str(path), "wb") as wf:
        wf.setparams(params)
        wf.writeframes(samples.tobytes())


def _playback_soft_gain(volume: float, digital_gain: float) -> float:
    """UI 音量 → 单次软增益。业务端/调试台同一口径。

    - 0～100%（volume≤1）：纯线性，**不**乘 digitalGain；并留约 8% 头余（×0.92），
      减轻 AISHELL3 满幅合成在喇叭端的破音
    - 100～200%：从 0.92 升到 min(digitalGain, 2.8)，再由软限幅收尖峰
    """
    vol = max(0.0, min(2.0, float(volume)))
    dig = max(1.0, min(8.0, float(digital_gain)))
    headroom = 0.92
    if vol <= 1.0:
        return vol * headroom
    boost_top = min(2.8, dig)
    return headroom + (boost_top - headroom) * (vol - 1.0)


def _play_wav_alsa(
    path: Path,
    speaker_pct: float = 100.0,
    mic_capture_pct: float = 80.0,
) -> None:
    env = _play_env()
    device = _resolve_pnp_plughw()
    _boost_hw_volume(device, speaker_pct=speaker_pct, mic_capture_pct=mic_capture_pct)
    # 只走解析到的 PnP；勿再硬编码 plughw:2,0（易打到 HDA/Dummy）
    cmds = [
        ["aplay", "-D", device, "-q", str(path)],
    ]
    # Dummy sink 时 pw-play 会吞音频仍返回 0，必须跳过
    if not _default_sink_is_dummy(env):
        cmds.append(["pw-play", str(path)])
    cmds.append(["aplay", "-q", str(path)])
    errors = []
    for cmd in cmds:
        try:
            r = subprocess.run(cmd, env=env, timeout=60, capture_output=True)
            if r.returncode == 0:
                print("[tts-http] play via %s" % " ".join(cmd[:3]), flush=True)
                return
            err = (r.stderr or b"").decode("utf-8", "replace").strip()
            errors.append("%s -> rc=%s %s" % (" ".join(cmd), r.returncode, err[:200]))
        except Exception as exc:
            errors.append("%s -> %s" % (" ".join(cmd), exc))
    raise RuntimeError("alsa playback failed: " + " | ".join(errors))


def _play_wav_p4(path: Path, volume: float) -> dict:
    """经串口把 PCM 交给 ESP32-P4（ES8311/扩展卡）。"""
    bridge_dir = Path(__file__).resolve().parent.parent / "p4_tts_bridge"
    # 安装后常见：services/tts_http 旁无 p4_tts_bridge，允许 env 指定
    alt = Path(
        os.environ.get("XDZS_P4_BRIDGE_DIR")
        or "/home/jetson/robot/services/p4_tts_bridge"
    )
    for d in (
        bridge_dir,
        alt,
        Path("/home/jetson/robot/services/p4_tts_bridge"),
        Path("/home/jetson/robot/services/tts_http/p4_tts_bridge"),
        Path("/home/jetson/robot/p4_tts_bridge"),  # 旧布局兼容
    ):
        sink_py = d / "jetson_sink.py"
        if sink_py.is_file():
            if str(d) not in sys.path:
                sys.path.insert(0, str(d))
            break
    else:
        raise RuntimeError("p4_tts_bridge/jetson_sink.py not found")
    import jetson_sink  # type: ignore

    meta = jetson_sink.play_wav_file(str(path), volume=volume)
    print("[tts-http] play via p4_uart %s" % (meta.get("port") or ""), flush=True)
    return meta if isinstance(meta, dict) else {"via": "p4_uart"}


def _play_wav(path: Path, volume: float = 0.8) -> dict:
    sink = _tts_sink()
    meta = {"sink": sink}
    errors = []
    if sink in ("p4", "both"):
        try:
            meta.update(_play_wav_p4(path, volume))
            meta["played_p4"] = True
            if sink == "p4":
                return meta
        except Exception as exc:
            errors.append("p4:" + str(exc)[:160])
            if sink == "p4":
                raise RuntimeError("p4 playback failed: " + " | ".join(errors))
    if sink in ("alsa", "both", ""):
        try:
            _play_wav_alsa(path)
            meta["played_alsa"] = True
            return meta
        except Exception as exc:
            errors.append("alsa:" + str(exc)[:160])
    raise RuntimeError("playback failed: " + " | ".join(errors))


def play_text(text: str, volume: float = 0.8, speaker=None) -> dict:
    text = (text or "").strip()
    if not text:
        return {"played": False, "error": "text required"}
    if len(text) > 200:
        text = text[:200]
    # 单次试听可覆盖音色；并写回运行态，避免下次仍用旧 sid
    if speaker is not None:
        sid = _apply_tts_speaker(int(speaker))
        try:
            from voice_audio import apply as va_apply

            va_apply({"ttsSpeaker": sid}, persist=True)
        except Exception:
            pass
    else:
        sid = _current_tts_speaker()
        _apply_tts_speaker(sid)
    _pause_live_asr(max(2.0, min(12.0, 0.4 * len(text) + 1.5)))
    dig = _digital_gain()
    # 未显式传 volume 时用机载偏好 ttsVolume（业务/调试台权威）
    if volume is None:
        try:
            from voice_audio import ensure_loaded

            volume = float(ensure_loaded().get("ttsVolume"))
        except Exception:
            volume = 1.0
    try:
        vol_in = float(volume)
    except Exception:
        vol_in = 1.0
    vol_in = max(0.0, min(2.0, vol_in))
    soft_gain = _playback_soft_gain(vol_in, dig)
    with _play_lock:
        fd, tmp = tempfile.mkstemp(prefix="xdzs_tts_", suffix=".wav")
        os.close(fd)
        path = Path(tmp)
        try:
            # 合成用单位音量；响度一次软限幅，避免 volume×digitalGain 双重硬削波
            dur = _synthesize_wav(text, 1.0, path, speaker=sid)
            _apply_wav_gain_soft(path, soft_gain, soft=True)
            meta = _play_wav(path, min(1.0, vol_in) if vol_in > 0 else 0.8)
            out = {
                "played": True,
                "duration_s": round(dur, 3),
                "engine": "aishell3",
                "ttsSpeaker": sid,
                "sink": _tts_sink(),
                "alsaDevice": _resolve_pnp_plughw(),
                "digitalGain": dig,
                "volume": vol_in,
                "softGain": round(soft_gain, 3),
            }
            if isinstance(meta, dict):
                if meta.get("via"):
                    out["via"] = meta.get("via")
                if meta.get("port"):
                    out["p4Port"] = meta.get("port")
            return out
        except Exception as exc:
            return {"played": False, "error": str(exc), "sink": _tts_sink()}
        finally:
            try:
                path.unlink(missing_ok=True)
            except Exception:
                pass


def mic_echo(
    seconds: float = 3.0,
    gain: float = 0.0,
    mic_capture: float = 100.0,
    volume: float = 1.0,
) -> dict:
    """录一段 PnP MIC 再原路播放（回声测试）。

    gain: 录完后数字放大（默认取环境增益，回声可到 ×8）
    mic_capture: ALSA Mic Capture 百分比（只开采集，不开侧听）
    volume: 回放音量 0~1 → Speaker %
    """
    try:
        sec = float(seconds)
    except Exception:
        sec = 3.0
    sec = max(1.0, min(8.0, sec))
    _pause_live_asr(sec + 4.0)
    # 回声默认比 TTS 再抬一点：MIC 常偏小
    if gain and float(gain) > 0:
        dig = float(gain)
    else:
        dig = max(_digital_gain(), 3.5)
    dig = max(0.5, min(8.0, dig))
    try:
        mic_cap = float(mic_capture) if mic_capture is not None else 100.0
    except Exception:
        mic_cap = 100.0
    mic_cap = max(10.0, min(100.0, mic_cap))
    try:
        vol = float(volume) if volume is not None else 1.0
    except Exception:
        vol = 1.0
    vol = max(0.0, min(1.0, vol))
    speaker_pct = max(10.0, min(100.0, vol * 100.0)) if vol > 0 else 0.0
    device = _resolve_capture_device()
    play_dev = _resolve_pnp_plughw()
    _boost_hw_volume(device, speaker_pct=speaker_pct or 100.0, mic_capture_pct=mic_cap)
    with _play_lock:
        fd, tmp = tempfile.mkstemp(prefix="xdzs_mic_", suffix=".wav")
        os.close(fd)
        path = Path(tmp)
        try:
            rec = subprocess.run(
                [
                    "arecord",
                    "-D",
                    device,
                    "-f",
                    "S16_LE",
                    "-r",
                    "16000",
                    "-c",
                    "1",
                    "-d",
                    str(int(round(sec))),
                    str(path),
                ],
                timeout=sec + 5,
                capture_output=True,
            )
            if rec.returncode != 0 or not path.is_file() or path.stat().st_size < 1000:
                err = (rec.stderr or b"").decode("utf-8", "replace")[:160]
                return {
                    "ok": False,
                    "error": err or "arecord failed",
                    "device": device,
                }
            denoise_info = {}
            try:
                from mic_denoise import denoise_wav_file

                denoise_info = denoise_wav_file(path)
            except Exception as exc:
                denoise_info = {"ok": False, "error": str(exc)[:80]}
            # 数字增益后再按 volume 软缩放（与 Speaker 双通道）
            soft = dig * max(0.15, vol)
            _apply_wav_gain(path, soft)
            _play_wav_alsa(path, speaker_pct=speaker_pct or 100.0, mic_capture_pct=mic_cap)
            with _capture_source_lock:
                sid = _capture_source_id
            return {
                "ok": True,
                "device": device,
                "playbackDevice": play_dev,
                "captureSource": sid,
                "seconds": sec,
                "digitalGain": dig,
                "softGain": round(soft, 2),
                "micCapture": mic_cap,
                "volume": vol,
                "speakerPct": speaker_pct,
                "bytes": path.stat().st_size,
                "denoise": denoise_info.get("backend") if denoise_info.get("denoise") else False,
            }
        except Exception as exc:
            return {"ok": False, "error": str(exc), "device": device}
        finally:
            try:
                path.unlink(missing_ok=True)
            except Exception:
                pass


def mic_asr(
    seconds: float = 3.0,
    gain: float = 0.0,
    mic_capture: float = 100.0,
    speak_back: bool = False,
    volume: float = 0.8,
) -> dict:
    """V0：录 MIC → SenseVoice 转写；可选 TTS 复述。不上控车。"""
    try:
        sec = float(seconds)
    except Exception:
        sec = 3.0
    sec = max(1.0, min(12.0, sec))
    if gain and float(gain) > 0:
        dig = float(gain)
    else:
        dig = max(_digital_gain(), 2.0)
    dig = max(0.5, min(8.0, dig))
    try:
        mic_cap = float(mic_capture) if mic_capture is not None else 100.0
    except Exception:
        mic_cap = 100.0
    mic_cap = max(10.0, min(100.0, mic_cap))
    device = _resolve_capture_device()
    script = _asr_script()
    if not script.is_file():
        return {"ok": False, "error": "asr_infer.py missing", "device": device}
    with _play_lock:
        fd, tmp = tempfile.mkstemp(prefix="xdzs_asr_", suffix=".wav")
        os.close(fd)
        path = Path(tmp)
        try:
            rec = _record_wav(path, sec, device, mic_capture=mic_cap)
            if not rec.get("ok"):
                return rec
            denoise_info = {}
            try:
                from mic_denoise import denoise_wav_file

                denoise_info = denoise_wav_file(path)
            except Exception:
                denoise_info = {}
            if dig and abs(dig - 1.0) >= 0.05:
                _apply_wav_gain(path, dig)
            py = _asr_python()
            # 冷启模型可能十几秒；放宽超时
            proc = subprocess.run(
                [py, str(script), str(path)],
                timeout=max(90.0, sec + 60.0),
                capture_output=True,
            )
            raw_out = (proc.stdout or b"").decode("utf-8", "replace").strip()
            raw_err = (proc.stderr or b"").decode("utf-8", "replace").strip()
            data = {}
            try:
                # 取最后一行 JSON（模型加载日志可能打到 stdout）
                line = raw_out.splitlines()[-1] if raw_out else "{}"
                data = json.loads(line)
            except Exception:
                data = {
                    "ok": False,
                    "error": (raw_err or raw_out or "asr no json")[:240],
                }
            if not isinstance(data, dict):
                data = {"ok": False, "error": "asr bad response"}
            with _capture_source_lock:
                sid = _capture_source_id
            out = {
                "ok": bool(data.get("ok")),
                "device": device,
                "captureSource": sid,
                "seconds": sec,
                "digitalGain": dig,
                "micCapture": mic_cap,
                "text": str(data.get("text") or ""),
                "engine": data.get("engine") or "SenseVoice",
                "model": data.get("model"),
                "elapsedMs": data.get("elapsedMs"),
                "asrHint": data.get("error") if not data.get("ok") else None,
                "denoise": denoise_info.get("backend") if denoise_info.get("denoise") else False,
            }
            if data.get("error") and not out.get("ok"):
                out["error"] = str(data.get("error"))[:240]
            if speak_back and out.get("ok") and out.get("text"):
                try:
                    vol = float(volume) if volume is not None else 0.8
                except Exception:
                    vol = 0.8
                # 锁内再调 play_text 会死锁；此处只合成标记，外层 speak
                out["speakBackQueued"] = True
                out["_speakText"] = out["text"]
                out["_speakVol"] = max(0.0, min(1.0, vol))
            return out
        except subprocess.TimeoutExpired:
            return {"ok": False, "error": "asr timeout", "device": device}
        except Exception as exc:
            return {"ok": False, "error": str(exc)[:240], "device": device}
        finally:
            try:
                path.unlink(missing_ok=True)
            except Exception:
                pass


def asr_once(
    seconds: float = 3.0,
    gain: float = 0.0,
    mic_capture: float = 100.0,
    speak_back: bool = False,
    volume: float = 0.8,
) -> dict:
    """对外入口：转写；speak_back 时在锁外 TTS 复述。"""
    try:
        sec_pause = float(seconds) + 2.0
    except Exception:
        sec_pause = 5.0
    _pause_live_asr(sec_pause)
    result = mic_asr(
        seconds=seconds,
        gain=gain,
        mic_capture=mic_capture,
        speak_back=speak_back,
        volume=volume,
    )
    speak_text = result.pop("_speakText", None) if isinstance(result, dict) else None
    speak_vol = result.pop("_speakVol", 0.8) if isinstance(result, dict) else 0.8
    if speak_back and speak_text:
        try:
            tts = play_text(str(speak_text)[:200], float(speak_vol))
            result["speakBack"] = bool(tts.get("played"))
            if tts.get("error"):
                result["speakBackError"] = str(tts.get("error"))[:120]
        except Exception as exc:
            result["speakBack"] = False
            result["speakBackError"] = str(exc)[:120]
    return result


class Handler(BaseHTTPRequestHandler):
    """最小 HTTP 面，匹配 Agent healthz / tts/play。"""

    def log_message(self, fmt, *args):
        sys.stderr.write("[tts-http] %s - %s\n" % (self.address_string(), fmt % args))

    def _send(self, code: int, obj: dict):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/healthz", "/robot_platform/tts/health"):
            try:
                _load_tts()
                env = _play_env()
                dummy = _default_sink_is_dummy(env)
                alsa = _resolve_pnp_plughw()
                sink = _tts_sink()
                gain = _digital_gain()
                # 喇叭硬件本身无枚举 API；此处只报告播报通路偏好，真有声须试听确认
                if sink in ("p4", "both"):
                    audio_hint = "sink=%s · Jetson→P4 串口 PCM（ES8311）" % sink
                elif dummy:
                    audio_hint = "Dummy sink（易假成功无声）· 优先 " + alsa
                else:
                    audio_hint = "USB PnP %s · gain×%.1f" % (alsa, gain)
                asr = _asr_probe()
                live = None
                w = _live_asr()
                if w:
                    live = w.status()
                self._send(
                    200,
                    {
                        "status": "ok",
                        "engine": "aishell3",
                        "ready": True,
                        "audioOk": (False if dummy and sink == "alsa" else None),
                        "audioHint": audio_hint,
                        "alsaDevice": alsa,
                        "digitalGain": gain,
                        "ttsSink": sink,
                        "ttsSpeaker": _current_tts_speaker(),
                        "asrReady": asr.get("asrReady"),
                        "asrHint": asr.get("asrHint"),
                        "liveAsr": live,
                        "micSources": list_mic_sources(),
                        "note": "喇叭在位无法纯软识别；以试听为准；ASR=V0/V0.5 常听不控",
                    },
                )
            except Exception as exc:
                self._send(503, {"status": "error", "error": str(exc)})
            return
        if path in (
            "/robot_platform/tts/mic-sources",
            "/mic-sources",
        ):
            self._send(200, list_mic_sources())
            return
        if path in (
            "/robot_platform/tts/voice-audio/params",
            "/voice-audio/params",
        ):
            try:
                from voice_audio import snapshot as va_snapshot

                out = va_snapshot()
                out["ok"] = True
                out["micSources"] = list_mic_sources()
                w = _live_asr()
                if w:
                    out["liveAsr"] = w.status()
                self._send(200, out)
            except Exception as exc:
                self._send(503, {"ok": False, "error": str(exc)[:200]})
            return
        if path in (
            "/robot_platform/tts/voice-audio/changed",
            "/voice-audio/changed",
        ):
            # Agent 轮询机载改参 → 上行 event/voiceAudio
            since = 0
            try:
                if "?" in self.path:
                    from urllib.parse import parse_qs, urlparse

                    q = parse_qs(urlparse(self.path).query or "")
                    since = int((q.get("since") or ["0"])[0] or 0)
            except Exception:
                since = 0
            self._send(200, take_voice_audio_changed(since))
            return
        if path in (
            "/robot_platform/tts/live-asr",
            "/robot_platform/tts/live-asr/status",
            "/live-asr",
            "/live-asr/status",
        ):
            w = _live_asr()
            if not w:
                self._send(503, {"ok": False, "error": "live_asr unavailable"})
                return
            self._send(200, {"ok": True, **w.status()})
            return
        if path in (
            "/robot_platform/tts/live-asr/recent",
            "/live-asr/recent",
        ):
            w = _live_asr()
            if not w:
                self._send(503, {"ok": False, "error": "live_asr unavailable"})
                return
            qs = {}
            if "?" in self.path:
                from urllib.parse import parse_qs

                qs = parse_qs(self.path.split("?", 1)[1])
            since_ms = 0
            limit = 20
            try:
                since_ms = int((qs.get("sinceMs") or qs.get("since_ms") or ["0"])[0])
            except Exception:
                since_ms = 0
            try:
                limit = int((qs.get("limit") or ["20"])[0])
            except Exception:
                limit = 20
            items = w.recent(since_ms=since_ms, limit=limit)
            self._send(
                200,
                {"ok": True, "items": items, "count": len(items), **w.status()},
            )
            return
        self._send(404, {"error": "not found"})

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            data = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            self._send(400, {"ok": False, "error": "invalid json"})
            return
        if path in (
            "/robot_platform/tts/mic-sources",
            "/mic-sources",
            "/robot_platform/tts/mic-source",
        ):
            sid = data.get("source") or data.get("captureSource") or data.get("id")
            if sid is None and data.get("action") in ("list", "status", None, ""):
                self._send(200, list_mic_sources())
                return
            if sid is None:
                self._send(400, {"ok": False, "error": "need source=board|camera"})
                return
            self._send(200, set_mic_source(str(sid)))
            return
        if path in (
            "/robot_platform/tts/live-asr",
            "/live-asr",
        ):
            w = _live_asr()
            if not w:
                self._send(503, {"ok": False, "error": "live_asr unavailable"})
                return
            action = str(data.get("action") or "").strip().lower()
            if "enabled" in data:
                enabled = bool(data.get("enabled"))
            elif action in ("start", "on", "enable"):
                enabled = True
            elif action in ("stop", "off", "disable"):
                enabled = False
            elif action in ("status", ""):
                self._send(200, {"ok": True, **w.status()})
                return
            else:
                self._send(400, {"ok": False, "error": "need enabled or action start|stop"})
                return
            if enabled and not _voice_control_allows_live():
                self._send(
                    403,
                    {
                        "ok": False,
                        "error": "voiceControlEnabled=false（请先开业务语音控制）",
                        "voiceControlEnabled": False,
                    },
                )
                return
            st = w.set_enabled(enabled)
            # 调试台手动开常听时，同步偏好 liveAsrEnabled（仍受总开关约束）
            try:
                from voice_audio import apply as va_apply

                va_apply({"liveAsrEnabled": bool(enabled)}, persist=True)
            except Exception:
                pass
            self._send(200, {"ok": True, **st})
            return
        if path in (
            "/robot_platform/tts/voice-audio/params",
            "/voice-audio/params",
        ):
            self._send(200, apply_voice_audio_params(data, persist=True))
            return
        if path in (
            "/robot_platform/tts/voice-intent",
            "/voice-intent",
        ):
            # 调试注入：默认 bypassWake，便于刀①
            text = str(data.get("text") or data.get("utterance") or "").strip()
            if not text:
                self._send(400, {"ok": False, "error": "need text"})
                return
            bypass = data.get("bypassWake")
            if bypass is None:
                bypass = data.get("bypass_wake")
            if bypass is None:
                bypass = True
            try:
                from voice_control import clear_arm, handle_utterance

                if data.get("clearArm") or data.get("clear_arm"):
                    clear_arm()
                result = handle_utterance(text, bypass_wake=bool(bypass))
                # 同步写入近窗，便于调试台看见
                w = _live_asr()
                if w is not None:
                    try:
                        entry = {
                            "tsMs": int(time.time() * 1000),
                            "text": text[:200],
                            "engine": "voice-intent-inject",
                            "injected": True,
                        }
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
                            if k in result:
                                entry[k] = result[k]
                        with w._lock:
                            w._recent.append(entry)
                            w._utterance_count += 1
                    except Exception:
                        pass
                self._send(200, {"ok": True, "text": text, **result})
            except Exception as exc:
                self._send(500, {"ok": False, "error": str(exc)[:200]})
            return
        if path in (
            "/robot_platform/tts/stop",
            "/robot_platform/audio/stop",
            "/audio/stop",
        ):
            self._send(200, stop_audio())
            return
        if path in (
            "/robot_platform/tts/mic-echo",
            "/robot_platform/audio/mic-echo",
            "/mic-echo",
        ):
            try:
                seconds = float(data.get("seconds") if data.get("seconds") is not None else 3)
            except Exception:
                seconds = 3.0
            try:
                gain = float(data.get("gain") if data.get("gain") is not None else 0)
            except Exception:
                gain = 0.0
            try:
                mic_capture = float(
                    data.get("micCapture")
                    if data.get("micCapture") is not None
                    else data.get("mic_capture")
                    if data.get("mic_capture") is not None
                    else 100
                )
            except Exception:
                mic_capture = 100.0
            try:
                volume = float(data.get("volume") if data.get("volume") is not None else 1.0)
            except Exception:
                volume = 1.0
            result = mic_echo(seconds, gain, mic_capture=mic_capture, volume=volume)
            self._send(200 if result.get("ok") else 500, result)
            return
        if path in (
            "/robot_platform/tts/asr",
            "/robot_platform/audio/asr",
            "/asr",
            "/robot_platform/tts/mic-asr",
        ):
            try:
                seconds = float(data.get("seconds") if data.get("seconds") is not None else 3)
            except Exception:
                seconds = 3.0
            try:
                gain = float(data.get("gain") if data.get("gain") is not None else 0)
            except Exception:
                gain = 0.0
            try:
                raw_mic = data.get("micCapture")
                if raw_mic is None:
                    raw_mic = data.get("mic_capture")
                mic_capture = float(raw_mic if raw_mic is not None else 100)
            except Exception:
                mic_capture = 100.0
            speak_back = bool(
                data.get("speakBack")
                or data.get("speak_back")
                or data.get("ttsReplay")
            )
            try:
                volume = float(data.get("volume") if data.get("volume") is not None else 0.8)
            except Exception:
                volume = 0.8
            result = asr_once(
                seconds=seconds,
                gain=gain,
                mic_capture=mic_capture,
                speak_back=speak_back,
                volume=volume,
            )
            self._send(200 if result.get("ok") else 500, result)
            return
        if path != "/robot_platform/tts/play":
            self._send(404, {"error": "not found"})
            return
        text = str(data.get("text") or "")
        try:
            volume = float(data.get("volume") if data.get("volume") is not None else 0.8)
        except Exception:
            volume = 0.8
        spk = data.get("ttsSpeaker")
        if spk is None:
            spk = data.get("speaker")
        if spk is None:
            spk = data.get("spkId")
        result = play_text(text, volume, speaker=spk)
        self._send(200 if result.get("played") else 500, result)


def main():
    try:
        _load_tts()
        print("[tts-http] AISHELL3 loaded from %s" % (TTS_WS / "models"), flush=True)
    except Exception:
        print("[tts-http] warn: model preload failed:\n%s" % traceback.format_exc(), flush=True)
    try:
        from voice_audio import load_from_disk

        snap = load_from_disk()
        apply_voice_audio_params(snap, persist=False)
        print(
            "[tts-http] voice_audio capture=%s voiceCtrl=%s live=%s wake=%s"
            % (
                snap.get("captureSource"),
                snap.get("voiceControlEnabled"),
                snap.get("liveAsrEnabled"),
                snap.get("wakeWord"),
            ),
            flush=True,
        )
    except Exception as exc:
        print("[tts-http] voice_audio bootstrap: %s" % exc, flush=True)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print("[tts-http] listening on 0.0.0.0:%d" % PORT, flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
