# -*- coding: utf-8 -*-
"""机载 TTS 试听（与 MQTT cmd/tts → :8020 同源）。

宿主机 HTTP：`/robot_platform/tts/play`；健康探 `/healthz`。
喇叭是否真响只能靠试听确认（Dummy sink 时服务仍可能 ok）。
"""
from __future__ import print_function

import json
import os

try:
    import urllib.request
except Exception:  # pragma: no cover
    urllib = None
    urllib_request = None
else:
    urllib_request = urllib.request


def _tts_hosts():
    preferred = (os.environ.get("XDZS_TTS_HOST") or "").strip()
    hosts = []
    for h in (preferred, "127.0.0.1", "172.17.0.1"):
        if h and h not in hosts:
            hosts.append(h)
    return hosts


def play_tts(payload=None):
    """播报。返回 (ok, data_or_err)。"""
    src = payload if isinstance(payload, dict) else {}
    text = str(src.get("text") or "").strip()
    try:
        volume = float(src.get("volume") if src.get("volume") is not None else 0.8)
    except Exception:
        volume = 0.8
    if volume < 0:
        volume = 0.0
    # 允许至 2.0（200% 软件放大）；与 :8020 一致
    if volume > 2:
        volume = 2.0
    if not text:
        return False, "text required"
    if len(text) > 200:
        text = text[:200]
    if urllib_request is None:
        return False, "urllib_unavailable"
    last_err = ""
    payload_body = {"text": text, "volume": volume}
    spk = src.get("ttsSpeaker")
    if spk is None:
        spk = src.get("speaker")
    if spk is None:
        spk = src.get("spkId")
    if spk is not None:
        try:
            payload_body["ttsSpeaker"] = int(spk)
            payload_body["speaker"] = int(spk)
        except Exception:
            pass
    body = json.dumps(payload_body, ensure_ascii=False).encode("utf-8")
    for host in _tts_hosts():
        try:
            # 健康探活可选：失败/JSON 截断都不跳过 host（直接试 play）
            try:
                with urllib_request.urlopen(
                    "http://%s:8020/healthz" % host, timeout=2.0
                ) as resp:
                    code = int(getattr(resp, "status", 200) or 200)
                    raw_h = (resp.read(16384) or b"").decode("utf-8", "replace")
                if code >= 400:
                    last_err = "health_http_%s@%s" % (code, host)
            except Exception as e:
                last_err = "health_skip@%s:%s" % (host, str(e)[:40])
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/play" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(req, timeout=20.0) as resp:
                raw_b = resp.read(2048) or b"{}"
            raw = raw_b.decode("utf-8", "replace")
            data = {}
            try:
                data = json.loads(raw or "{}")
            except Exception:
                data = {}
            # 与 Agent 同口径：响应含 played 即视为成功
            played = (
                (isinstance(data, dict) and data.get("played") is True)
                or '"played":true' in raw.replace(" ", "")
                or "played" in raw
            )
            if isinstance(data, dict) and data.get("played") is False:
                played = False
                last_err = str(data.get("error") or data.get("msg") or "not played")[:160]
            if played:
                out = {
                    "host": host,
                    "text": text,
                    "volume": volume,
                    "played": True,
                }
                if isinstance(data, dict):
                    if data.get("audioHint"):
                        out["audioHint"] = str(data.get("audioHint"))[:80]
                    if data.get("via"):
                        out["via"] = str(data.get("via"))[:40]
                return True, out
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "tts unreachable"


def mic_echo(payload=None):
    """MIC 回声：宿主机 arecord→aplay（USB PnP）。返回 (ok, data_or_err)。"""
    src = payload if isinstance(payload, dict) else {}
    try:
        seconds = float(src.get("seconds") if src.get("seconds") is not None else 3)
    except Exception:
        seconds = 3.0
    try:
        gain = float(src.get("gain") if src.get("gain") is not None else 0)
    except Exception:
        gain = 0.0
    try:
        raw_mic = src.get("micCapture")
        if raw_mic is None:
            raw_mic = src.get("mic_capture")
        mic_capture = float(raw_mic if raw_mic is not None else 100)
    except Exception:
        mic_capture = 100.0
    try:
        volume = float(src.get("volume") if src.get("volume") is not None else 1.0)
    except Exception:
        volume = 1.0
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = json.dumps(
        {
            "seconds": seconds,
            "gain": gain,
            "micCapture": mic_capture,
            "volume": volume,
        },
        ensure_ascii=False,
    ).encode("utf-8")
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/mic-echo" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            # 录音+播放，超时放宽
            with urllib_request.urlopen(req, timeout=max(25.0, seconds + 15.0)) as resp:
                raw_b = resp.read(4096) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is True:
                data["host"] = host
                return True, data
            last_err = str(
                (data.get("error") if isinstance(data, dict) else None) or "mic-echo fail"
            )[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "mic-echo unreachable"


def stop_audio(payload=None):
    """停止播放/录音。返回 (ok, data_or_err)。"""
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = b"{}"
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/stop" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(req, timeout=5.0) as resp:
                raw_b = resp.read(2048) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "stop fail")[:120]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "stop unreachable"


def mic_asr(payload=None):
    """MIC → SenseVoice 转写（V0）。返回 (ok, data_or_err)。"""
    src = payload if isinstance(payload, dict) else {}
    try:
        seconds = float(src.get("seconds") if src.get("seconds") is not None else 3)
    except Exception:
        seconds = 3.0
    try:
        gain = float(src.get("gain") if src.get("gain") is not None else 0)
    except Exception:
        gain = 0.0
    try:
        raw_mic = src.get("micCapture")
        if raw_mic is None:
            raw_mic = src.get("mic_capture")
        mic_capture = float(raw_mic if raw_mic is not None else 100)
    except Exception:
        mic_capture = 100.0
    speak_back = bool(
        src.get("speakBack") or src.get("speak_back") or src.get("ttsReplay")
    )
    try:
        volume = float(src.get("volume") if src.get("volume") is not None else 0.8)
    except Exception:
        volume = 0.8
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = json.dumps(
        {
            "seconds": seconds,
            "gain": gain,
            "micCapture": mic_capture,
            "speakBack": speak_back,
            "volume": volume,
        },
        ensure_ascii=False,
    ).encode("utf-8")
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/asr" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(
                req, timeout=max(120.0, seconds + 90.0)
            ) as resp:
                raw_b = resp.read(8192) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is True:
                data["host"] = host
                return True, data
            last_err = str(
                (data.get("error") if isinstance(data, dict) else None)
                or (data.get("asrHint") if isinstance(data, dict) else None)
                or "asr fail"
            )[:240]
        except Exception as e:
            last_err = str(e)[:200]
            continue
    return False, last_err or "asr unreachable"


def live_asr_control(payload=None):
    """常听开关/状态。返回 (ok, data_or_err)。"""
    src = payload if isinstance(payload, dict) else {}
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = json.dumps(src, ensure_ascii=False).encode("utf-8")
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/live-asr" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(req, timeout=8.0) as resp:
                raw_b = resp.read(4096) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "live-asr fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "live-asr unreachable"


def live_asr_recent(payload=None):
    """常听近窗文本。返回 (ok, data_or_err)。"""
    src = payload if isinstance(payload, dict) else {}
    try:
        since_ms = int(src.get("sinceMs") if src.get("sinceMs") is not None else 0)
    except Exception:
        since_ms = 0
    try:
        limit = int(src.get("limit") if src.get("limit") is not None else 20)
    except Exception:
        limit = 20
    if urllib_request is None:
        return False, "urllib_unavailable"
    last_err = ""
    for host in _tts_hosts():
        try:
            url = (
                "http://%s:8020/robot_platform/tts/live-asr/recent?sinceMs=%s&limit=%s"
                % (host, since_ms, limit)
            )
            with urllib_request.urlopen(url, timeout=5.0) as resp:
                raw_b = resp.read(8192) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "live-asr recent fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "live-asr recent unreachable"


def voice_intent_inject(payload=None):
    """调试注入一句语音意图（默认 bypassWake）。返回 (ok, data_or_err)。"""
    src = payload if isinstance(payload, dict) else {}
    text = str(src.get("text") or src.get("utterance") or "").strip()
    if not text:
        return False, "need text"
    body_obj = {"text": text}
    if "bypassWake" in src:
        body_obj["bypassWake"] = bool(src.get("bypassWake"))
    elif "bypass_wake" in src:
        body_obj["bypassWake"] = bool(src.get("bypass_wake"))
    else:
        body_obj["bypassWake"] = True
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = json.dumps(body_obj, ensure_ascii=False).encode("utf-8")
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/voice-intent" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(req, timeout=25.0) as resp:
                raw_b = resp.read(8192) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "voice-intent fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "voice-intent unreachable"


def get_voice_audio_params(payload=None):
    """读语音/音频偏好（:8020）。"""
    if urllib_request is None:
        return False, "urllib_unavailable"
    last_err = ""
    for host in _tts_hosts():
        try:
            with urllib_request.urlopen(
                "http://%s:8020/robot_platform/tts/voice-audio/params" % host,
                timeout=6.0,
            ) as resp:
                raw_b = resp.read(8192) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "voice-audio get fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "voice-audio unreachable"


def set_voice_audio_params(payload=None):
    """写语音/音频偏好（含业务语音控制开关；:8020 落盘并热生效）。"""
    src = payload if isinstance(payload, dict) else {}
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = json.dumps(src, ensure_ascii=False).encode("utf-8")
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/voice-audio/params" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(req, timeout=20.0) as resp:
                raw_b = resp.read(8192) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "voice-audio set fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "voice-audio set unreachable"


def list_mic_sources(payload=None):
    """列出/查询 MIC 采集源。"""
    if urllib_request is None:
        return False, "urllib_unavailable"
    last_err = ""
    for host in _tts_hosts():
        try:
            with urllib_request.urlopen(
                "http://%s:8020/robot_platform/tts/mic-sources" % host, timeout=5.0
            ) as resp:
                raw_b = resp.read(4096) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "mic-sources fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "mic-sources unreachable"


def set_mic_source(payload=None):
    """切换 MIC 采集源 board|camera。"""
    src = payload if isinstance(payload, dict) else {}
    sid = src.get("source") or src.get("captureSource") or src.get("id") or "board"
    if urllib_request is None:
        return False, "urllib_unavailable"
    body = json.dumps({"source": sid}, ensure_ascii=False).encode("utf-8")
    last_err = ""
    for host in _tts_hosts():
        try:
            req = urllib_request.Request(
                "http://%s:8020/robot_platform/tts/mic-source" % host,
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib_request.urlopen(req, timeout=12.0) as resp:
                raw_b = resp.read(4096) or b"{}"
            data = json.loads(raw_b.decode("utf-8", "replace") or "{}")
            if isinstance(data, dict) and data.get("ok") is not False:
                data["host"] = host
                return True, data
            last_err = str((data or {}).get("error") or "set mic-source fail")[:160]
        except Exception as e:
            last_err = str(e)[:160]
            continue
    return False, last_err or "set mic-source unreachable"


def execute(action, payload=None):
    """dispatch 入口。返回 (ok, msg_or_data)。"""
    action = str(action or "").strip()
    if action in ("playTts", "tts.play", "tts"):
        return play_tts(payload or {})
    if action in ("micEcho", "tts.micEcho", "audio.micEcho"):
        return mic_echo(payload or {})
    if action in ("micAsr", "tts.asr", "audio.asr", "asr"):
        return mic_asr(payload or {})
    if action in ("listMicSources", "tts.listMicSources"):
        return list_mic_sources(payload or {})
    if action in ("setMicSource", "tts.setMicSource"):
        return set_mic_source(payload or {})
    if action in ("getVoiceAudioParams", "tts.getVoiceAudioParams"):
        return get_voice_audio_params(payload or {})
    if action in ("setVoiceAudioParams", "tts.setVoiceAudioParams"):
        return set_voice_audio_params(payload or {})
    if action in ("liveAsrStart", "tts.liveAsrStart"):
        return live_asr_control({"enabled": True})
    if action in ("liveAsrStop", "tts.liveAsrStop"):
        return live_asr_control({"enabled": False})
    if action in ("liveAsrStatus", "tts.liveAsrStatus"):
        return live_asr_control({"action": "status"})
    if action in ("liveAsrRecent", "tts.liveAsrRecent", "getLiveAsr"):
        return live_asr_recent(payload or {})
    if action in ("voiceIntentInject", "tts.voiceIntentInject", "voiceIntent"):
        return voice_intent_inject(payload or {})
    if action in ("stopAudio", "tts.stop", "audio.stop"):
        return stop_audio(payload or {})
    return False, "unknown_tts_action"
