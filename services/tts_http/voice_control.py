#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语音控制 V1/V1.5 执行器：唤醒门禁 + 意图 → 同内核（灯/急停/电量/状态）。

边界：
- 须 voiceControlEnabled；关总开关则跳过
- 唤醒词 / 会话窗 / 急停免唤醒；注入可 bypassWake
- 灯 → led_local.set_led；急停 → ros_prim_local.emergency_stop；播报 → play_text
- V1.5：intentBackend=hybrid|ollama 时规则未命中可调本机 Ollama（仅 JSON）；仍同一 _exec_intent
- 不直发 Nav2；导航类只 TTS 拒绝
"""
from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional

_lock = threading.RLock()
_armed_until = 0.0  # 单调时钟


def _ensure_agent_path() -> None:
    """宿主 :8020 进程可 import mqtt_agent 内核。"""
    roots = []
    env = os.environ.get("XDZS_MQTT_AGENT_PATH") or ""
    if env:
        roots.append(Path(env))
    roots.append(Path(os.environ.get("XDZS_TTS_ROOT", "/home/jetson/robot")) / "services" / "mqtt_agent")
    # 仓内相对路径（开发机）
    here = Path(__file__).resolve().parent
    roots.append(here.parent / "mqtt_agent")
    for d in roots:
        try:
            s = str(d.resolve())
        except Exception:
            s = str(d)
        if d.is_dir() and s not in sys.path:
            sys.path.insert(0, s)


def _prefs() -> Dict[str, Any]:
    try:
        from voice_audio import snapshot

        return snapshot()
    except Exception:
        return {
            "voiceControlEnabled": False,
            "wakeWord": "小智",
            "wakeAliases": ["你好小智", "嘿小智"],
            "wakeSessionSec": 8,
        }


def _arm(session_sec: float) -> None:
    global _armed_until
    sec = max(3.0, min(30.0, float(session_sec or 8)))
    with _lock:
        _armed_until = time.monotonic() + sec


def _is_armed() -> bool:
    with _lock:
        return time.monotonic() < _armed_until


def armed_remaining_sec() -> float:
    with _lock:
        return max(0.0, _armed_until - time.monotonic())


def _speak(text: str) -> Dict[str, Any]:
    """口语确认：音量走 voice_audio.ttsVolume（与业务/调试台同一偏好）。"""
    text = str(text or "").strip()
    if not text:
        return {"played": False, "skipped": True}
    try:
        from tts_http_bridge import play_text

        # volume=None → play_text 读机载 ttsVolume，勿写死 0.85
        return play_text(text[:120], volume=None)
    except Exception as exc:
        return {"played": False, "error": str(exc)[:160]}


def _docker_py_exec(code: str) -> Dict[str, Any]:
    """宿主 TTS venv 缺 websocket 时，进容器跑同内核（led/estop/电压）。"""
    import json as _json
    import subprocess

    ctr = os.environ.get("XDZS_ROS_CONTAINER", "robot_ros_humble")
    script = (
        "import json,sys\n"
        "sys.path.insert(0,'/home/ws/services/mqtt_agent')\n"
        + code
        + "\nprint(json.dumps(out, ensure_ascii=False))\n"
    )
    try:
        proc = subprocess.run(
            ["docker", "exec", ctr, "python3", "-c", script],
            capture_output=True,
            text=True,
            timeout=15,
        )
        raw = (proc.stdout or "").strip().splitlines()
        line = ""
        for cand in reversed(raw):
            if cand.startswith("{"):
                line = cand
                break
        data = _json.loads(line) if line else {}
        if proc.returncode != 0 and not data.get("ok"):
            err = (proc.stderr or proc.stdout or "docker_exec_fail")[:160]
            return {"ok": False, "error": err}
        return data if isinstance(data, dict) else {"ok": False, "error": "bad_docker_json"}
    except Exception as exc:
        return {"ok": False, "error": str(exc)[:160]}


def _set_led(on: bool) -> Dict[str, Any]:
    _ensure_agent_path()
    try:
        from mqtt_api import set_led

        ok, data = set_led({"on": bool(on)})
        if ok:
            return {"ok": True, "data": data if isinstance(data, dict) else {"raw": data}}
        err = str(data)[:160]
        # 宿主缺 websocket-client 时回退容器内核
        if "websocket" in err.lower() or "No module named" in err:
            on_lit = "True" if on else "False"
            return _docker_py_exec(
                "from mqtt_api import set_led\n"
                "ok,data=set_led({'on':%s})\n"
                "out={'ok':bool(ok),'data':data if isinstance(data,dict) else str(data)[:120]}\n"
                % on_lit
            )
        return {"ok": False, "error": err}
    except Exception as exc:
        err = str(exc)[:160]
        if "websocket" in err.lower() or "No module named" in err:
            on_lit = "True" if on else "False"
            return _docker_py_exec(
                "from mqtt_api import set_led\n"
                "ok,data=set_led({'on':%s})\n"
                "out={'ok':bool(ok),'data':data if isinstance(data,dict) else str(data)[:120]}\n"
                % on_lit
            )
        return {"ok": False, "error": err}


def _emergency_stop() -> Dict[str, Any]:
    _ensure_agent_path()
    try:
        from mqtt_api import ros_prim_local

        client = ros_prim_local.RosbridgeClient()
        hold_thread = None

        def zero():
            client.publish("/cmd_vel", "geometry_msgs/Twist", ros_prim_local.ZERO_TWIST)
            client.publish("/cmd_vel_nav", "geometry_msgs/Twist", ros_prim_local.ZERO_TWIST)

        def hold_sched(sec):
            nonlocal hold_thread
            hold_thread = threading.Thread(
                target=ros_prim_local.hold_zero,
                args=(zero, sec),
                name="voice-estop-hold",
                daemon=True,
            )
            hold_thread.start()

        try:
            ros_prim_local.emergency_stop(
                call_service=client.call_service,
                zero=zero,
                hold=hold_sched,
                hold_sec=2.5,
            )
            time.sleep(0.2)
            if hold_thread is not None:
                hold_thread.join(timeout=3.5)
            return {"ok": True, "msg": "estop_sent"}
        finally:
            try:
                client.close()
            except Exception:
                pass
    except Exception as exc:
        err = str(exc)[:160]
        if "websocket" in err.lower() or "No module named" in err:
            return _docker_py_exec(
                "import threading,time;from mqtt_api import ros_prim_local\n"
                "client=ros_prim_local.RosbridgeClient()\n"
                "hold_thread=None\n"
                "def zero():\n"
                "  client.publish('/cmd_vel','geometry_msgs/Twist',ros_prim_local.ZERO_TWIST)\n"
                "  client.publish('/cmd_vel_nav','geometry_msgs/Twist',ros_prim_local.ZERO_TWIST)\n"
                "def hold_sched(sec):\n"
                "  global hold_thread\n"
                "  hold_thread=threading.Thread(target=ros_prim_local.hold_zero,args=(zero,sec),daemon=True)\n"
                "  hold_thread.start()\n"
                "try:\n"
                "  ros_prim_local.emergency_stop(call_service=client.call_service,zero=zero,hold=hold_sched,hold_sec=2.5)\n"
                "  time.sleep(0.2)\n"
                "  if hold_thread is not None: hold_thread.join(timeout=3.5)\n"
                "  out={'ok':True,'msg':'estop_sent'}\n"
                "finally:\n"
                "  try: client.close()\n"
                "  except Exception: pass\n"
            )
        return {"ok": False, "error": err}


def _read_battery() -> Dict[str, Any]:
    """短订 /voltage，公式对齐 Agent：(V-10.5)/(12.6-10.5)*100。"""
    _ensure_agent_path()
    try:
        import json as _json

        import websocket

        url = os.environ.get("ROSBRIDGE_URL") or "ws://127.0.0.1:9090"
        ws = websocket.create_connection(url, timeout=3)
        try:
            sub_id = "voice_batt_%s" % int(time.time() * 1000)
            ws.send(
                _json.dumps(
                    {
                        "op": "subscribe",
                        "id": sub_id,
                        "topic": "/voltage",
                        "type": "std_msgs/Float32",
                        "throttle_rate": 0,
                        "queue_length": 1,
                    }
                )
            )
            deadline = time.time() + 2.0
            voltage = None
            while time.time() < deadline:
                ws.settimeout(max(0.1, deadline - time.time()))
                try:
                    raw = ws.recv()
                except Exception:
                    continue
                try:
                    msg = _json.loads(raw)
                except Exception:
                    continue
                if msg.get("op") != "publish" or msg.get("topic") != "/voltage":
                    continue
                data = msg.get("msg") or {}
                try:
                    voltage = float(data.get("data", data))
                except Exception:
                    continue
                break
            try:
                ws.send(_json.dumps({"op": "unsubscribe", "id": sub_id, "topic": "/voltage"}))
            except Exception:
                pass
        finally:
            try:
                ws.close()
            except Exception:
                pass
        if voltage is None:
            return {"ok": False, "error": "voltage_timeout"}
        pct = max(0, min(100, int((voltage - 10.5) / (12.6 - 10.5) * 100)))
        return {"ok": True, "voltage": voltage, "percentage": pct}
    except Exception as exc:
        err = str(exc)[:160]
        if "websocket" in err.lower() or "No module named" in err:
            return _docker_py_exec(
                "import json,time,websocket\n"
                "ws=websocket.create_connection('ws://127.0.0.1:9090',timeout=3)\n"
                "sub_id='voice_batt'\n"
                "ws.send(json.dumps({'op':'subscribe','id':sub_id,'topic':'/voltage',"
                "'type':'std_msgs/Float32','throttle_rate':0,'queue_length':1}))\n"
                "voltage=None\n"
                "deadline=time.time()+2.0\n"
                "while time.time()<deadline:\n"
                "  ws.settimeout(max(0.1,deadline-time.time()))\n"
                "  try: raw=ws.recv()\n"
                "  except Exception: continue\n"
                "  try: msg=json.loads(raw)\n"
                "  except Exception: continue\n"
                "  if msg.get('op')!='publish' or msg.get('topic')!='/voltage': continue\n"
                "  data=msg.get('msg') or {}\n"
                "  try: voltage=float(data.get('data',data))\n"
                "  except Exception: continue\n"
                "  break\n"
                "try: ws.close()\n"
                "except Exception: pass\n"
                "if voltage is None: out={'ok':False,'error':'voltage_timeout'}\n"
                "else:\n"
                "  pct=max(0,min(100,int((voltage-10.5)/(12.6-10.5)*100)))\n"
                "  out={'ok':True,'voltage':voltage,'percentage':pct}\n"
            )
        return {"ok": False, "error": err}


def clear_arm() -> None:
    """测试/调试：清空唤醒会话窗。"""
    global _armed_until
    with _lock:
        _armed_until = 0.0


def _exec_intent(parsed: Dict[str, Any]) -> Dict[str, Any]:
    intent = str(parsed.get("intent") or "")
    if intent == "wakeOnly":
        tts = _speak(parsed.get("say") or "我在")
        return {"ok": True, "intent": intent, "tts": tts, "msg": "armed"}
    if intent == "setLed":
        payload = parsed.get("payload") if isinstance(parsed.get("payload"), dict) else {}
        on = bool(payload.get("on"))
        r = _set_led(on)
        say = parsed.get("say") or ("好的，开灯" if on else "好的，关灯")
        if not r.get("ok"):
            say = "灯控制失败"
        tts = _speak(say)
        return {"ok": bool(r.get("ok")), "intent": intent, "result": r, "tts": tts, "msg": say}
    if intent == "emergencyStop":
        r = _emergency_stop()
        say = "好的，急停" if r.get("ok") else "急停失败"
        tts = _speak(say)
        return {"ok": bool(r.get("ok")), "intent": intent, "result": r, "tts": tts, "msg": say}
    if intent == "getBattery":
        r = _read_battery()
        if r.get("ok"):
            say = "当前电量百分之%s" % int(r.get("percentage") or 0)
        else:
            say = "暂时读不到电量"
        tts = _speak(say)
        return {"ok": bool(r.get("ok")), "intent": intent, "result": r, "tts": tts, "msg": say}
    if intent == "status":
        say = parsed.get("say") or "在的，语音控制已开启"
        rem = armed_remaining_sec()
        if rem > 0.5:
            say = "在的，会话还剩约%d秒" % int(rem)
        tts = _speak(say)
        return {"ok": True, "intent": intent, "tts": tts, "msg": say}
    if intent == "navRefuse":
        say = parsed.get("say") or "导航指令暂未开放"
        tts = _speak(say)
        return {"ok": True, "intent": intent, "refused": True, "tts": tts, "msg": say}
    if intent in ("help", "chat"):
        say = parsed.get("say") or (
            "可以说：开灯、关灯、电量、急停；导航请用控制页"
            if intent == "help"
            else "嗯，我在听"
        )
        tts = _speak(say)
        return {"ok": True, "intent": intent, "tts": tts, "msg": say}
    return {"ok": False, "intent": intent or None, "msg": "unknown_intent"}


def _mission_busy() -> bool:
    """任务占用时跳过 Ollama（规则+急停仍可用）。"""
    try:
        _ensure_agent_path()
        from mqtt_api import snapshot_for_health

        snap = snapshot_for_health() or {}
        return bool(snap.get("missionBusy"))
    except Exception:
        return False


def _try_ollama(cmd_text: str, prefs: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """规则未命中时可选调 Ollama；busy/失败返回 None。"""
    backend = str(prefs.get("intentBackend") or "rules").strip().lower()
    if backend not in ("hybrid", "ollama"):
        return None
    if _mission_busy():
        return None
    try:
        from voice_ollama import parse_with_ollama

        return parse_with_ollama(
            cmd_text,
            url=str(prefs.get("ollamaUrl") or "") or None,
            model=str(prefs.get("ollamaModel") or "") or None,
            timeout_sec=float(prefs.get("ollamaTimeoutSec") or 2.0),
        )
    except Exception:
        return None


def handle_utterance(text: str, bypass_wake: bool = False) -> Dict[str, Any]:
    """处理一句转写。返回可并入近窗的字段 dict。"""
    from voice_intent import parse, strip_wake

    raw = str(text or "").strip()
    out: Dict[str, Any] = {
        "wake": False,
        "intent": None,
        "intentOk": None,
        "intentMsg": None,
        "intentSource": None,
    }
    if not raw:
        out["skipped"] = "empty"
        return out

    prefs = _prefs()
    if not prefs.get("voiceControlEnabled"):
        out["skipped"] = "voiceControlOff"
        out["intentMsg"] = "语音控制已关"
        return out

    wake_word = str(prefs.get("wakeWord") if prefs.get("wakeWord") is not None else "小智")
    aliases = prefs.get("wakeAliases") if isinstance(prefs.get("wakeAliases"), list) else []
    session_sec = float(prefs.get("wakeSessionSec") or 8)

    # 急停免唤醒：对整句直接匹配
    estop = parse(raw)
    if estop and estop.get("intent") == "emergencyStop":
        out["wake"] = False
        out["intent"] = "emergencyStop"
        out["intentSource"] = "rules"
        out["matched"] = estop.get("matched")
        result = _exec_intent(estop)
        out["intentOk"] = bool(result.get("ok"))
        out["intentMsg"] = str(result.get("msg") or "急停")[:80]
        out["exec"] = {k: v for k, v in result.items() if k != "tts"}
        out["bypassWake"] = True
        return out

    had_wake, remainder = strip_wake(raw, wake_word, aliases)
    out["wake"] = bool(had_wake)
    armed = _is_armed()

    if not bypass_wake and not had_wake and not armed:
        out["skipped"] = "needWake"
        out["intentMsg"] = "需唤醒词"
        return out

    # 窗内无唤醒：整句当命令；有唤醒：用剥后 remainder
    cmd_text = remainder if had_wake else raw
    parsed = parse(cmd_text)
    source = "rules"

    if parsed is None:
        ollama_parsed = _try_ollama(cmd_text, prefs)
        if ollama_parsed is not None:
            parsed = ollama_parsed
            source = "ollama"
        else:
            out["intentOk"] = False
            out["intentMsg"] = "未识别指令"
            if had_wake:
                _arm(session_sec)
                _speak("我在，请说指令")
                out["intent"] = "wakeOnly"
                out["intentSource"] = "rules"
                out["intentOk"] = True
                out["intentMsg"] = "已唤醒，未识别指令"
                out["armedSec"] = session_sec
            return out

    intent = str(parsed.get("intent") or "")
    out["intent"] = intent
    out["intentSource"] = str(parsed.get("intentSource") or source)
    out["matched"] = parsed.get("matched")

    if intent == "wakeOnly":
        _arm(session_sec)
        result = _exec_intent(parsed)
        out["intentOk"] = True
        out["intentMsg"] = "我在"
        out["armedSec"] = session_sec
        out["exec"] = {k: v for k, v in result.items() if k != "tts"}
        return out

    result = _exec_intent(parsed)
    ok = bool(result.get("ok"))
    out["intentOk"] = ok
    out["intentMsg"] = str(result.get("msg") or intent)[:80]
    out["exec"] = {k: v for k, v in result.items() if k != "tts"}
    # 有唤醒或命令成功 → 刷新会话窗（拒绝导航也开窗，便于连说）
    if had_wake or bypass_wake or ok:
        _arm(session_sec)
        out["armedSec"] = session_sec
    return out
