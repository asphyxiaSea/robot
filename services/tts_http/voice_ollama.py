#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语音意图 · Ollama 侧车（仅解析，不执行）。

边界：
- HTTP 调本机 Ollama，输出白名单 JSON；超时/非法返回 None
- 不控车、不播 TTS、不直发 Nav2；执行仍走 voice_control._exec_intent
- 并发 1；keep_alive 短，避免常驻占满 GPU
"""
from __future__ import annotations

import json
import os
import re
import threading
import urllib.error
import urllib.request
from typing import Any, Dict, Optional

# V1.5 白名单（与计划 §2.5 一致）
ALLOWED_INTENTS = frozenset(
    {
        "setLed",
        "getBattery",
        "status",
        "emergencyStop",
        "help",
        "chat",
        "navRefuse",
    }
)

_SYSTEM = (
    "你是机器人语音意图解析器。只根据用户中文口令输出一个 JSON 对象，不要解释。"
    "字段：intent（必填）、action（可与 intent 同）、slots（对象）、say（可选中文播报）。"
    "intent 只能是："
    "setLed|getBattery|status|emergencyStop|help|chat|navRefuse。"
    "开灯/亮灯 → setLed slots.on=true；关灯 → setLed slots.on=false。"
    "查电量 → getBattery；问在不在/状态 → status；急停 → emergencyStop。"
    "导航/前进/去某地 → navRefuse。"
    "无法归类的闲聊 → chat，say 给一句简短中文回复。"
    "问能做什么 → help。"
)

_lock = threading.Lock()
_busy = False


def _default_url() -> str:
    return (
        os.environ.get("XDZS_OLLAMA_URL")
        or os.environ.get("OLLAMA_HOST")
        or "http://127.0.0.1:11434"
    ).rstrip("/")


def _default_model() -> str:
    return (
        os.environ.get("XDZS_OLLAMA_MODEL")
        or os.environ.get("OLLAMA_MODEL")
        or "qwen3:4b"
    )


def _extract_json(text: str) -> Optional[Dict[str, Any]]:
    """从模型输出中抠出首个 JSON 对象。"""
    raw = str(text or "").strip()
    if not raw:
        return None
    # 去 markdown 围栏
    if "```" in raw:
        m = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", raw, flags=re.DOTALL)
        if m:
            raw = m.group(1)
    # 直接解析
    try:
        obj = json.loads(raw)
        return obj if isinstance(obj, dict) else None
    except Exception:
        pass
    # 找首尾花括号
    i = raw.find("{")
    j = raw.rfind("}")
    if i >= 0 and j > i:
        try:
            obj = json.loads(raw[i : j + 1])
            return obj if isinstance(obj, dict) else None
        except Exception:
            return None
    return None


def normalize_intent(obj: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """校验白名单并转为 voice_control 可执行的 parsed dict。"""
    if not isinstance(obj, dict):
        return None
    intent = str(obj.get("intent") or obj.get("action") or "").strip()
    if intent not in ALLOWED_INTENTS:
        # 常见别名
        aliases = {
            "led": "setLed",
            "light": "setLed",
            "battery": "getBattery",
            "estop": "emergencyStop",
            "stop": "emergencyStop",
            "refuse_nav": "navRefuse",
            "navigate": "navRefuse",
        }
        intent = aliases.get(intent.lower(), intent)
    if intent not in ALLOWED_INTENTS:
        return None

    slots = obj.get("slots") if isinstance(obj.get("slots"), dict) else {}
    if not slots and isinstance(obj.get("payload"), dict):
        slots = obj.get("payload") or {}

    payload = None
    say = str(obj.get("say") or "").strip()[:120]

    if intent == "setLed":
        on = slots.get("on")
        if on is None:
            on = slots.get("enabled")
        if on is None:
            # 从 say / 原文启发式不够稳，缺省拒
            return None
        payload = {"on": bool(on)}
        if not say:
            say = "好的，开灯" if payload["on"] else "好的，关灯"
    elif intent == "emergencyStop":
        if not say:
            say = "好的，急停"
    elif intent == "getBattery":
        say = say or ""
    elif intent == "status":
        say = say or "在的，语音控制已开启"
    elif intent == "help":
        say = say or "可以说：开灯、关灯、电量、急停；导航请用控制页"
    elif intent == "chat":
        if not say:
            say = "嗯，我在听"
    elif intent == "navRefuse":
        say = say or "导航指令暂未开放，请用控制页下发"

    return {
        "intent": intent,
        "action": intent,
        "payload": payload,
        "say": say,
        "bypassWake": intent == "emergencyStop",
        "matched": "ollama",
        "intentSource": "ollama",
    }


def parse_with_ollama(
    text: str,
    *,
    url: Optional[str] = None,
    model: Optional[str] = None,
    timeout_sec: float = 2.0,
) -> Optional[Dict[str, Any]]:
    """调 Ollama /api/chat；成功返回 normalize 后的 intent dict，否则 None。

    并发 1：忙则直接跳过（不排队）。
    """
    global _busy
    cmd = str(text or "").strip()
    if not cmd:
        return None
    base = (url or _default_url()).rstrip("/")
    mdl = (model or _default_model()).strip() or _default_model()
    to = max(0.5, min(8.0, float(timeout_sec or 2.0)))

    with _lock:
        if _busy:
            return None
        _busy = True
    try:
        body = {
            "model": mdl,
            "stream": False,
            "keep_alive": "30s",
            # qwen3 等 thinking 模型须关 think，否则 content 空、token 耗尽在 thinking
            "think": False,
            "options": {"temperature": 0.1, "num_predict": 96},
            "messages": [
                {"role": "system", "content": _SYSTEM},
                {"role": "user", "content": cmd[:200]},
            ],
            "format": "json",
        }
        req = urllib.request.Request(
            base + "/api/chat",
            data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=to) as resp:
                raw = resp.read().decode("utf-8", "replace")
        except (urllib.error.URLError, TimeoutError, OSError):
            return None
        try:
            data = json.loads(raw)
        except Exception:
            return None
        content = ""
        msg = data.get("message") if isinstance(data, dict) else None
        if isinstance(msg, dict):
            content = str(msg.get("content") or "")
            # 兜底：少数版本把 JSON 落在 thinking
            if not content.strip():
                content = str(msg.get("thinking") or "")
        if not content and isinstance(data, dict):
            content = str(data.get("response") or "")
        obj = _extract_json(content)
        if not obj:
            return None
        return normalize_intent(obj)
    finally:
        with _lock:
            _busy = False
