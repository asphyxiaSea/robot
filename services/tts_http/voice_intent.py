#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语音意图关键词解析（V1）。

只做文本规则：唤醒剥离 + 意图匹配；不执行、不播报、不碰 Nav2。
"""
from __future__ import annotations

import re
from typing import Any, Dict, List, Optional, Tuple

# 导航类：一律拒绝执行（TTS 拒，不发目标）
_NAV_REFUSE_PATTERNS = (
    "前进",
    "后退",
    "左转",
    "右转",
    "过来",
    "过去",
    "导航",
    "去导航",
    "走到",
    "开到",
    "驶向",
)

# (优先更长匹配) intent, action, 命中词表, 默认 say, payload 工厂
_RULES: List[Tuple[str, str, Tuple[str, ...], str, Optional[Dict[str, Any]]]] = [
    (
        "emergencyStop",
        "emergencyStop",
        ("紧急停止", "急停", "紧急停车"),
        "好的，急停",
        None,
    ),
    (
        "setLed",
        "setLed",
        ("打开灯", "开补光", "开灯", "亮灯"),
        "好的，开灯",
        {"on": True},
    ),
    (
        "setLed",
        "setLed",
        ("关闭灯", "关补光", "关灯", "熄灯"),
        "好的，关灯",
        {"on": False},
    ),
    (
        "getBattery",
        "getBattery",
        ("电量多少", "电池电量", "还剩多少电", "电量", "电池", "电压"),
        "",
        None,
    ),
    (
        "status",
        "status",
        ("你在吗", "在吗", "状态如何", "状态"),
        "在的，语音控制已开启",
        None,
    ),
]


def _compact(text: str) -> str:
    """去空白与常见标点，便于包含匹配。"""
    if not text:
        return ""
    s = str(text)
    s = re.sub(r"[\s\u3000,，.。!！?？、；;：:\"'“”‘’·…~～]+", "", s)
    return s


# SenseVoice 常见同音/近音误识（唤醒词容错；按组互替）
_ASR_CONFUSION_GROUPS = (
    "弟地第的帝递堤低底",
    "智至制治知支纸质志芷",
    "小肖晓校消销宵",
    "嘿嗨黑",
    "好号浩皓",
    "你妮尼",
)


def _confusion_class(ch: str) -> str:
    """单字 → 正则字符类（含自身）。"""
    for g in _ASR_CONFUSION_GROUPS:
        if ch in g:
            return "[" + re.escape(g) + "]"
    return re.escape(ch)


def _expand_asr_variants(word: str, limit: int = 24) -> List[str]:
    """对唤醒词生成有限同音变体（逐字替换混淆组）。"""
    w = _compact(word)
    if not w or len(w) > 8:
        return [w] if w else []
    out = {w}
    chars = list(w)
    for i, ch in enumerate(chars):
        group = None
        for g in _ASR_CONFUSION_GROUPS:
            if ch in g:
                group = g
                break
        if not group:
            continue
        for alt in group:
            if alt == ch:
                continue
            chars[i] = alt
            out.add("".join(chars))
            if len(out) >= limit:
                chars[i] = ch
                return list(out)
            chars[i] = ch
    return list(out)


def strip_wake(
    text: str,
    wake_word: str = "小智",
    aliases: Optional[List[str]] = None,
) -> Tuple[bool, str]:
    """剥离句首/句中唤醒词。

    返回 (had_wake, remainder)。wake_word 空串视为无唤醒门禁（had_wake=True，原文保留）。
    含 ASR 同音容错：如唤醒「小弟」可匹配转写「小地」。
    """
    raw = str(text or "").strip()
    ww = str(wake_word or "").strip()
    if not ww:
        return True, raw
    aliases_list = [str(a).strip() for a in (aliases or []) if str(a).strip()]
    # 显式候选 + 唤醒词 ASR 变体；更长优先
    expanded = set([ww] + aliases_list)
    for base in list(expanded):
        for v in _expand_asr_variants(base):
            expanded.add(v)
    candidates = sorted(expanded, key=lambda x: len(_compact(x)), reverse=True)
    compact_raw = _compact(raw)

    def _cut_at(idx: int, length: int) -> str:
        rem_c = compact_raw[:idx] + compact_raw[idx + length :]
        return rem_c

    for cand in candidates:
        cc = _compact(cand)
        if not cc:
            continue
        idx = compact_raw.find(cc)
        if idx < 0:
            continue
        pattern = "".join(
            re.escape(ch) + r"[\s\u3000,，.。!！?？、；;：:\"'“”‘’·…~～]*"
            for ch in cand
            if not ch.isspace()
        )
        if pattern:
            m = re.search(pattern, raw, flags=re.IGNORECASE)
            if m:
                remainder = (raw[: m.start()] + raw[m.end() :]).strip(" ,，.。!！?？、")
                return True, remainder.strip()
        return True, _cut_at(idx, len(cc))

    # 模糊：按混淆组构造正则，优先句首（「小弟」≈「小地」）
    ww_c = _compact(ww)
    if 1 <= len(ww_c) <= 8:
        fuzzy = "".join(_confusion_class(ch) for ch in ww_c)
        # 句首或「你好/嘿」后
        m = re.match(r"^" + fuzzy, compact_raw)
        if not m:
            m = re.search(r"(?:你好|嘿|嗨)?" + fuzzy, compact_raw)
        if m:
            return True, (compact_raw[: m.start()] + compact_raw[m.end() :]).strip()
    return False, raw


def parse(remainder: str) -> Optional[Dict[str, Any]]:
    """解析剥唤醒后的命令。无匹配返回 None；空串 → wakeOnly。"""
    rem = str(remainder or "").strip()
    if not rem:
        return {
            "intent": "wakeOnly",
            "action": "wakeOnly",
            "payload": None,
            "say": "我在",
            "bypassWake": False,
        }
    compact = _compact(rem)
    if not compact:
        return {
            "intent": "wakeOnly",
            "action": "wakeOnly",
            "payload": None,
            "say": "我在",
            "bypassWake": False,
        }

    # 导航拒绝（先于短词，避免「状态」等误伤）
    for nav in sorted(_NAV_REFUSE_PATTERNS, key=len, reverse=True):
        if nav in compact or nav in rem:
            return {
                "intent": "navRefuse",
                "action": "navRefuse",
                "payload": {"phrase": nav},
                "say": "导航指令暂未开放，请用控制页下发",
                "bypassWake": False,
            }
    # 「去」+地点 口语
    if re.search(r"去[\u4e00-\u9fff]{1,12}", compact) or rem.startswith("去"):
        return {
            "intent": "navRefuse",
            "action": "navRefuse",
            "payload": {"phrase": "去"},
            "say": "导航指令暂未开放，请用控制页下发",
            "bypassWake": False,
        }

    for intent, action, phrases, say, payload in _RULES:
        ordered = sorted(phrases, key=len, reverse=True)
        for ph in ordered:
            if ph in compact or ph in rem:
                out = {
                    "intent": intent,
                    "action": action,
                    "payload": dict(payload) if isinstance(payload, dict) else payload,
                    "say": say,
                    "bypassWake": intent == "emergencyStop",
                    "matched": ph,
                }
                return out
    return None
