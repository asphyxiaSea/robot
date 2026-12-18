"""Validate the tool selected by the LLM."""

from pydantic import ValidationError

from ..state import VoiceState
from .tools.basic_control import TOOLS


def validate(state: VoiceState) -> dict:
    calls = state["tool_calls"]
    if state["invalid_calls"] or len(calls) > 1:
        return {"reply": "请一次说一条明确的指令。"}
    if not calls:
        return {"reply": "没有识别到明确指令。移动时请说出方向和距离或角度。"}

    call = calls[0]
    schema = TOOLS.get(call["name"])
    if schema is not None:
        try:
            return {"command": schema.model_validate(call["args"])}
        except ValidationError:
            pass
    return {"reply": "指令参数无效。移动距离限五到五十厘米，转向限五到九十度。"}
