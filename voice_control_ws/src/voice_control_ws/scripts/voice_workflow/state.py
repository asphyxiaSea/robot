"""State carried by one voice request."""

from typing import TypedDict

from .nodes.tools.basic_control import Tool


class VoiceState(TypedDict, total=False):
    text: str
    tool_calls: list
    invalid_calls: list
    command: Tool | None
    reply: str
