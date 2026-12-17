"""Map an utterance to one Ollama tool call."""

from langchain_core.messages import HumanMessage, SystemMessage
from langchain_ollama import ChatOllama

from ..state import VoiceState
from .tools.basic_control import TOOLS


PROMPT = """你负责把中文机器人指令映射到工具。每次最多调用一个工具。
明确查询状态或电量时用 get_status。明确要求控制灯光时用 set_lights。
前进、后退和转向只有在用户明确说了方向和距离或角度时才选择工具，厘米要换算为米。
不要为缺失的距离或角度补默认值。否定、假设、举例、条件句或复合指令不调用任何工具。
没有适用的工具时不调用工具。工具会由 ROS 2 执行，你只负责选择。"""


def build_llm_node(ollama_url: str, model: str):
    llm = ChatOllama(
        base_url=ollama_url, model=model, temperature=0, num_ctx=4096,
        reasoning=False, client_kwargs={"timeout": 25.0},
    ).bind_tools(list(TOOLS.values()))

    def interpret(state: VoiceState) -> dict:
        answer = llm.invoke([SystemMessage(content=PROMPT), HumanMessage(content=state["text"])])
        return {"tool_calls": answer.tool_calls, "invalid_calls": answer.invalid_tool_calls}

    return interpret
