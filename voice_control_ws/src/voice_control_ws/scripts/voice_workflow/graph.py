"""Assemble the voice workflow."""

from langgraph.graph import END, START, StateGraph

from .nodes.llm_node import build_llm_node
from .nodes.tool_node import validate
from .state import VoiceState


def build_workflow(ollama_url: str, model: str):
    graph = StateGraph(VoiceState)
    graph.add_node("interpret", build_llm_node(ollama_url, model))
    graph.add_node("validate", validate)
    graph.add_edge(START, "interpret")
    graph.add_edge("interpret", "validate")
    graph.add_edge("validate", END)
    return graph.compile()
