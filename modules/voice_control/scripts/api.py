from threading import Lock

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict, Field
from voice_workflow.graph import build_workflow

app = FastAPI(title="Voice intent parser")
workflow = build_workflow("http://127.0.0.1:11434", "qwen3:4b")
lock = Lock()


class Utterance(BaseModel):
    model_config = ConfigDict(str_strip_whitespace=True, extra="forbid")
    text: str = Field(min_length=1, max_length=300)


@app.get("/health")
def health():
    return {"ready": True, "model": "qwen3:4b"}


@app.post("/intent")
def interpret(body: Utterance):
    text = body.text.rstrip("。！!?？")
    if text in {"停止", "停下", "取消动作", "取消执行", "确认执行"}:
        return {"intent": "confirm" if text == "确认执行" else "stop", "args": {}, "executed": False}
    try:
        with lock:
            result = workflow.invoke({"text": text})
    except Exception as exc:
        raise HTTPException(503, "Intent model unavailable") from exc
    command = result.get("command")
    return {"intent": type(command).__name__ if command else None,
            "args": command.model_dump() if command else {},
            "reply": result.get("reply"), "executed": False}
