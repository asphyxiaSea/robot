from io import BytesIO
from pathlib import Path
from threading import Lock

import soundfile
from fastapi import FastAPI, Response
from pydantic import BaseModel, ConfigDict, Field

from aishell3 import Aishell3, MODEL_NAME

app = FastAPI(title="AISHELL3 TTS")
model = Aishell3(Path(__file__).resolve().parents[1] / "models" / MODEL_NAME)
lock = Lock()


class Speech(BaseModel):
    model_config = ConfigDict(str_strip_whitespace=True, extra="forbid")
    speaker: int | None = Field(default=None, ge=0, le=173)
    text: str = Field(min_length=1, max_length=300)


@app.get("/health")
def health():
    return {"ready": True, "model": MODEL_NAME}


@app.post("/tts")
def synthesize(body: Speech):
    with lock:
        audio = model.generate(body.text, body.speaker)
        wav = BytesIO()
        soundfile.write(wav, audio.samples, audio.sample_rate, format="WAV", subtype="PCM_16")
        return Response(wav.getvalue(), media_type="audio/wav")
