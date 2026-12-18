from io import BytesIO
from pathlib import Path
from threading import Lock

import sherpa_onnx
import soundfile
from fastapi import FastAPI, HTTPException, Request
from starlette.concurrency import run_in_threadpool

app = FastAPI(title="SenseVoice ASR")
root = Path(__file__).resolve().parents[1] / "models/sensevoice"
model = sherpa_onnx.OfflineRecognizer.from_sense_voice(
    model=str(root / "model.int8.onnx"), tokens=str(root / "tokens.txt"),
    num_threads=2, provider="cpu", language="zh", use_itn=True, debug=False)
lock = Lock()


@app.get("/health")
def health():
    return {"ready": True, "model": "SenseVoice"}


def recognize(data):
    try:
        with soundfile.SoundFile(BytesIO(data)) as audio:
            rate = audio.samplerate
            if (audio.format not in ("WAV", "WAVEX") or not 1 <= audio.channels <= 2
                    or not 8000 <= rate <= 48000 or not 0 < len(audio) <= 30 * rate):
                raise ValueError()
            samples = audio.read(dtype="float32", always_2d=True)[:, 0]
    except (ValueError, RuntimeError) as exc:
        raise HTTPException(422, "Expected mono/stereo WAV, 8–48 kHz, up to 30 s") from exc
    with lock:
        stream = model.create_stream()
        stream.accept_waveform(rate, samples)
        model.decode_stream(stream)
        return {"text": stream.result.text.strip()}


@app.post("/asr")
async def transcribe(request: Request):
    data = bytearray()
    async for chunk in request.stream():
        if len(data) + len(chunk) > 4 * 1024 * 1024:
            raise HTTPException(413, "WAV exceeds 4 MiB")
        data.extend(chunk)
    return await run_in_threadpool(recognize, data)
