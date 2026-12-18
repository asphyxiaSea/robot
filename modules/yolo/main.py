import ast, json, time, threading
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort
from fastapi import FastAPI, HTTPException, Request
from pydantic import BaseModel, Field

app = FastAPI(title="Jetson YOLO")
lock = threading.RLock()
cv2.setNumThreads(1)
models = {}
config = {}
state = Path("config.json")


class Settings(BaseModel):
    model: str = Field(default="yolo11n", pattern=r"^[A-Za-z0-9_-]+$")
    confidence: float = Field(default=.35, ge=.01, le=1)
    classes: list[int] | None = None
    enabled: bool = True


class Model:
    def __init__(self, name):
        path = Path("models", name + ".onnx")
        if not path.is_file():
            raise HTTPException(404, "Unknown model")
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = 4
        self.cpu = ort.InferenceSession(str(path), opt, providers=["CPUExecutionProvider"])
        inp = self.cpu.get_inputs()[0]
        self.key = inp.name
        self.names = ast.literal_eval(self.cpu.get_modelmeta().custom_metadata_map["names"])
        if inp.shape != [1,3,640,640] or self.cpu.get_outputs()[0].shape != [1,4+len(self.names),8400]:
            raise HTTPException(422, "Expected raw YOLO detection model at 640")
        self.gpu = None
        if path.with_suffix(".engine").exists():
            try:
                from gpu import Engine
                self.gpu = Engine(path)
            except Exception:
                import logging
                logging.exception("TensorRT unavailable, using CPU")

    def detect(self, image, cfg):
        h,w = image.shape[:2]
        scale = 640/max(h,w)
        a,b = max(1,round(w*scale)),max(1,round(h*scale))
        x,y = (640-a)//2,(640-b)//2
        canvas = np.full((640,640,3),114,np.uint8)
        canvas[y:y+b,x:x+a] = cv2.resize(image,(a,b))
        tensor = cv2.dnn.blobFromImage(canvas,1/255,swapRB=True)
        start = time.perf_counter()
        raw = self.gpu(tensor) if self.gpu else self.cpu.run(None,{self.key:tensor})[0]
        ms = round(1000*(time.perf_counter()-start),2)
        pred = raw[0].T
        ids = pred[:,4:].argmax(1)
        scores = pred[:,4:].max(1)
        result = []
        for cls in np.unique(ids[scores >= cfg.confidence]):
            if cfg.classes is not None and cls not in cfg.classes:
                continue
            mask = (ids==cls) & (scores >= cfg.confidence)
            boxes = pred[mask,:4].copy()
            boxes[:,:2] -= boxes[:,2:]/2
            probs = scores[mask]
            for i in np.asarray(cv2.dnn.NMSBoxes(boxes.tolist(),probs.tolist(),cfg.confidence,.45)).flatten():
                l,t,bw,bh = boxes[i]
                rect = np.clip([(l-x)*w/a,(t-y)*h/b,(l+bw-x)*w/a,(t+bh-y)*h/b],0,[w,h,w,h])
                if rect[2]>rect[0] and rect[3]>rect[1]:
                    result.append(dict(class_id=int(cls),label=self.names[int(cls)],confidence=round(float(probs[i]),4),bbox=rect.round(2).tolist()))
        return dict(model=cfg.model,backend="TensorRT" if self.gpu else "CPU",inference_ms=ms,width=w,height=h,detections=result)


def load(name):
    if name not in models:
        models[name] = Model(name)
    return models[name]


load("yolo11n")
if state.exists():
    config = {k:Settings(**v) for k,v in json.loads(state.read_text()).items()}


@app.get("/health")
@app.get("/status")
def status():
    with lock:
        return dict(ready=True,loaded={k:"TensorRT" if v.gpu else "CPU" for k,v in models.items()},cameras=config.copy())


@app.get("/models")
def available():
    return sorted(p.stem for p in Path("models").glob("*.onnx"))


@app.put("/config/{camera_id}")
def configure(camera_id:str, cfg:Settings):
    with lock:
        model = load(cfg.model)
        if any(i not in model.names for i in cfg.classes or []):
            raise HTTPException(422,"Invalid class")
        updated = {**config,camera_id:cfg}
        tmp = state.with_suffix(".tmp")
        tmp.write_text(json.dumps({k:v.model_dump() for k,v in updated.items()}))
        tmp.replace(state)
        config.update(updated)
        return cfg


def run(data,camera_id,frame_id,timestamp_ns,continuous):
    with lock:
        cfg = config.get(camera_id,Settings())
        if continuous and not cfg.enabled:
            raise HTTPException(409,"Stream paused")
        image = cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR) if data else None
        if image is None:
            raise HTTPException(422,"Invalid image")
        return dict(camera_id=camera_id,frame_id=frame_id,timestamp_ns=timestamp_ns,**load(cfg.model).detect(image,cfg))


@app.post("/detect")
@app.post("/frame")
async def detect(request:Request,camera_id:str="default",frame_id:int=0,timestamp_ns:int|None=None):
    from starlette.concurrency import run_in_threadpool
    data = bytearray()
    async for chunk in request.stream():
        if len(data)+len(chunk)>8388608:
            raise HTTPException(413,"Image exceeds 8 MiB")
        data.extend(chunk)
    return await run_in_threadpool(run,data,camera_id,frame_id,timestamp_ns,request.url.path=="/frame")

@app.delete("/config/{camera_id}")
def reset(camera_id:str):
    with lock:
        updated = {k:v for k,v in config.items() if k != camera_id}
        tmp = state.with_suffix(".tmp")
        tmp.write_text(json.dumps({k:v.model_dump() for k,v in updated.items()}))
        tmp.replace(state)
        config.pop(camera_id,None)
        return Settings()

@app.get("/cameras")
def cameras():
    import os
    base = Path("/run/user") / str(os.getuid()) / "vision"
    out = {}
    for key in ("oak","hik","usb"):
        try:
            with (base/(key+".json")).open() as f:
                age = max(0,time.time()-os.fstat(f.fileno()).st_mtime)
                out[key] = dict(age_s=round(age,3),fresh=age<3,result=json.load(f) if age<3 else None)
        except FileNotFoundError:
            out[key] = dict(fresh=False,result=None)
    return out

from fastapi.responses import FileResponse, Response
import os, subprocess

live_dir = Path("/run/user") / str(os.getuid()) / "vision"
channels = ("oak","hik","usb")


def access(request):
    if request.client.host not in {"127.0.0.1","192.168.1.154"}:
        raise HTTPException(403,"此电脑未获预览权限")
    if request.headers.get("sec-fetch-site") == "cross-site":
        raise HTTPException(403)


@app.get("/")
def dashboard():
    return FileResponse("index.html",headers={"Cache-Control":"no-store"})


@app.get("/live/{key}")
def live(key:str,request:Request):
    access(request)
    if key not in channels:
        raise HTTPException(404)
    try:
        with (live_dir/(key+".live")).open("rb") as f:
            if time.time()-os.fstat(f.fileno()).st_mtime<3:
                return Response(f.read(),media_type="application/json",headers={"Cache-Control":"no-store"})
    except FileNotFoundError:
        pass
    return Response(status_code=204)


@app.get("/panel")
def panel(request:Request):
    access(request)
    units = subprocess.run(["systemctl","--user","is-active",*["vision@"+k for k in channels]],capture_output=True,text=True,timeout=4)
    loads = [int(p.read_text()) for p in Path("/sys/devices/platform").glob("*gpu*/load") if os.access(p,os.R_OK)]
    with lock:
        return dict(units=dict(zip(channels,units.stdout.splitlines())),gpu=max(loads)/10 if loads else None,
                    settings={k:config.get(k,Settings()) for k in channels},models=available(),
                    labels={m:v.names for m,v in models.items()},backend={m:"TensorRT" if v.gpu else "CPU" for m,v in models.items()})


@app.post("/capture/{key}/{action}")
def capture(key:str,action:str,request:Request):
    access(request)
    if key not in channels or action not in ("start","stop") or request.headers.get("x-vision")!="1":
        raise HTTPException(400)
    result = subprocess.run(["systemctl","--user",action,"vision@"+key],timeout=15)
    if result.returncode:
        raise HTTPException(503,"采集操作失败")
    (live_dir/(key+".live")).unlink(missing_ok=True)
    return {"ok":True}
