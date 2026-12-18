"""HTTP input for time-aligned, registered RGB and depth frames."""
import base64
import binascii
import json
from threading import Lock
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import cv2
import numpy as np
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict, Field

from camera import save
from oak_xyz import locate

app = FastAPI(title="RGB-D ranging")
lock = Lock()


class Frame(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False, extra="forbid")
    rgb_jpeg: str = Field(max_length=12000000)
    depth_png: str = Field(max_length=12000000)
    projection: list[float] = Field(min_length=12, max_length=12)
    frame_id: int = Field(ge=0)
    timestamp_ns: int = Field(ge=0)
    depth_timestamp_ns: int = Field(ge=0)
    optical_frame: str = Field(default="oak", max_length=128)


@app.get("/health")
def health():
    return {"ready": True}


@app.post("/rgbd")
def range_image(frame: Frame):
    with lock:
        return process(frame)


def process(frame):
    delta = frame.depth_timestamp_ns - frame.timestamp_ns
    projection = frame.projection
    if abs(delta) > 20000000 or min(projection[0], projection[5]) <= 0:
        raise HTTPException(422, "Check timestamps and focal lengths")
    try:
        jpg = base64.b64decode(frame.rgb_jpeg, validate=True)
        png = base64.b64decode(frame.depth_png, validate=True)
        if not jpg.startswith(bytes.fromhex("ffd8")) or not png.startswith(bytes.fromhex("89504e470d0a1a0a")):
            raise ValueError()
        image = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        depth = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None or depth is None or depth.dtype != np.uint16 or depth.shape != image.shape[:2]:
            raise ValueError()
    except (ValueError, binascii.Error, cv2.error) as exc:
        raise HTTPException(422, "Expected aligned JPEG and 16-bit depth PNG") from exc
    url = f"http://127.0.0.1:19463/frame?camera_id=oak&frame_id={frame.frame_id}&timestamp_ns={frame.timestamp_ns}"
    try:
        with urlopen(Request(url, jpg, {"Content-Type": "image/jpeg"}), timeout=5) as response:
            r = json.load(response)
    except HTTPError as exc:
        raise HTTPException(exc.code, "Detector rejected frame") from exc
    except (URLError, TimeoutError) as exc:
        raise HTTPException(503, "Detector unavailable") from exc
    r["optical_frame"] = frame.optical_frame
    r["depth_delta_ms"] = round(delta / 1e6, 3)
    z = depth.astype(float) * .001
    preview = {"jpg": frame.rgb_jpeg}
    r["depth_valid_fraction"] = round(float(((z>.15)&(z<8)).mean()),3)
    for d in r["detections"]:
        x1,y1,x2,y2 = d["bbox"]
        u,v = (x1+x2)/2,(y1+y2)/2
        for fraction in (1,.5,.25):
            dx,dy = fraction*(x2-x1)/2,fraction*(y2-y1)/2
            xyz = locate(z,(u-dx,v-dy,u+dx,v+dy),projection)
            if xyz is not None:
                d["roi_fraction"] = round(.4*fraction,2)
                break
        d["xyz_m"] = xyz
    y,x = np.nonzero((z[::6,::6]>.15)&(z[::6,::6]<8))
    y*=6
    x*=6
    dist = z[y,x]
    p = projection
    points = np.column_stack(((x-p[2])*dist/p[0],(y-p[6])*dist/p[5],dist,image[y,x,::-1])).astype("<f4")
    preview["points"] = base64.b64encode(points.tobytes()).decode()
    save(dict(r, _preview=preview), "oak")
    return r
