import cv2, time, json, http.client, os, sys
import numpy as np
from pathlib import Path

cv2.setNumThreads(1)
camera = sys.argv[1] if __name__ == "__main__" else None
seq = 0
cache = Path("/run/user") / str(os.getuid()) / "vision"
cache.mkdir(exist_ok=True)


def send(image, stamp):
    global seq
    seq += 1
    conn = http.client.HTTPConnection("127.0.0.1",19463,timeout=4)
    try:
        body = cv2.imencode(".jpg", image,[cv2.IMWRITE_JPEG_QUALITY,88])[1].tobytes()
        conn.request("POST",f"/frame?camera_id={camera}&frame_id={seq}&timestamp_ns={stamp}",body,{"Content-Type":"image/jpeg"})
        resp = conn.getresponse()
        if resp.status == 409:
            return
        if resp.status != 200:
            raise RuntimeError(resp.status)
        r = json.loads(resp.read())
        assert (r["frame_id"],r["timestamp_ns"],r["camera_id"]) == (seq,stamp,camera)
    except (OSError,http.client.HTTPException,RuntimeError) as e:
        print(e,file=sys.stderr)
        time.sleep(.5)
        return
    finally:
        conn.close()
    import base64
    small = image if image.shape[1]<=960 else cv2.resize(image,(960,round(image.shape[0]*960/image.shape[1])),interpolation=cv2.INTER_AREA)
    preview = {"jpg":base64.b64encode(cv2.imencode(".jpg",small,[cv2.IMWRITE_JPEG_QUALITY,78])[1]).decode()}
    r["_preview"] = preview
    save(r)


def save(r, camera=camera):
    preview = r.pop("_preview")
    tmp = cache / (camera+".new")
    tmp.write_text(json.dumps(dict(**preview,result=r)))
    tmp.replace(cache / (camera+".live"))
    tmp = cache / (camera+".tmp")
    tmp.write_text(json.dumps(r))
    tmp.replace(cache / (camera+".json"))


def hik():
    import ctypes as c
    sys.path.insert(0,str(Path.home()/"xdzs_hik_stream"))
    import snap_jpeg as s
    devices = s.MV_CC_DEVICE_INFO_LIST()
    def check(ret):
        if ret:
            raise RuntimeError(hex(ret))
    check(s.MvCamera.MV_CC_EnumDevices(s.MV_USB_DEVICE,devices))
    if devices.nDeviceNum != 1:
        raise RuntimeError("Expected one MVS USB camera")
    cam = s.MvCamera()
    check(cam.MV_CC_CreateHandle(c.cast(devices.pDeviceInfo[0],c.POINTER(s.MV_CC_DEVICE_INFO)).contents))
    try:
        check(cam.MV_CC_OpenDevice(s.MV_ACCESS_Exclusive,0))
        size = int(s._try_int(cam,"PayloadSize")["cur"])
        buf = (c.c_ubyte*size)()
        f = s.MV_FRAME_OUT_INFO_EX()
        cam.MV_CC_SetImageNodeNum(2)
        check(cam.MV_CC_StartGrabbing())
        while True:
            check(cam.MV_CC_GetOneFrameTimeout(c.byref(buf),size,f,4000))
            stamp = time.time_ns()
            image = s._raw_to_bgr(np.ctypeslib.as_array(buf),f.nWidth,f.nHeight,f.nFrameLen,f.enPixelType)
            send(image,stamp)
            time.sleep(.12)
    finally:
        cam.MV_CC_StopGrabbing()
        cam.MV_CC_CloseDevice()
        cam.MV_CC_DestroyHandle()


if camera=="hik":
    hik()
elif camera=="usb":
    cap = cv2.VideoCapture(str(next(Path("/dev/v4l/by-id").glob("usb-Xitech*index0"))),cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FPS,10)
    cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    while True:
        ok, image = cap.read()
        if not ok:
            raise RuntimeError("USB read failed")
        send(image,time.time_ns())
        time.sleep(.15)
