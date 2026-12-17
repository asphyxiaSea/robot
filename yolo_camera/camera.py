import cv2, time, json, http.client, os, sys
import numpy as np
from pathlib import Path

cv2.setNumThreads(1)
camera = sys.argv[1]
seq = 0
cache = Path("/run/user") / str(os.getuid()) / "vision"
if camera != "oak":
    cache.mkdir(exist_ok=True)


def send(image, stamp, depth=None, info=None):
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
    if depth is not None:
        from oak_xyz import locate
        r["optical_frame"] = info.header.frame_id
        r["depth_delta_ms"] = round((ns(depth)-stamp)/1e6,3)
        z = np.ndarray(image.shape[:2],">u2" if depth.is_bigendian else "<u2",buffer=depth.data,strides=(depth.step,2)).astype(float)*.001
        r["depth_valid_fraction"] = round(float(((z>.15)&(z<8)).mean()),3)
        for d in r["detections"]:
            x1,y1,x2,y2 = d["bbox"]
            u,v = (x1+x2)/2,(y1+y2)/2
            for fraction in (1,.5,.25):
                dx,dy = fraction*(x2-x1)/2,fraction*(y2-y1)/2
                xyz = locate(z,(u-dx,v-dy,u+dx,v+dy),info.p)
                if xyz is not None:
                    d["roi_fraction"] = round(.4*fraction,2)
                    break
            d["xyz_m"] = xyz
        msg = String(data=json.dumps(r))
        if not rclpy.ok(): return
        pub.publish(msg)
        y,x = np.nonzero((z[::6,::6]>.15)&(z[::6,::6]<8))
        y*=6
        x*=6
        dist = z[y,x]
        p = info.p
        points = np.column_stack(((x-p[2])*dist/p[0],(y-p[6])*dist/p[5],dist,image[y,x,::-1])).astype("<f4")
        preview["points"] = base64.b64encode(points.tobytes()).decode()
        r["_preview"] = preview
        print(json.dumps(r),flush=True)
    else:
        r["_preview"] = preview
        save(r)


def save(r):
    preview = r.pop("_preview")
    tmp = cache / (camera+".new")
    tmp.write_text(json.dumps(dict(**preview,result=r)))
    tmp.replace(cache / (camera+".live"))
    tmp = cache / (camera+".tmp")
    tmp.write_text(json.dumps(r))
    tmp.replace(cache / (camera+".json"))


def ns(m):
    t = m.header.stamp
    return t.sec*10**9+t.nanosec


last = 0
def pair(im,d,k):
    global last
    if time.monotonic()-last < .19:
        return
    last = time.monotonic()
    if not (im.width==d.width==k.width and im.height==d.height==k.height and
            im.header.frame_id==d.header.frame_id==k.header.frame_id and
            d.encoding=="16UC1" and im.encoding in ("rgb8","bgr8")):
        raise ValueError((im.header.frame_id,d.header.frame_id,k.header.frame_id,im.encoding,d.encoding))
    image = np.ndarray((im.height,im.width,3),"u1",buffer=im.data,strides=(im.step,3,1))
    send(image if im.encoding=="bgr8" else image[:,:,::-1],ns(im),d,k)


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


if camera=="oak":
    import rclpy, message_filters as mf
    from sensor_msgs.msg import Image,CameraInfo
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data as qos
    rclpy.init()
    node = rclpy.create_node("yolo_oak")
    pub = node.create_publisher(String,"/perception/oak/detections",5)
    subs = [mf.Subscriber(node,t,"/oak/"+name,qos_profile=qos) for t,name in
            [(Image,"rgb/image_rect"),(Image,"stereo/image_raw"),(CameraInfo,"rgb/camera_info")]]
    sync = mf.ApproximateTimeSynchronizer(subs,10,.02)
    sync.registerCallback(pair)
    import fcntl
    guard = open("/tmp/yolo_oak_camera.lock","w")
    fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
    import select
    poller = select.poll()
    poller.register(sys.stdout,select.POLLERR|select.POLLHUP)
    while rclpy.ok() and not poller.poll(0):
        rclpy.spin_once(node,timeout_sec=.5)
elif camera=="hik":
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
elif camera=="relay":
    camera="oak"
    for line in sys.stdin:
        if line.startswith('{"camera_id":'):
            save(json.loads(line))



