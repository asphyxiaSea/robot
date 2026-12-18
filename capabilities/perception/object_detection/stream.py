"""Submit a local video or USB camera to the service. Emit one JSON line per frame."""
import sys,time,http.client,urllib.parse
import cv2

source, camera = sys.argv[1:3]
cap = cv2.VideoCapture(int(source) if source.isdecimal() else source)
if not cap.isOpened():
    raise SystemExit("Cannot open source")
conn = http.client.HTTPConnection("127.0.0.1",19463,timeout=10)
try:
    frame = 0
    while True:
        ok, image = cap.read()
        if not ok:
            break
        timestamp = time.time_ns()
        frame += 1
        params = urllib.parse.urlencode(dict(camera_id=camera,frame_id=frame,timestamp_ns=timestamp))
        ok, jpeg = cv2.imencode(".jpg",image)
        if not ok:
            continue
        conn.request("POST","/frame?"+params,jpeg.tobytes(),{"Content-Type":"image/jpeg"})
        response = conn.getresponse()
        body = response.read().decode()
        if response.status == 409:
            time.sleep(.25)
        elif response.status != 200:
            raise RuntimeError(body)
        else:
            print(body,flush=True)
finally:
    cap.release()
    conn.close()
