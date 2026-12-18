import json, statistics
from urllib.request import urlopen, Request
from urllib.error import HTTPError
from pathlib import Path

url = "http://127.0.0.1:19463"
data = Path("bus.jpg").read_bytes()


def call(endpoint, body=None, method=None):
    req = Request(url+endpoint,body,method=method,headers={"Content-Type":"application/json" if method else "image/jpeg"})
    with urlopen(req,timeout=10) as r:
        return json.load(r)


if __name__ == "__main__":
    print(call("/health"))
    times = []
    for i in range(11):
        r = call(f"/detect?camera_id=sample&frame_id={i}&timestamp_ns=1234567890123456789",data)
        assert r["frame_id"]==i and r["timestamp_ns"]==1234567890123456789
        assert {"person","bus"} <= {d["label"] for d in r["detections"]}
        times.append(r["inference_ms"])
    print(r["backend"], "median ms",statistics.median(times[1:]))
    try:
        call("/config/test_probe",b'{"classes":[5],"enabled":false}',"PUT")
        for path,body,code in [("/frame?camera_id=test_probe",data,409),("/detect",b"bad",422)]:
            try:
                call(path,body)
                raise AssertionError(path)
            except HTTPError as e:
                assert e.code==code
        assert {d["label"] for d in call("/detect?camera_id=test_probe",data)["detections"]}=={"bus"}
        assert len(call("/frame?camera_id=sample",data)["detections"])>1
    finally:
        call("/config/test_probe",method="DELETE")
    print("PASS")
