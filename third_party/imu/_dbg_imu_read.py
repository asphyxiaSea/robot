# -*- coding: utf-8 -*-
import json, math, re, subprocess, time
DOMAIN = "20"

def bash(inner, t=6):
    cmd = (
        "source /opt/ros/humble/setup.bash; "
        "source /home/ws/third_party/imu/install/setup.bash 2>/dev/null || true; "
        "export ROS_DOMAIN_ID=%s; %s" % (DOMAIN, inner)
    )
    return subprocess.getoutput("timeout %s bash -lc %s" % (t, repr(cmd)))

def fnum(key, text):
    m = re.search(r"(?m)^\s*%s:\s*([-+eE0-9.]+)\s*$" % key, text or "")
    return float(m.group(1)) if m else None

def block(prefix, text):
    m = re.search(r"(?ms)^%s:\n((?:^[ \t]+.*\n)+)" % prefix, text or "")
    if not m:
        return None
    body = m.group(1)
    d = {}
    for k in ("x", "y", "z", "w"):
        v = fnum(k, body)
        if v is not None:
            d[k] = v
    return d or None

running = (bash("pgrep -x lpms_ig2_node >/dev/null && echo YES || echo NO", 3) or "").strip().endswith("YES")
topics = [ln.strip() for ln in (bash("ros2 topic list 2>/dev/null", 8) or "").splitlines() if "imu" in ln.lower()]
out = {
    "ok": False, "running": running, "topics": topics,
    "topic": "/imu/ig2/data", "driver": "LPMS-IG2",
    "port": "/dev/ttyUSB0", "frame_id": None,
    "orientation": None, "rpy_deg": None, "rpy_rad": None,
    "angular_velocity": None, "linear_acceleration": None,
    "mag": None, "error": None, "ts": int(time.time()),
}
if not running:
    out["error"] = "lpms_ig2_node_not_running"
    print(json.dumps(out))
    raise SystemExit(0)
raw = bash("ros2 topic echo /imu/ig2/data --once 2>/dev/null", 5)
fm = re.search(r"(?m)^\s*frame_id:\s*(.*)\s*$", raw or "")
frame = fm.group(1).strip().strip("'\"") if fm else None
ori = block("orientation", raw)
gyr = block("angular_velocity", raw)
acc = block("linear_acceleration", raw)
if not ori:
    out["error"] = "no_imu_msg"
    out["raw"] = (raw or "")[-500:]
    print(json.dumps(out))
    raise SystemExit(0)
x, y, z, w = ori.get("x", 0), ori.get("y", 0), ori.get("z", 0), ori.get("w", 1)
sinr = 2 * (w * x + y * z); cosr = 1 - 2 * (x * x + y * y); roll = math.atan2(sinr, cosr)
sinp = 2 * (w * y - z * x)
pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
siny = 2 * (w * z + x * y); cosy = 1 - 2 * (y * y + z * z); yaw = math.atan2(siny, cosy)
out.update({
    "ok": True, "frame_id": frame or "imu_ig2_link",
    "orientation": ori, "angular_velocity": gyr, "linear_acceleration": acc,
    "rpy_rad": {"roll": roll, "pitch": pitch, "yaw": yaw},
    "rpy_deg": {
        "roll": round(roll * 180 / math.pi, 2),
        "pitch": round(pitch * 180 / math.pi, 2),
        "yaw": round(yaw * 180 / math.pi, 2),
    },
})
mraw = bash("ros2 topic echo /imu/ig2/mag --once 2>/dev/null", 4)
mb = block("magnetic_field", mraw)
if mb:
    out["mag"] = mb
print(json.dumps(out))
