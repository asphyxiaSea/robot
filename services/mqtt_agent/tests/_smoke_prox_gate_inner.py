import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
# -*- coding: utf-8 -*-
import json
from proximity_local import gate_teleop_cmd, fetch_proximity

def check(name, ok, detail=""):
    print(("PASS" if ok else "FAIL"), name, detail)
    return 0 if ok else 1

fail = 0
lin, ang, info = gate_teleop_cmd(-0.2, 0.3, {
    "present": True, "zoneRear": "stop", "minRearMm": 120,
    "zoneFront": "clear", "minFrontMm": 900,
})
fail += check("stop_rear", lin == 0.0 and abs(ang - 0.3) < 1e-9 and info.get("action") == "stop", info)

lin, ang, info = gate_teleop_cmd(-0.2, 0.0, {
    "present": True, "zoneRear": "warn", "minRearMm": 400,
    "zoneFront": "clear", "minFrontMm": 900,
})
fail += check(
    "warn_rear_scale",
    abs(lin + 0.07) < 1e-6 and info.get("action") == "scale",
    {"lin": lin, "info": info},
)

lin, ang, info = gate_teleop_cmd(0.2, 0.0, {
    "present": True, "zoneRear": "clear", "minRearMm": 900,
    "zoneFront": "stop", "minFrontMm": 100,
})
fail += check(
    "forward_stop",
    lin == 0.0 and info.get("action") == "stop" and info.get("side") == "front",
    info,
)

lin, ang, info = gate_teleop_cmd(0.0, 0.3, {
    "present": True,
    "zoneLeft": "stop", "minLeftMm": 100,
    "zoneRight": "clear", "minRightMm": 900,
    "zoneFront": "clear", "zoneRear": "clear",
})
fail += check(
    "turn_left_stop",
    abs(lin) < 1e-9 and ang == 0.0 and info.get("action") == "stop" and info.get("side") == "left",
    info,
)

lin, ang, info = gate_teleop_cmd(0.0, -0.4, {
    "present": True,
    "zoneRight": "warn", "minRightMm": 400,
    "zoneLeft": "clear", "minLeftMm": 900,
    "zoneFront": "clear", "zoneRear": "clear",
})
fail += check(
    "turn_right_warn_scale",
    abs(ang + 0.14) < 1e-6 and info.get("action") == "scale" and info.get("side") == "right",
    {"ang": ang, "info": info},
)

lin, ang, info = gate_teleop_cmd(-0.2, 0.0, {"present": False})
fail += check("no_sensor", abs(lin + 0.2) < 1e-9 and info.get("action") == "skip_no_sensor", info)

live = fetch_proximity(force=True)
print("LIVE", json.dumps({
    "present": live.get("present"),
    "minRearMm": live.get("minRearMm"),
    "zoneRear": live.get("zoneRear"),
    "minFrontMm": live.get("minFrontMm"),
    "zoneFront": live.get("zoneFront"),
    "minLeftMm": live.get("minLeftMm"),
    "zoneLeft": live.get("zoneLeft"),
    "minRightMm": live.get("minRightMm"),
    "zoneRight": live.get("zoneRight"),
}, ensure_ascii=False))
if live.get("present"):
    lin, ang, info = gate_teleop_cmd(-0.15, 0.0, live)
    print("LIVE_GATE", json.dumps({"lin": lin, "info": info}, ensure_ascii=False))

print("SUMMARY_FAIL", fail)
