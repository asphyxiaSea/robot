# -*- coding: utf-8 -*-
from pathlib import Path

paths = [
    Path("/home/ws/ugv_ws/install/ugv_bringup/share/ugv_bringup/launch/bringup_lidar.launch.py"),
    Path("/home/ws/ugv_ws/src/ugv_main/ugv_bringup/launch/bringup_lidar.launch.py"),
]
for p in paths:
    if not p.is_file():
        print("MISS", p)
        continue
    t = p.read_text(encoding="utf-8", errors="replace")
    old = t
    t = t.replace(
        "package='imu_filter_madgwick_DISABLED_BY_XDZS'",
        "package='imu_filter_madgwick'",
    ).replace(
        'package="imu_filter_madgwick_DISABLED_BY_XDZS"',
        'package="imu_filter_madgwick"',
    )
    needle = "imu_filter_node = Node(\n        package='imu_filter_madgwick',"
    repl = (
        "imu_filter_node = Node(\n"
        "        condition=IfCondition('false'),\n"
        "        package='imu_filter_madgwick',"
    )
    if "condition=IfCondition('false')" not in t and needle in t:
        t = t.replace(needle, repl)
    if "IfCondition" in t and "from launch.conditions import IfCondition" not in t:
        t = "from launch.conditions import IfCondition\n" + t
    if t == old:
        print("NOCHANGE", p)
        print(" disabled=", ("DISABLED_BY_XDZS" in t), " cond=", ("condition=IfCondition" in t))
    else:
        bak = Path(str(p) + ".bak_teleop_fix")
        if not bak.is_file():
            bak.write_text(old, encoding="utf-8")
        p.write_text(t, encoding="utf-8")
        print("PATCHED", p)
