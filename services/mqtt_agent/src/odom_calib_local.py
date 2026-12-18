# -*- coding: utf-8 -*-
"""机载里程计标定：轮距 + 轮路程比例，落盘并热启 base_node。

用途：调试台 L2 经 MQTT getOdomCalib / setOdomCalib 读写。
文件：/home/ws/services/mqtt_agent/config/odom_calib.json（缺省轮距 0.175、路程比例 1.0）。
禁止：不改 Nav2；不发 cmd_vel。
"""
from __future__ import print_function

import json
import os
import subprocess
import time

# 真机默认路径；开发机/探针可用 XDZS_ODOM_CALIB_PATH 覆盖
_DEFAULT_CALIB_PATH = "/home/ws/services/mqtt_agent/config/odom_calib.json"
DEFAULT_SEP = 0.175
DEFAULT_SCALE = 1.0
SEP_MIN, SEP_MAX = 0.10, 0.50
SCALE_MIN, SCALE_MAX = 0.50, 1.50


def _calib_path():
    """落盘路径：env 优先（探针临时文件），否则机载默认。"""
    return os.environ.get("XDZS_ODOM_CALIB_PATH") or _DEFAULT_CALIB_PATH


# 兼容旧引用名（只读当前有效路径的快照；写请用 _calib_path()）
CALIB_PATH = _DEFAULT_CALIB_PATH


def _ros_domain():
    """与 stack_local 对齐：xdzs_ugv=20，其余=0。"""
    for path in (
        "/home/ws/xdzs_onboard/hw_profile",
        "/home/ws/services/mqtt_agent/config/hw_profile",
    ):
        try:
            if os.path.isfile(path):
                with open(path, "r") as f:
                    p = (f.readline() or "").strip()
                if p == "xdzs_ugv":
                    return "20"
        except Exception:
            pass
    return "0"


def _clamp(v, lo, hi, default):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return float(default)
    if x < lo or x > hi:
        return float(default)
    return x


def load_calib():
    """读落盘标定；损坏或缺文件回默认。"""
    out = {
        "wheelSeparation": DEFAULT_SEP,
        "wheelTravelScale": DEFAULT_SCALE,
    }
    path = _calib_path()
    if not os.path.isfile(path):
        return out
    try:
        with open(path, "r") as f:
            raw = json.load(f)
        if isinstance(raw, dict):
            if "wheelSeparation" in raw:
                out["wheelSeparation"] = _clamp(
                    raw.get("wheelSeparation"), SEP_MIN, SEP_MAX, DEFAULT_SEP
                )
            if "wheelTravelScale" in raw:
                out["wheelTravelScale"] = _clamp(
                    raw.get("wheelTravelScale"), SCALE_MIN, SCALE_MAX, DEFAULT_SCALE
                )
    except Exception:
        pass
    return out


def save_calib(wheel_separation, wheel_travel_scale):
    """校验并落盘。"""
    try:
        sep = float(wheel_separation)
    except (TypeError, ValueError):
        return False, "wheelSeparation 无效"
    try:
        scale = float(wheel_travel_scale)
    except (TypeError, ValueError):
        return False, "wheelTravelScale 无效"
    if sep < SEP_MIN or sep > SEP_MAX:
        return False, "wheelSeparation 需在 %.2f～%.2f" % (SEP_MIN, SEP_MAX)
    if scale < SCALE_MIN or scale > SCALE_MAX:
        return False, "wheelTravelScale 需在 %.2f～%.2f" % (SCALE_MIN, SCALE_MAX)
    data = {
        "wheelSeparation": sep,
        "wheelTravelScale": scale,
        "updatedAt": int(time.time()),
    }
    path = _calib_path()
    try:
        d = os.path.dirname(path)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
            f.write("\n")
        os.replace(tmp, path)
    except Exception as e:
        return False, "写盘失败: " + str(e)
    return True, data


def write_base_node_yaml_and_launcher(log_path="/tmp/base_node_odom_calib.log"):
    """按标定写 params yaml + 启动脚本（供 revive/set 共用）。"""
    cal = load_calib()
    sep = float(cal["wheelSeparation"])
    scale = float(cal["wheelTravelScale"])
    yaml_path = "/tmp/base_node_odom_tf.yaml"
    with open(yaml_path, "w") as f:
        f.write(
            "/**:\n"
            "  ros__parameters:\n"
            "    pub_odom_tf: true\n"
            "    odom_frame: odom\n"
            "    base_footprint_frame: base_footprint\n"
            "    wheel_separation: %.6f\n"
            "    wheel_travel_scale: %.6f\n"
            % (sep, scale)
        )
    domain = _ros_domain()
    sh_path = "/tmp/_run_base_node.sh"
    with open(sh_path, "w") as f:
        f.write(
            "#!/bin/bash\n"
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml\n"
            "export ROS_DOMAIN_ID=%s UGV_MODEL=ugv_rover\n"
            "source /opt/ros/humble/setup.bash\n"
            "source /home/ws/third_party/waveshare/ugv/install/setup.bash\n"
            "exec ros2 run ugv_base_node base_node --ros-args "
            "--params-file /tmp/base_node_odom_tf.yaml "
            "-p pub_odom_tf:=true "
            "-p wheel_separation:=%.6f "
            "-p wheel_travel_scale:=%.6f\n"
            % (domain, sep, scale)
        )
    os.chmod(sh_path, 0o755)
    return sh_path, log_path, cal


def restart_base_node_with_calib():
    """杀旧 base_node 并按标定热启。"""
    sh_path, log_path, cal = write_base_node_yaml_and_launcher()
    # 只杀真实二进制 / ros2 run 父进程
    subprocess.call(
        ["pkill", "-f", "/ugv_base_node/lib/ugv_base_node/base_node"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    subprocess.call(
        ["pkill", "-f", "ros2 run ugv_base_node base_node"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(1.0)
    subprocess.Popen(
        ["bash", "-lc", "nohup %s >%s 2>&1 &" % (sh_path, log_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(1.5)
    return True, {
        "wheelSeparation": cal["wheelSeparation"],
        "wheelTravelScale": cal["wheelTravelScale"],
        "applied": True,
        "message": "已落盘并热启 base_node",
    }


def get_odom_calib(payload=None):
    """回读落盘值；可选附带运行中 ros2 param。

    慢点曾是：base_node 不在时串行两次 ``timeout 4 ros2 param get`` ≈8s。
    现改为：先短超时探节点；不在线直接跳过；在线时每参 ≤1.2s，总壳 ≤5s。
    payload.skipLive=true 只读文件（调试台「读取」默认走文件+快速 live）。
    """
    cal = load_calib()
    live_sep = None
    live_scale = None
    payload = payload or {}
    skip_live = str(payload.get("skipLive") or "").lower() in ("1", "true", "yes")
    live_probed = False
    if not skip_live:
        try:
            env = os.environ.copy()
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = "/tmp/fastdds_no_shm.xml"
            env["ROS_DOMAIN_ID"] = _ros_domain()
            # 节点探测 1.5s；不在则绝不拖两个 4s timeout
            cmd = (
                "source /opt/ros/humble/setup.bash >/dev/null 2>&1; "
                "source /home/ws/third_party/waveshare/ugv/install/setup.bash >/dev/null 2>&1; "
                "if ! timeout 1.5 ros2 node list 2>/dev/null | grep -qE '(^|/)base_node$'; then "
                "  echo NO_BASE_NODE; exit 0; "
                "fi; "
                "timeout 1.2 ros2 param get /base_node wheel_separation 2>/dev/null; "
                "timeout 1.2 ros2 param get /base_node wheel_travel_scale 2>/dev/null"
            )
            proc = subprocess.run(
                ["bash", "-lc", cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                universal_newlines=True,
                timeout=5,
                env=env,
            )
            text = proc.stdout or ""
            live_probed = "NO_BASE_NODE" not in text
            for line in text.splitlines():
                if "Double value is:" in line:
                    try:
                        val = float(line.split(":")[-1].strip())
                    except ValueError:
                        continue
                    if live_sep is None:
                        live_sep = val
                    elif live_scale is None:
                        live_scale = val
        except Exception:
            pass
    hint = "几何轮距建议 0.175；直线偏长可把 wheelTravelScale 调到约 0.85"
    if skip_live:
        hint = hint + "（仅文件）"
    elif not live_probed:
        hint = hint + "（base_node 未运行，跳过读参）"
    elif live_sep is None and live_scale is None:
        hint = hint + "（运行参未取到）"
    body = {
        "wheelSeparation": cal["wheelSeparation"],
        "wheelTravelScale": cal["wheelTravelScale"],
        "liveWheelSeparation": live_sep,
        "liveWheelTravelScale": live_scale,
        "file": _calib_path(),
        "liveProbed": bool(live_probed) if not skip_live else False,
        "hint": hint,
    }
    return True, json.dumps(body, ensure_ascii=False)


def set_odom_calib(payload=None):
    """写入标定并热启 base_node。

    开发机/探针：设 XDZS_ODOM_CALIB_SKIP_RESTART=1 只落盘不热启（无 ROS 时避免 pkill 失败）。
    """
    payload = payload or {}
    cal = load_calib()
    sep = payload.get("wheelSeparation", cal["wheelSeparation"])
    scale = payload.get("wheelTravelScale", cal["wheelTravelScale"])
    ok, res = save_calib(sep, scale)
    if not ok:
        return False, str(res)
    if os.environ.get("XDZS_ODOM_CALIB_SKIP_RESTART") == "1":
        return True, json.dumps({
            "wheelSeparation": res["wheelSeparation"],
            "wheelTravelScale": res["wheelTravelScale"],
            "applied": False,
            "message": "已落盘（SKIP_RESTART=1，未热启 base_node）",
        }, ensure_ascii=False)
    ok2, applied = restart_base_node_with_calib()
    if not ok2:
        return False, "落盘成功但热启失败"
    return True, json.dumps(applied, ensure_ascii=False)
