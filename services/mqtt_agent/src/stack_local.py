# -*- coding: utf-8 -*-
"""机载 stack 白名单本地执行（M3 cmd/stack）。

用途：Agent 收到 cmd/stack 后在本机执行，与平台 OnboardStackOrchestrator SSH 命令对齐。
禁止：非白名单动作；多 Agent 进程用文件锁互斥。
说明：stopMapping 在 INT/TERM 无效时允许对 slam_gmapping 升级 KILL（真机已见信号后僵死）。
"""
from __future__ import print_function

import os
import subprocess
import time

try:
    import fcntl
except ImportError:
    fcntl = None

# 微雪默认栈
_ENV_PREFIX_WEIXUE = (
    "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml ROS_DOMAIN_ID=0 "
    "UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld06; "
    "source /opt/ros/humble/setup.bash; "
    "source /home/ws/third_party/waveshare/ugv/install/setup.bash; "
    "cd /home/ws/third_party/waveshare/ugv; "
)

# 原型机 xdzs_ugv：DOMAIN=20，雷达/建图在 lidar_ws，底盘仍暂借 third_party/waveshare/ugv
_ENV_PREFIX_XDZS = (
    "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml ROS_DOMAIN_ID=20 "
    "UGV_MODEL=ugv_rover; "
    "source /opt/ros/humble/setup.bash; "
    "source /home/ws/third_party/waveshare/ugv/install/setup.bash 2>/dev/null || true; "
    "source /home/ws/third_party/lidar/install/setup.bash 2>/dev/null || true; "
    "cd /home/ws; "
)

# 全档案统一根目录：一车只装一套系统，不必按 hwProfile 再拆 map_list
_MAP_LIST_BASE = "/home/ws/third_party/waveshare/ugv/src/ugv_main/ugv_nav/maps/map_list"

_YD_PARAMS = (
    "/home/ws/third_party/lidar/src/ydlidar_ros2_driver-master/params/ydlidar_4ros.yaml"
)
_SLAM_PARAMS = "/home/ws/third_party/lidar/slam_params.yaml"


def _hw_profile():
    """当前硬件档案；缺省 weixue_ugv。"""
    try:
        from upgrade_local import read_hw_profile

        p = str(read_hw_profile() or "").strip()
        if p:
            return p
    except Exception:
        pass
    for path in (
        "/home/ws/xdzs_onboard/hw_profile",
        "/home/ws/services/mqtt_agent/config/hw_profile",
    ):
        try:
            if os.path.isfile(path):
                with open(path, "r") as f:
                    p = (f.readline() or "").strip()
                if p:
                    return p
        except Exception:
            pass
    return "weixue_ugv"


def _is_xdzs():
    return _hw_profile() == "xdzs_ugv"


def _ros_domain():
    return "20" if _is_xdzs() else "0"


def _env_prefix():
    return _ENV_PREFIX_XDZS if _is_xdzs() else _ENV_PREFIX_WEIXUE


def _map_list_base():
    return _MAP_LIST_BASE


class _EnvPrefixProxy(object):
    """兼容历史 ``ENV_PREFIX + script`` 写法，按档案动态取前缀。"""

    def __add__(self, other):
        return _env_prefix() + str(other)

    def __radd__(self, other):
        return str(other) + _env_prefix()

    def __str__(self):
        return _env_prefix()


ENV_PREFIX = _EnvPrefixProxy()

ALLOWED = frozenset(
    [
        "ensureChassis",
        "lidarStart",
        "lidarStop",
        "lidarRestart",
        "startNav2",
        "stopNav2",
        "startMapping",
        "stopMapping",
        "saveMapping",
        "startExplore",
        "stopExplore",
        "ensureMadgwick",
        "reviveOdom",
        "ensureLaserFilter",
        "clearLocalCostmap",
        "getOdomCalib",
        "setOdomCalib",
        # 调试台无 SSH 重启（优先由 agent 拦截；此处作兼容兜底）
        "restartAgent",
        "restartSensorHub",
    ]
)

LOCK_PATH = "/tmp/mqtt_agent_stack.lock"


def _map_list_base_attr():
    """供外部 ``from stack_local import MAP_LIST_BASE`` 的兼容属性。"""
    return _map_list_base()


# 兼容：模块属性按调用时档案解析（勿在 import 时钉死路径）
class _MapListBaseProxy(object):
    def __str__(self):
        return _map_list_base()

    def __add__(self, other):
        return _map_list_base() + str(other)

    def __radd__(self, other):
        return str(other) + _map_list_base()


MAP_LIST_BASE = _MapListBaseProxy()


def _mission_busy_reason():
    """任务占位忙则返回拒因；模块缺失时放行（兼容旧部署）。"""
    try:
        from onboard_state import busy_reason
        return busy_reason()
    except Exception:
        return None


def _set_nav2_status_safe(status, detail="", map_id="", map_dir=""):
    """写 Nav2 启停权威态；模块缺失时忽略。"""
    try:
        from onboard_state import set_nav2_status
        set_nav2_status(status, detail=detail, map_id=map_id, map_dir=map_dir)
    except Exception:
        pass


def _set_mapping_status_safe(status, detail="", dir_name="", display_name=""):
    """写建图会话权威态；模块缺失时忽略。"""
    try:
        from onboard_state import set_mapping_status
        set_mapping_status(
            status, detail=detail, dir_name=dir_name, display_name=display_name
        )
    except Exception:
        pass


def _set_mode_safe(mode, allow_from_mission=False):
    try:
        from onboard_state import try_set_mode
        ok, res = try_set_mode(mode, allow_from_mission=allow_from_mission)
        return ok, ("" if ok else str(res))
    except Exception as e:
        return True, "mode_skip:" + str(e)


def _load_vel_prefs():
    try:
        from onboard_state import load_state
        st = load_state()
        v = st.get("velChain") or {}
        return {
            "preferCmdVelNavRelay": bool(v.get("preferCmdVelNavRelay", True)),
            "useCollisionMonitor": bool(v.get("useCollisionMonitor", False)),
        }
    except Exception:
        return {"preferCmdVelNavRelay": True, "useCollisionMonitor": False}


def _persist_home_from_payload(payload):
    """startNav2 可带 home{x,y,theta,mapId} 写入机载。"""
    if not payload or not isinstance(payload, dict):
        return
    home = payload.get("home")
    if not isinstance(home, dict):
        # 也接受顶层 x/y/theta + mapId
        if payload.get("homeX") is None and payload.get("x") is None:
            return
        home = {
            "mapId": payload.get("mapId") or payload.get("homeMapId") or "",
            "x": payload.get("homeX", payload.get("x")),
            "y": payload.get("homeY", payload.get("y")),
            "theta": payload.get("homeTheta", payload.get("theta")),
        }
    try:
        from onboard_state import set_home
        set_home(home)
    except Exception:
        pass


def _ensure_cmd_vel_nav_relay():
    """当 /cmd_vel_nav 无订阅时直中继到 /cmd_vel，避免 Nav2 有 goal 车不动。

    与 smoothed→cmd_vel 中继互补：部分机载 smoother 未挂上 cmd_vel_nav。
    """
    import base64

    check = (
        ENV_PREFIX
        + "n=$(timeout 3 ros2 topic info /cmd_vel_nav 2>/dev/null "
        + "| sed -n 's/.*Subscription count: //p' | head -1); "
        + "n=${n:-0}; "
        + "if [ \"$n\" -ge 1 ]; then echo NAV_SUB_OK n=$n; "
        + "elif pgrep -f '/tmp/cmdvel_nav_rela[y].py' >/dev/null 2>&1; then "
        + "echo NAV_RELAY_ALREADY; else echo NAV_SUB_MISSING; fi; true"
    )
    ok_c, msg_c = _run_shell(check, 20)
    if ok_c and ("NAV_SUB_OK" in str(msg_c) or "NAV_RELAY_ALREADY" in str(msg_c)):
        return True, str(msg_c)

    relay_py = (
        "#!/usr/bin/env python3\n"
        "import rclpy\n"
        "from rclpy.node import Node\n"
        "from geometry_msgs.msg import Twist\n"
        "rclpy.init()\n"
        "n = Node('cmdvel_nav_relay')\n"
        "pub = n.create_publisher(Twist, '/cmd_vel', 10)\n"
        "n.create_subscription(Twist, '/cmd_vel_nav', lambda m: pub.publish(m), 10)\n"
        "n.get_logger().info('relay cmd_vel_nav to cmd_vel')\n"
        "rclpy.spin(n)\n"
    )
    b64 = base64.b64encode(relay_py.encode("utf-8")).decode("ascii")
    script = (
        ENV_PREFIX
        + "for p in $(pgrep -f '/tmp/cmdvel_nav_rela[y].py' 2>/dev/null); do "
        + "kill -KILL \"$p\" 2>/dev/null || true; done\n"
        + "echo " + b64 + " | base64 -d > /tmp/cmdvel_nav_relay.py\n"
        + "chmod +x /tmp/cmdvel_nav_relay.py\n"
        + "nohup python3 -u /tmp/cmdvel_nav_relay.py >/tmp/cmdvel_nav_relay.log 2>&1 &\n"
        + "sleep 1\n"
        + "if pgrep -f '/tmp/cmdvel_nav_rela[y].py' >/dev/null 2>&1; then "
        + "echo NAV_RELAY_STARTED; else echo NAV_RELAY_FAIL; "
        + "tail -20 /tmp/cmdvel_nav_relay.log 2>/dev/null; exit 1; fi\n"
        + "true\n"
    )
    return _run_shell(script, 30)


class _FileLock(object):
    """跨进程互斥，避免多 Agent 叠启 Nav2/雷达。"""

    def __init__(self, path):
        self.path = path
        self.fd = None

    def __enter__(self):
        self.fd = open(self.path, "w")
        if fcntl is not None:
            fcntl.flock(self.fd.fileno(), fcntl.LOCK_EX)
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            if fcntl is not None and self.fd is not None:
                fcntl.flock(self.fd.fileno(), fcntl.LOCK_UN)
        finally:
            if self.fd is not None:
                self.fd.close()


def _run_shell(script, timeout=120):
    """执行 bash 片段，返回 (ok, msg)。"""
    try:
        proc = subprocess.run(
            ["bash", "-lc", script],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
            universal_newlines=True,
        )
        out = (proc.stdout or "").strip()
        ok = proc.returncode == 0
        msg = out[-500:] if out else ("exit=%s" % proc.returncode)
        return ok, msg
    except subprocess.TimeoutExpired:
        return False, "timeout"
    except Exception as e:
        return False, str(e)


def _write_base_node_launcher(log_path="/tmp/base_node_tf.log"):
    """把启动脚本写到磁盘，避免 bash -c 命令行含 base_node 被 pgrep 误杀自身。

    优先带上 odom_calib.json 中的轮距/路程比例（调试台可改）。
    """
    try:
        from odom_calib_local import write_base_node_yaml_and_launcher

        sh_path, log_path2, _cal = write_base_node_yaml_and_launcher(log_path)
        return sh_path, log_path2
    except Exception:
        pass
    yaml_path = "/tmp/base_node_odom_tf.yaml"
    with open(yaml_path, "w") as f:
        f.write(
            "/**:\n"
            "  ros__parameters:\n"
            "    pub_odom_tf: true\n"
            "    odom_frame: odom\n"
            "    base_footprint_frame: base_footprint\n"
            "    wheel_separation: 0.175\n"
            "    wheel_travel_scale: 1.0\n"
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
            "-p pub_odom_tf:=true -p odom_frame:=odom "
            "-p base_footprint_frame:=base_footprint "
            "-p wheel_separation:=0.175 -p wheel_travel_scale:=1.0\n"
            % domain
        )
    os.chmod(sh_path, 0o755)
    return sh_path, log_path


def _base_node_running():
    """探测真实 base_node 二进制（模式串 [b] 避免命中本检查命令）。"""
    ok, msg = _run_shell(
        "pgrep -f '/ugv_base_node/lib/ugv_base_node/[b]ase_node' >/dev/null 2>&1 "
        "&& echo YES || echo NO",
        10,
    )
    return bool(ok) and "YES" in str(msg or "")


def _write_lidar_static_tf_launchers():
    """落盘 static TF 启动脚本，避免 bash -lc 命令行含节点名被 pgrep/pkill 误伤自身。

    域随 hwProfile：xdzs_ugv=20；微雪=0。xdzs 雷达系用 laser（见 _lidar_start_xdzs），
    本函数仍只服务微雪 base_lidar_link；原型机 ensure_chassis 不再强依赖它。
    """
    domain = _ros_domain()
    fb_sh = "/tmp/_run_static_tf_footprint.sh"
    bl_sh = "/tmp/_run_static_tf_lidar.sh"
    with open(fb_sh, "w") as f:
        f.write(
            "#!/bin/bash\n"
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml\n"
            "export ROS_DOMAIN_ID=%s\n"
            "source /opt/ros/humble/setup.bash\n"
            "source /home/ws/third_party/waveshare/ugv/install/setup.bash\n"
            "exec ros2 run tf2_ros static_transform_publisher \\\n"
            "  0.000460087791654118 0 0.08 0 0 0 base_footprint base_link \\\n"
            "  --ros-args -r __node:=static_tf_footprint_base\n"
            % domain
        )
    with open(bl_sh, "w") as f:
        f.write(
            "#!/bin/bash\n"
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml\n"
            "export ROS_DOMAIN_ID=%s\n"
            "source /opt/ros/humble/setup.bash\n"
            "source /home/ws/third_party/waveshare/ugv/install/setup.bash\n"
            "exec ros2 run tf2_ros static_transform_publisher \\\n"
            "  0.0398145505519817 0 0.04 1.5708 0 0 base_link base_lidar_link \\\n"
            "  --ros-args -r __node:=static_tf_base_lidar\n"
            % domain
        )
    os.chmod(fb_sh, 0o755)
    os.chmod(bl_sh, 0o755)
    return fb_sh, bl_sh


def _static_tf_publisher_alive(parent_frame, child_frame):
    """查真实 static_transform_publisher 进程（读 /proc，不靠易自匹配的 pgrep -f）。"""
    try:
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            if "static_transform_publisher" not in raw:
                continue
            if parent_frame in raw and child_frame in raw:
                return True
    except (IOError, OSError):
        pass
    return False


def _tf_echo_ok(parent_frame, child_frame, timeout_sec=4):
    """tf2_echo 能读到 Translation 则认为该链可用。"""
    script = (
        ENV_PREFIX
        + "timeout %d ros2 run tf2_ros tf2_echo %s %s 2>/dev/null | grep -q Translation"
        % (int(timeout_sec), parent_frame, child_frame)
    )
    ok, _msg = _run_shell(script, timeout_sec + 8)
    return bool(ok)


def _ensure_lidar_static_tf():
    """补齐 base_footprint→base_link→base_lidar_link（URDF yaw=π/2）。

    厂商 namespaced robot_state_publisher 常不把固定关节发到默认 TF 树，
    gmapping / 预览会缺雷达系；与 ugv_rover.urdf 中 base_lidar_link_joint 对齐。
    static_transform_publisher 参数顺序：x y z yaw pitch roll（非 URDF rpy 顺序）。

    注意：禁止在 bash -lc 大段脚本里 pgrep/pkill 节点名——脚本自身 cmdline 含同名会误判存活并自杀。
    """
    fb_sh, bl_sh = _write_lidar_static_tf_launchers()
    parts = []
    # 进程在但 TF 不通（DDS 僵死）时仍重拉
    need_fb = not (
        _static_tf_publisher_alive("base_footprint", "base_link")
        and _tf_echo_ok("base_footprint", "base_link", 3)
    )
    need_bl = not (
        _static_tf_publisher_alive("base_link", "base_lidar_link")
        and _tf_echo_ok("base_link", "base_lidar_link", 3)
    )
    if need_fb:
        # 只杀真实 publisher，不扫 bash 脚本文本
        try:
            for name in os.listdir("/proc"):
                if not name.isdigit():
                    continue
                try:
                    with open("/proc/%s/cmdline" % name, "rb") as f:
                        raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
                except (IOError, OSError):
                    continue
                if "static_transform_publisher" in raw and "base_footprint" in raw and "base_link" in raw:
                    try:
                        os.kill(int(name), 15)
                    except (OSError, ValueError):
                        pass
        except (IOError, OSError):
            pass
        time.sleep(0.4)
        subprocess.Popen(
            ["bash", "-lc", "nohup %s >/tmp/static_tf_footprint_base.log 2>&1 &" % fb_sh],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        parts.append("FOOTPRINT_TF_LAUNCHED")
    else:
        parts.append("FOOTPRINT_TF_OK")
    if need_bl:
        try:
            for name in os.listdir("/proc"):
                if not name.isdigit():
                    continue
                try:
                    with open("/proc/%s/cmdline" % name, "rb") as f:
                        raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
                except (IOError, OSError):
                    continue
                if "static_transform_publisher" in raw and "base_link" in raw and "base_lidar_link" in raw:
                    try:
                        os.kill(int(name), 15)
                    except (OSError, ValueError):
                        pass
        except (IOError, OSError):
            pass
        time.sleep(0.4)
        subprocess.Popen(
            ["bash", "-lc", "nohup %s >/tmp/static_tf_base_lidar.log 2>&1 &" % bl_sh],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        parts.append("LIDAR_TF_LAUNCHED")
    else:
        parts.append("LIDAR_TF_OK")
    time.sleep(2.5)
    chain_ok = _tf_echo_ok("base_footprint", "base_lidar_link", 5)
    parts.append("CHAIN_OK" if chain_ok else "CHAIN_FAIL")
    return chain_ok, "\n".join(parts)


def ensure_driver_and_rosbridge():
    """只保 ugv_driver + rosbridge；不碰 base_node（冷启 Agent 用）。

    判活：TCP:9090 **且** WebSocket 握手成功。仅 TCP 时可能是僵死
   （大量 CLOSE-WAIT，WS 超时）——现场表现为传感器全无上行。
    禁止裸 pgrep 匹配 agent --rosbridge。
    """
    path = "/tmp/_ensure_drv_rb.sh"
    body = (
        "#!/bin/bash\n"
        "set +e\n"
        + ENV_PREFIX
        + r"""
export UGV_MODEL="${UGV_MODEL:-ugv_rover}"
_drv_alive() {
  # 扫 /proc cmdline：须含真实 lib 路径，且不是 bash/本脚本
  for f in /proc/[0-9]*/cmdline; do
    [ -r "$f" ] || continue
    raw=$(tr '\0' ' ' <"$f" 2>/dev/null)
    case "$raw" in
      *bash*) continue ;;
      */tmp/_ensure_drv_rb*) continue ;;
      */lib/ugv_bringup/ugv_driver*|*/ugv_bringup/lib/ugv_bringup/ugv_driver*) return 0 ;;
    esac
  done
  return 1
}
_rb_ws_ok() {
  # TCP 在听不够：僵死时仍 LISTEN 但 handshake 超时
  python3 - <<'PY'
import sys
try:
    import websocket
    ws = websocket.create_connection("ws://127.0.0.1:9090", timeout=3)
    ws.close()
    sys.exit(0)
except Exception:
    sys.exit(1)
PY
}
_rb_closewait_storm() {
  n=$(ss -ntp 2>/dev/null | grep ":9090" | grep -c CLOSE-WAIT || echo 0)
  [ "${n:-0}" -ge 8 ]
}
_rb_kill() {
  pkill -9 -f rosbridge_websocket 2>/dev/null || true
  pkill -9 -f "rosbridge_server" 2>/dev/null || true
  sleep 1
  for p in $(ss -lntp 2>/dev/null | grep ":9090" | sed -n "s/.*pid=\([0-9]*\).*/\1/p"); do
    kill -9 "$p" 2>/dev/null || true
  done
  sleep 1
}
_rb_launch() {
  nohup setsid ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
    port:=9090 address:=0.0.0.0 </dev/null >/tmp/rosbridge.log 2>&1 &
  sleep 4
}
if _drv_alive; then
  echo CHASSIS_OK
else
  nohup ros2 run ugv_bringup ugv_bringup >/tmp/ugv_bringup_node.log 2>&1 &
  sleep 1
  nohup ros2 run ugv_bringup ugv_driver >/tmp/ugv_driver.log 2>&1 &
  sleep 2
  if _drv_alive; then
    echo CHASSIS_LAUNCHED
  else
    echo CHASSIS_FAIL
    tail -n 20 /tmp/ugv_driver.log 2>/dev/null || true
  fi
fi
if (echo >/dev/tcp/127.0.0.1/9090) 2>/dev/null && _rb_ws_ok; then
  echo RB_OK
elif (echo >/dev/tcp/127.0.0.1/9090) 2>/dev/null; then
  # TCP 假活 / CLOSE-WAIT 风暴 → 硬重启
  if _rb_closewait_storm; then echo RB_CLOSEWAIT_STORM; else echo RB_WS_DEAD; fi
  _rb_kill
  _rb_launch
  if _rb_ws_ok; then echo RB_RELAUNCHED; else echo RB_FAIL; tail -n 40 /tmp/rosbridge.log 2>/dev/null || true; fi
else
  _rb_launch
  if _rb_ws_ok; then
    echo RB_LAUNCHED
  else
    echo RB_FAIL
    tail -n 40 /tmp/rosbridge.log 2>/dev/null || true
  fi
fi
true
"""
    )
    try:
        with open(path, "w", encoding="utf-8") as f:
            f.write(body)
        os.chmod(path, 0o755)
    except Exception as e:
        return False, "WRITE_ENSURE_SCRIPT_FAIL:%s" % e
    return _run_shell("bash %s" % path, 90)


def ensure_chassis():
    """确保底盘驱动 + rosbridge + 唯一 base_node / 航向源。

    不走整包 bringup_lidar.launch：历史上把 madgwick 改成假包名后，
    launch 解析阶段整包失败 → ugv_driver 起不来 → /cmd_vel Sub=0 车不动。
    现行只拉 ugv_bringup（电压等）+ ugv_driver（订 /cmd_vel 写串口）；
    base_node / 航向源仍由本函数后半段单独保。
    xdzs_ugv：底盘仍暂借微雪驱动；rosbridge 必起（原型机常缺）。
    注意：会收敛 base_node；Agent 冷启请用 ensure_driver_and_rosbridge，避免无谓杀 odom。
    """
    ok, msg = ensure_driver_and_rosbridge()
    # base_node：bringup 与热启常叠两份 → /odom Publisher≥2，AMCL 定位乱跳
    parts = [str(msg or "")]
    _run_shell(
        "pkill -TERM -f '/ugv_base_node/lib/ugv_base_node/[b]ase_node' 2>/dev/null || true; "
        "sleep 1; true",
        15,
    )
    sh_path, log_path = _write_base_node_launcher("/tmp/base_node_tf.log")
    subprocess.Popen(
        ["bash", "-lc", "nohup %s >%s 2>&1 &" % (sh_path, log_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(2.5)
    # 若 bringup 又拉起第二份，只留最新
    _run_shell(
        "mapfile -t bs < <(pgrep -f '/ugv_base_node/lib/ugv_base_node/[b]ase_node' | sort -n); "
        "if [ \"${#bs[@]}\" -gt 1 ]; then "
        "  for ((i=0;i<${#bs[@]}-1;i++)); do kill -TERM ${bs[$i]} 2>/dev/null || true; done; "
        "  sleep 1; echo BASE_NODE_DEDUPED; "
        "else echo BASE_NODE_ONE; fi; true",
        20,
    )
    base_ok = _base_node_running()
    parts.append("BASE_NODE_OK" if base_ok else "BASE_NODE_FAIL")
    # 航向源：xdzs 真 IG2；微雪 rf2o
    ok_h, msg_h = _heading_source_start()
    parts.append(str(msg_h or ("HEADING_FAIL" if not ok_h else "HEADING_OK")))
    # 唯一 base_node 已 pub_odom_tf 时不必再叠 odom_tf_relay（双 TF 也会抖）
    _run_shell(
        ENV_PREFIX
        + "if timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | grep -q Translation; then "
        "  pkill -TERM -f 'odom_tf_rela[y]' 2>/dev/null || true; echo TF_FROM_BASE; "
        "elif pgrep -af 'odom_tf_rela[y]' | grep -v pgrep >/dev/null 2>&1; then echo RELAY_OK; "
        "elif [ -f /home/ws/services/mqtt_agent/src/odom_tf_relay.py ]; then "
        "nohup python3 -u /home/ws/services/mqtt_agent/src/odom_tf_relay.py >/tmp/odom_tf_relay.log 2>&1 & "
        "echo ODOM_TF_RELAY_LAUNCHED; else echo RELAY_MISSING; fi; true",
        25,
    )
    if _is_xdzs():
        # 原型机雷达系是 laser（由 lidarStart 发）；这里只保 footprint→base_link
        fb_sh, _bl_sh = _write_lidar_static_tf_launchers()
        # A short DDS discovery timeout must not create a second publisher.
        need_fb = not _static_tf_publisher_alive("base_footprint", "base_link")
        if need_fb:
            subprocess.Popen(
                ["bash", "-lc", "nohup %s >/tmp/static_tf_footprint_base.log 2>&1 &" % fb_sh],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            parts.append("FOOTPRINT_TF_LAUNCHED")
            time.sleep(1.5)
        else:
            parts.append("FOOTPRINT_TF_OK")
        # footprint 暂时缺也不挡底盘（bringup 可能已发）；建图前再保雷达
        return bool(ok) and base_ok and bool(ok_h), "\n".join(parts).strip()
    tf_ok, tf_msg = _ensure_lidar_static_tf()
    parts.append(str(tf_msg or ""))
    return bool(ok) and base_ok and bool(tf_ok) and bool(ok_h), "\n".join(parts).strip()


def _imu_ig2_running():
    ok, msg = _run_shell(
        "pgrep -x lpms_ig2_node >/dev/null 2>&1 && echo YES || echo NO", 8
    )
    return bool(ok) and "YES" in str(msg or "")


def _imu_ig2_start():
    """确保 LPMS-IG2 在跑（DOMAIN 随档案；xdzs=20）。"""
    if _imu_ig2_running():
        return True, "IG2_ALREADY"
    domain = _ros_domain()
    script = r"""
set +e
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml
export ROS_DOMAIN_ID=%s
source /opt/ros/humble/setup.bash
source /home/ws/third_party/imu/install/setup.bash 2>/dev/null || true
chmod 666 /dev/ttyUSB0 2>/dev/null || true
if [ ! -f /home/ws/third_party/imu/ig2.launch.py ]; then
  echo IG2_LAUNCH_MISSING
  exit 1
fi
setsid ros2 launch /home/ws/third_party/imu/ig2.launch.py </dev/null >/tmp/imu_ig2.log 2>&1 &
for i in 1 2 3 4 5 6 7 8 9 10; do
  sleep 1
  if pgrep -x lpms_ig2_node >/dev/null 2>&1; then
    echo IG2_STARTED
    exit 0
  fi
done
echo IG2_START_FAIL
tail -30 /tmp/imu_ig2.log 2>/dev/null || true
exit 1
""" % domain
    return _run_shell(script, 45)


def _imu_heading_bridge_start():
    """xdzs：真 IMU → /imu/data；停 rf2o，避免假航向抢话题。"""
    rf2o_stop()
    ok_i, msg_i = _imu_ig2_start()
    if not ok_i:
        return False, "ig2_start_failed:" + str(msg_i)
    relay = "/home/ws/services/mqtt_agent/src/imu_ig2_to_imu_data.py"
    if not os.path.isfile(relay):
        return False, "imu_bridge_missing"
    ok_a, msg_a = _run_shell(
        "pgrep -af 'imu_ig2_to_imu_data' | grep -v pgrep >/dev/null 2>&1 "
        "&& echo YES || echo NO",
        8,
    )
    if ok_a and "YES" in str(msg_a or ""):
        return True, "IG2_BRIDGE_ALREADY\n" + str(msg_i)
    domain = _ros_domain()
    script = r"""
set +e
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml
export ROS_DOMAIN_ID=%s
source /opt/ros/humble/setup.bash
source /home/ws/third_party/imu/install/setup.bash 2>/dev/null || true
nohup python3 -u /home/ws/services/mqtt_agent/src/imu_ig2_to_imu_data.py >/tmp/imu_ig2_bridge.log 2>&1 &
sleep 2
if pgrep -af 'imu_ig2_to_imu_data' | grep -v pgrep >/dev/null 2>&1; then
  echo IG2_BRIDGE_STARTED
  exit 0
fi
echo IG2_BRIDGE_FAIL
tail -40 /tmp/imu_ig2_bridge.log 2>/dev/null || true
exit 1
""" % domain
    ok_b, msg_b = _run_shell(script, 30)
    return bool(ok_b), "\n".join(
        [str(msg_i or ""), str(msg_b or ("BRIDGE_FAIL" if not ok_b else ""))]
    ).strip()


def _heading_source_start():
    """航向源：xdzs 用真 IG2；微雪仍用官方 rf2o→/imu/data。"""
    if _is_xdzs():
        return _imu_heading_bridge_start()
    return rf2o_start()


def rf2o_start():
    """启官方 rf2o：/odom_rf2o + /imu/data，publish_tf=False，不与 base_node 抢 TF。

    微雪官方链路：激光航向经 /imu/data 喂给 base_node，/odom 仍由唯一 base_node 发布。
    禁止叠 madgwick（同抢 /imu/data）。xdzs_ugv 有真 IMU 时勿走此路径。
    """
    ensure_madgwick()  # 清残留 madgwick，不拉起
    # setsid：避免 docker exec / 短会话结束后子进程被收掉（现场 nohup 仍秒退）
    script = ENV_PREFIX + r"""
if pgrep -f '[r]f2o_laser_odometry_node' >/dev/null 2>&1; then
  echo RF2O_ALREADY
else
  cat > /tmp/_run_rf2o.sh <<EOF
#!/bin/bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml
export ROS_DOMAIN_ID=%s
source /opt/ros/humble/setup.bash
source /home/ws/third_party/waveshare/ugv/install/setup.bash 2>/dev/null || true
source /home/ws/third_party/lidar/install/setup.bash 2>/dev/null || true
exec ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
EOF
  chmod +x /tmp/_run_rf2o.sh
  setsid /tmp/_run_rf2o.sh </dev/null >/tmp/rf2o.log 2>&1 &
  sleep 2
  if pgrep -f '[r]f2o_laser_odometry_node' >/dev/null 2>&1; then
    echo RF2O_LAUNCHED
  else
    echo RF2O_LAUNCH_FAIL
    tail -20 /tmp/rf2o.log 2>/dev/null || true
  fi
fi
true
""" % (
        _ros_domain(),
    )
    return _run_shell(script, 45)


def rf2o_stop():
    """停独立官方 rf2o（bringup 未内嵌时）。"""
    script = ENV_PREFIX + r"""
pkill -INT -f '[r]os2 launch rf2o_laser_odometry' 2>/dev/null || true
pkill -INT -f '[r]f2o_laser_odometry_node' 2>/dev/null || true
sleep 1
pkill -TERM -f '[r]f2o_laser_odometry_node' 2>/dev/null || true
pkill -TERM -f '[r]os2 launch rf2o_laser_odometry' 2>/dev/null || true
sleep 1
echo RF2O_STOPPED
true
"""
    return _run_shell(script, 30)


def lidar_start():
    """启雷达：微雪 LD06；xdzs_ugv 为 YDLidar + laser_yaw=0 静态 TF。"""
    if _is_xdzs():
        return _lidar_start_xdzs()
    script = ENV_PREFIX + r"""
if pgrep -f '[l]dlidar_node' >/dev/null 2>&1; then
  echo ALREADY
else
  nohup env FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml ROS_DOMAIN_ID=0 \
    ros2 launch ldlidar ldlidar.launch.py >/tmp/ldlidar.log 2>&1 &
  sleep 1
  echo LIDAR_LAUNCHED
fi
true
"""
    ok, msg = _run_shell(script, 60)
    # 雷达在则叠航向源（微雪 rf2o）；失败不阻断雷达本身
    ok_r, msg_r = _heading_source_start()
    parts = [str(msg or ""), str(msg_r or ("HEADING_FAIL" if not ok_r else ""))]
    return bool(ok), "\n".join(p for p in parts if p).strip()


def _write_ydlidar_launcher():
    """落盘启雷达脚本，避免 bash -c 字面量含 ydlidar_ros2_driver_node 被 pgrep 假命中。"""
    domain = _ros_domain()
    sh_path = "/tmp/_run_ydlidar.sh"
    with open(sh_path, "w") as f:
        f.write(
            "#!/bin/bash\n"
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml\n"
            "export ROS_DOMAIN_ID=%s\n"
            "source /opt/ros/humble/setup.bash\n"
            "source /home/ws/third_party/lidar/install/setup.bash\n"
            "exec ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args "
            "--params-file %s\n"
            % (domain, _YD_PARAMS)
        )
    os.chmod(sh_path, 0o755)
    tf_sh = "/tmp/_run_static_tf_laser.sh"
    with open(tf_sh, "w") as f:
        f.write(
            "#!/bin/bash\n"
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml\n"
            "export ROS_DOMAIN_ID=%s\n"
            "source /opt/ros/humble/setup.bash\n"
            "exec ros2 run tf2_ros static_transform_publisher \\\n"
            "  0 0 0 0 0 0 base_link laser --ros-args -r __node:=static_tf_base_to_laser\n"
            % domain
        )
    os.chmod(tf_sh, 0o755)
    return sh_path, tf_sh


def _ydlidar_running():
    """探测真实 ydlidar 二进制。

    注意：Linux /proc/comm 最长 15 字符，会截成 ``ydlidar_ros2_dr``，
    ``pgrep -x ydlidar_ros2_driver_node`` 恒假；须扫 cmdline / exe。
    """
    try:
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            if "ydlidar_ros2_driver_node" in raw and "bash" not in raw and "python3 -c" not in raw:
                # 排除仅含字面量的检查脚本；真实节点 cmdline 以 install/lib 路径或 ros2 run 出现
                if "/ydlidar_ros2_driver/" in raw or raw.strip().endswith(
                    "ydlidar_ros2_driver_node"
                ) or " --ros-args" in raw:
                    return True
    except (IOError, OSError):
        pass
    return False


def _kill_all_ydlidar():
    """杀掉所有 YDLidar 实例（含 ros2 run 包装），避免双 Publisher 抢串口。"""
    try:
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            if "ydlidar_ros2_driver_node" not in raw:
                continue
            if "bash /tmp/" in raw or "_run_ydlidar" in raw:
                continue
            try:
                os.kill(int(name), 15)
            except (OSError, ValueError):
                pass
        time.sleep(1.2)
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            if "ydlidar_ros2_driver_node" not in raw:
                continue
            if "bash /tmp/" in raw or "_run_ydlidar" in raw:
                continue
            try:
                os.kill(int(name), 9)
            except (OSError, ValueError):
                pass
    except (IOError, OSError):
        pass


def _lidar_start_xdzs():
    """YDLidar TG30 + base_link→laser(yaw=0) + 真 IG2 航向（DOMAIN=20）。

    实物已正向安装；不再做 π 装反补偿。若仍有旧 static_tf(π) 在跑，先 lidar_stop 再启。
    有真 IMU 后不再叠 rf2o 假 /imu/data。
    注意：/dev/ydlidar 不得指向 IMU 的 ttyUSB0（IG2）；应为雷达 CP2102。
    """
    sh_path, tf_sh = _write_ydlidar_launcher()
    parts = []
    # 双实例会把 /scan Publisher=2 且抢串口超时；先收敛到 0/1
    n_before = 0
    try:
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            if "/ydlidar_ros2_driver/" in raw and "ydlidar_ros2_driver_node" in raw:
                n_before += 1
    except (IOError, OSError):
        pass
    if n_before > 1:
        _kill_all_ydlidar()
        parts.append("YD_DEDUPED")
        time.sleep(0.5)
    if _ydlidar_running() and n_before <= 1:
        parts.append("YD_ALREADY")
    else:
        if _ydlidar_running():
            _kill_all_ydlidar()
            time.sleep(0.8)
        # 保险：/dev/ydlidar 不得指向 IG2（serial 含 IG2CAN）；优先 by-id 雷达口
        _run_shell(
            "LIDAR_BY_ID=/dev/serial/by-id/"
            "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0; "
            "if [ -e \"$LIDAR_BY_ID\" ]; then "
            "  ln -sfn \"$(basename $(readlink -f $LIDAR_BY_ID))\" /dev/ydlidar 2>/dev/null || "
            "  ln -sfn \"$LIDAR_BY_ID\" /dev/ydlidar; echo YD_SYMLINK_BY_ID; "
            "elif [ -e /dev/ttyUSB1 ]; then "
            "  tgt=$(readlink -f /dev/ydlidar 2>/dev/null || true); "
            "  if echo \"$tgt\" | grep -q ttyUSB0; then "
            "    ln -sfn ttyUSB1 /dev/ydlidar; echo YD_SYMLINK_FIX_USB1; "
            "  fi; "
            "fi; true",
            10,
        )
        subprocess.Popen(
            ["bash", "-lc", "nohup %s >/tmp/ydlidar.log 2>&1 &" % sh_path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(2.5)
        parts.append("YD_LAUNCHED" if _ydlidar_running() else "YD_START_FAIL")
    # laser TF：按真实 publisher /proc 查，避免 bash -c 自匹配
    need_tf = not _static_tf_publisher_alive("base_link", "laser")
    if need_tf:
        subprocess.Popen(
            ["bash", "-lc", "nohup %s >/tmp/static_tf_laser.log 2>&1 &" % tf_sh],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(1.0)
        parts.append("TF_LAUNCHED")
    else:
        parts.append("TF_ALREADY")
    ok_r, msg_r = _heading_source_start()
    parts.append(str(msg_r or ("HEADING_FAIL" if not ok_r else "")))
    ok = _ydlidar_running()
    return ok, "\n".join(p for p in parts if p).strip()


def lidar_restart():
    """强制停再启：进程僵死（Device is not open）时 lidarStart 会 YD_ALREADY 空转。

    现场表现：health.lidar=true、有 ydlidar 进程，但 /scan 无频率。调试台「开启雷达」不够，须本动作。
    """
    ok_stop, msg_stop = lidar_stop()
    time.sleep(1.0)
    ok_start, msg_start = lidar_start()
    parts = [
        "STOP:%s" % (msg_stop or ("ok" if ok_stop else "fail")),
        "START:%s" % (msg_start or ("ok" if ok_start else "fail")),
    ]
    return bool(ok_start), "\n".join(parts)


def lidar_stop():
    """停雷达。xdzs 不清真 IMU/桥接；两侧都清可能残留的 rf2o。"""
    rf2o_stop()
    if _is_xdzs():
        _kill_all_ydlidar()
        # 只杀真实 static_transform_publisher（base_link→laser）
        try:
            for name in os.listdir("/proc"):
                if not name.isdigit():
                    continue
                try:
                    with open("/proc/%s/cmdline" % name, "rb") as f:
                        raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
                except (IOError, OSError):
                    continue
                if "static_transform_publisher" not in raw:
                    continue
                if "base_link" not in raw or " laser" not in raw:
                    continue
                try:
                    os.kill(int(name), 15)
                except (OSError, ValueError):
                    pass
        except (IOError, OSError):
            pass
        time.sleep(1.0)
        return True, "LIDAR_STOPPED"
    script = ENV_PREFIX + r"""
pkill -INT -f '[r]os2 launch ldlidar' 2>/dev/null || true
pkill -INT -f '[l]dlidar_node' 2>/dev/null || true
sleep 2
pkill -TERM -f '[l]dlidar_node' 2>/dev/null || true
pkill -TERM -f '[r]os2 launch ldlidar' 2>/dev/null || true
sleep 1
echo LIDAR_STOPPED
true
"""
    return _run_shell(script, 45)


def _write_stop_nav2_script():
    """落盘停栈脚本，避免 bash -lc 命令行含 pkill 模式串被自身 SIGTERM（exit=-15）。"""
    path = "/tmp/_stop_nav2.sh"
    with open(path, "w") as f:
        f.write(
            "#!/bin/bash\n"
            "set +e\n"
            "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_shm.xml\n"
            "export ROS_DOMAIN_ID=0\n"
            "source /opt/ros/humble/setup.bash >/dev/null 2>&1\n"
            "source /home/ws/third_party/waveshare/ugv/install/setup.bash >/dev/null 2>&1\n"
            # [u] 避免匹配本文件内容被二次打开时的检查命令；脚本路径不含该字面量
            "pkill -INT -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null || true\n"
            "for i in 1 2 3 4 5 6 7 8 9 10 11 12; do\n"
            "  pgrep -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' >/dev/null 2>&1 || break\n"
            "  sleep 1\n"
            "done\n"
            "pkill -TERM -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null || true\n"
            "sleep 1\n"
            "pkill -TERM -f '/opt/ros/humble/lib/nav2_' 2>/dev/null || true\n"
            "pkill -TERM -f 'nav2_collision_monitor' 2>/dev/null || true\n"
            "if [ -f /tmp/cmdvel_relay.pid ]; then kill -TERM $(cat /tmp/cmdvel_relay.pid) 2>/dev/null || true; fi\n"
            "sleep 2\n"
            "pkill -KILL -f '/opt/ros/humble/lib/nav2_' 2>/dev/null || true\n"
            "pkill -KILL -f 'nav2_collision_monitor' 2>/dev/null || true\n"
            "if [ -f /tmp/cmdvel_relay.pid ]; then "
            "kill -KILL $(cat /tmp/cmdvel_relay.pid) 2>/dev/null || true; "
            "rm -f /tmp/cmdvel_relay.pid; fi\n"
            "for p in $(pgrep -f '/tmp/cmdvel_nav_rela[y].py' 2>/dev/null); do "
            "kill -KILL \"$p\" 2>/dev/null || true; done\n"
            "sleep 1\n"
            "echo NAV2_STOP_SENT\n"
            "N=$(pgrep -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null | wc -l)\n"
            "ORPHAN=$(pgrep -f '/opt/ros/humble/lib/nav2_' 2>/dev/null | wc -l)\n"
            "echo LAUNCH=$N ORPHAN_NAV2=$ORPHAN\n"
            "true\n"
        )
    os.chmod(path, 0o755)
    return path


def stop_nav2():
    """温和停 ugv_nav nav.launch（SIGINT→等→TERM），并清掉残留 Nav2 节点。

    仅杀 launch 时 controller/smoother 常变孤儿继续刷 /cmd_vel。
    停栈脚本必须落盘执行：若把 pkill -f '/opt/ros/.../nav2_' 写进 bash -lc 命令行，
    会误杀停栈会话自身（常见 ok=False msg=exit=-15）。
    """
    _set_nav2_status_safe("stopping", detail="closing")
    sh = _write_stop_nav2_script()
    ok, msg = _run_shell("bash %s" % sh, 90)
    if ok:
        _set_nav2_status_safe("stopped", detail=str(msg or "")[:160])
        # 任务占位仍在时不降为 IDLE（返航/巡航中可能停栈重建）
        busy = _mission_busy_reason()
        if not busy:
            _set_mode_safe("IDLE")
    else:
        _set_nav2_status_safe("failed", detail="stop_failed:" + str(msg or "")[:140])
    return ok, msg


def _stop_teleop_joy():
    """停手柄遥控节点：joy_ctrl 与 Nav2 同抢 /cmd_vel 会导致任务原地转、线速度 0。"""
    script = ENV_PREFIX + r"""
for p in $(pgrep -f 'teleop_twist_jo[y]' 2>/dev/null); do kill -TERM "$p" 2>/dev/null || true; done
for p in $(pgrep -f 'ugv_tools/.*/joy_ctr[l]|/joy_ctr[l]' 2>/dev/null); do kill -TERM "$p" 2>/dev/null || true; done
sleep 1
for p in $(pgrep -f 'teleop_twist_jo[y]|joy_ctr[l]' 2>/dev/null); do kill -KILL "$p" 2>/dev/null || true; done
# 清零，避免残留角速度
timeout 2 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1 || true
echo JOY_CLEARED
true
"""
    return _run_shell(script, 25)


def _ensure_cmd_vel_smoothed_relay():
    """CM 补丁去掉 smoothed→cmd_vel 后，无 CM 时必须中继，否则正式导航车不动。

    调用方已保证 useCollisionMonitor=false。若机载已恢复 velocity_smoother 的
    {@code cmd_vel_smoothed:=cmd_vel} remap，则跳过中继，避免与 smoother 双发 /cmd_vel。
    先清孤儿中继再启一份，避免双 relay 抢 /cmd_vel。
    """
    import base64

    # 已恢复 smoothed→cmd_vel remap 时不需要中继
    skip_script = (
        ENV_PREFIX
        + "if pgrep -af 'velocity_smoother' 2>/dev/null | grep -q 'cmd_vel_smoothed:=cmd_vel'; then\n"
        + "  for p in $(pgrep -f '/tmp/cmdvel_rela[y].py' 2>/dev/null); do "
        + "kill -KILL \"$p\" 2>/dev/null || true; done\n"
        + "  rm -f /tmp/cmdvel_relay.pid\n"
        + "  echo RELAY_SKIP smoother_remaps_to_cmd_vel\n"
        + "  exit 0\n"
        + "fi\n"
        + "true\n"
    )
    ok_skip, msg_skip = _run_shell(skip_script, 20)
    if ok_skip and "RELAY_SKIP" in str(msg_skip):
        return True, str(msg_skip)

    relay_py = (
        "#!/usr/bin/env python3\n"
        "import rclpy\n"
        "from rclpy.node import Node\n"
        "from geometry_msgs.msg import Twist\n"
        "rclpy.init()\n"
        "n = Node('cmdvel_relay')\n"
        "pub = n.create_publisher(Twist, '/cmd_vel', 10)\n"
        "n.create_subscription(Twist, '/cmd_vel_smoothed', lambda m: pub.publish(m), 10)\n"
        "n.get_logger().info('relay smoothed to cmd_vel')\n"
        "rclpy.spin(n)\n"
    )
    b64 = base64.b64encode(relay_py.encode("utf-8")).decode("ascii")
    # 禁止对本脚本字面量做 pkill -f（会误杀 bash -lc 自身 → exit=-15）
    script = (
        ENV_PREFIX
        + "PIDF=/tmp/cmdvel_relay.pid\n"
        # 先清全部 /tmp/cmdvel_relay.py 孤儿（含 pid 文件失效后叠起的第二份）
        + "for p in $(pgrep -f '/tmp/cmdvel_rela[y].py' 2>/dev/null); do "
        + "kill -KILL \"$p\" 2>/dev/null || true; done\n"
        + 'rm -f "$PIDF"\n'
        + "sleep 1\n"
        + "echo " + b64 + " | base64 -d > /tmp/cmdvel_relay.py\n"
        + "chmod +x /tmp/cmdvel_relay.py\n"
        + "nohup python3 -u /tmp/cmdvel_relay.py >/tmp/cmdvel_relay.log 2>&1 &\n"
        + 'echo $! > "$PIDF"\n'
        + "sleep 1\n"
        + 'NPID=$(cat "$PIDF" 2>/dev/null || true)\n'
        + 'if [ -n "$NPID" ] && kill -0 "$NPID" 2>/dev/null; then\n'
        + "  echo RELAY_STARTED pid=$NPID\n"
        + "else\n"
        + "  echo RELAY_FAIL\n"
        + "  cat /tmp/cmdvel_relay.log 2>/dev/null | tail -20\n"
        + "  exit 1\n"
        + "fi\n"
        + "true\n"
    )
    return _run_shell(script, 30)


def start_nav2(payload):
    """启正式 Nav2（ugv_nav nav.launch）。

    xdzs_ugv：与微雪共用 launch/参数，ENV_PREFIX 已带 DOMAIN=20；
    额外保底盘（YDLidar 路径不启 ugv_driver），且建图互斥用 toolbox 探测。
    """
    map_dir = str((payload or {}).get("mapDir") or "").strip()
    # Normalize map paths saved before the vendor workspace migration.
    legacy = "/home/ws/ugv_ws/src/ugv_main/ugv_nav/maps/map_list/"
    if map_dir.startswith(legacy):
        map_dir = _map_list_base() + "/" + map_dir[len(legacy):]
    map_name = (payload or {}).get("mapName") or "map.yaml"
    map_id = str((payload or {}).get("mapId") or "").strip()
    # 调试台下拉多为 map_list 子目录名；补成绝对路径再启 launch
    if map_dir and ("/" not in map_dir) and ("\\" not in map_dir):
        map_dir = _map_list_base().rstrip("/") + "/" + map_dir
    if not map_dir:
        return False, "mapDir required"
    # 任务占位中：禁止「无关」启栈；同任务内（mode 已是 MISSION 或显式 allowMission）放行
    allow_mission = bool((payload or {}).get("allowMission"))
    busy = _mission_busy_reason()
    if busy and not allow_mission:
        try:
            from onboard_state import load_state, MODE_MISSION
            if str((load_state() or {}).get("mode") or "") == MODE_MISSION:
                allow_mission = True
        except Exception:
            pass
    if busy and not allow_mission:
        return False, busy
    # 强制互斥：建图/探索在跑则拒绝（不静默杀建图）
    ok_map, msg_map = _run_shell(_mapping_alive_script(), 25)
    if ok_map and "MAPPING_ALIVE" in str(msg_map):
        return False, "当前正在建图，请先停止建图后再启动导航"
    # 只用 pgrep 退出码（勿 -af 打出本 bash 行）：否则命令串自带 explore 字样会假阳性
    ok_ex, msg_ex = _run_shell(
        "if pgrep -f '[e]xplore_node' >/dev/null 2>&1 "
        "|| pgrep -f 'explore_lite/[e]xplore' >/dev/null 2>&1; then "
        "echo EXPLORE_ALIVE; else echo EXPLORE_IDLE; fi",
        15,
    )
    if ok_ex and "EXPLORE_ALIVE" in str(msg_ex):
        return False, "当前正在自动探索，请先关闭自动探索后再启动导航"
    _set_nav2_status_safe("starting", detail="opening", map_id=map_id, map_dir=map_dir)
    # 手柄 joy_ctrl 与 Nav2 同写 /cmd_vel → 任务只转不走、页面线速度 0
    _stop_teleop_joy()
    # 原型机雷达路径不带底盘；Nav2 需要 ugv_driver + base_node（DOMAIN=20）
    if _is_xdzs():
        ok_ch, msg_ch = ensure_chassis()
        if not ok_ch:
            _set_nav2_status_safe(
                "failed",
                detail="chassis_failed:" + str(msg_ch)[:120],
                map_id=map_id,
                map_dir=map_dir,
            )
            return False, "chassis_failed:" + str(msg_ch)
    # AMCL 无 /scan 会纯靠 odom 漂移 → 页面定位乱跳；与建图同样先保雷达
    ok_lidar, msg_lidar = lidar_start()
    if not ok_lidar:
        _set_nav2_status_safe("failed", detail="lidar_start_failed:" + str(msg_lidar)[:120],
                              map_id=map_id, map_dir=map_dir)
        return False, "lidar_start_failed:" + str(msg_lidar)
    if not _is_xdzs():
        _ensure_lidar_static_tf()
    wait_scan = ENV_PREFIX + r"""
ok=0
for i in $(seq 1 20); do
  n=$(timeout 2 ros2 topic info /scan 2>/dev/null | grep -c 'Publisher count: [1-9]' || true)
  if [ "${n:-0}" -ge 1 ]; then ok=1; break; fi
  sleep 1
done
if [ "$ok" = "1" ]; then echo SCAN_READY; else echo SCAN_MISSING; fi
true
"""
    ok_scan, msg_scan = _run_shell(wait_scan, 60)
    if "SCAN_READY" not in str(msg_scan):
        _set_nav2_status_safe(
            "failed",
            detail="scan_not_ready:" + str(msg_scan)[:100],
            map_id=map_id,
            map_dir=map_dir,
        )
        return False, "scan_not_ready:" + str(msg_scan) + " lidar:" + str(msg_lidar)
    # 微雪：清 madgwick 残留；xdzs 真 IMU，同函数只杀不启
    try:
        ensure_madgwick()
    except Exception:
        pass
    # 避障用 /scan_obs（自碰箱+散斑）；失败不阻断导航
    try:
        ensure_laser_filter()
    except Exception:
        pass
    safe_dir = str(map_dir).replace("'", "")
    safe_name = str(map_name).replace("'", "")
    # 办公避障 PoC：打完 CM 补丁后传 useCollisionMonitor=true；默认关时须中继 smoothed→cmd_vel
    # 机载 velChain 偏好优先，payload 显式覆盖
    prefs = _load_vel_prefs()
    if (payload or {}).get("useCollisionMonitor") is not None:
        use_cm = bool((payload or {}).get("useCollisionMonitor"))
    else:
        use_cm = bool(prefs.get("useCollisionMonitor"))
    prefer_nav_relay = bool(prefs.get("preferCmdVelNavRelay", True))
    if (payload or {}).get("preferCmdVelNavRelay") is not None:
        prefer_nav_relay = bool((payload or {}).get("preferCmdVelNavRelay"))
    cm_arg = "true" if use_cm else "false"
    # 持久化本趟偏好 + 可选泊位
    try:
        from onboard_state import set_vel_chain
        set_vel_chain({"useCollisionMonitor": use_cm, "preferCmdVelNavRelay": prefer_nav_relay})
    except Exception:
        pass
    _persist_home_from_payload(payload or {})
    # 局部规划：teb（默认）| mppi（A/B）；payload.localPlan
    local_plan = str((payload or {}).get("localPlan") or "teb").strip().lower()
    if local_plan not in ("teb", "dwa", "mppi"):
        local_plan = "teb"
    # [u]gv_nav：匹配真实 launch，不匹配本 bash 命令行里的模式串
    script = ENV_PREFIX + (
        "N=$(pgrep -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null | wc -l); "
        "if [ \"$N\" -gt 1 ]; then "
        "  pkill -INT -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null || true; "
        "  sleep 4; "
        "  pkill -TERM -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null || true; "
        "  sleep 2; N=0; "
        "fi; "
        "if [ \"$N\" -eq 1 ]; then echo NAV2_ALREADY n=1; "
        "else nohup ros2 launch ugv_nav nav.launch.py use_localization:=amcl use_localplan:=%s "
        "use_rviz:=false use_bringup:=false use_composition:=False "
        "use_collision_monitor:=%s "
        "map_dir:='%s' map_name:='%s' >/tmp/nav.log 2>&1 & sleep 3; "
        "echo NAV2_LAUNCHED localplan=%s cm=%s; "
        "echo LAUNCH=$(pgrep -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' 2>/dev/null | wc -l); fi; true"
        % (local_plan, cm_arg, safe_dir, safe_name, local_plan, cm_arg)
    )
    ok, msg = _run_shell(script, 90)
    if ok and not use_cm:
        rok, rmsg = _ensure_cmd_vel_smoothed_relay()
        msg = (str(msg or "") + "\n" + str(rmsg or "")).strip()
        if not rok:
            _set_nav2_status_safe(
                "failed",
                detail="relay_failed:" + str(rmsg)[:120],
                map_id=map_id,
                map_dir=map_dir,
            )
            return False, "导航已启但速度中继失败: " + str(rmsg)
    if ok and prefer_nav_relay:
        nok, nmsg = _ensure_cmd_vel_nav_relay()
        msg = (str(msg or "") + "\n" + str(nmsg or "")).strip()
        # 中继失败不阻断启栈，但记入返回信息便于排障
        if not nok:
            msg = (msg + "\ncmd_vel_nav_relay_warn:" + str(nmsg)).strip()
    if ok:
        already = "NAV2_ALREADY" in str(msg or "")
        _set_nav2_status_safe(
            "running",
            detail=("already" if already else "launched") + ":" + str(msg or "")[:120],
            map_id=map_id,
            map_dir=map_dir,
        )
        _set_mode_safe("NAV", allow_from_mission=allow_mission)
    else:
        _set_nav2_status_safe(
            "failed",
            detail="start_failed:" + str(msg or "")[:120],
            map_id=map_id,
            map_dir=map_dir,
        )
    return ok, msg


def _mapping_alive_script():
    """探测建图进程：微雪 gmapping；xdzs_ugv 为 slam_toolbox。

    xdzs 禁止裸匹配 ``slam_toolbox``：检查脚本自身 cmdline 也含该字串，会假 ALIVE。
    """
    if _is_xdzs():
        return ENV_PREFIX + r"""
if pgrep -f '[a]sync_slam_toolbox_node' >/dev/null 2>&1; then
  echo MAPPING_ALIVE
else
  echo MAPPING_ABSENT
fi
true
"""
    return ENV_PREFIX + r"""
if pgrep -f '/opt/ros/.*/bin/ros2 launch [u]gv_slam gmapping' >/dev/null 2>&1 \
   || pgrep -f '[s]lam_gmapping' >/dev/null 2>&1; then
  echo MAPPING_ALIVE
else
  echo MAPPING_ABSENT
fi
true
"""


def start_mapping(payload=None):
    """启建图：微雪 gmapping；xdzs_ugv 为 slam_toolbox（先保 YDLidar）。"""
    if _is_xdzs():
        return _start_mapping_xdzs(payload)
    busy = _mission_busy_reason()
    if busy:
        return False, busy
    _set_mapping_status_safe("starting", detail="opening")
    # 强制互斥：正式 nav.launch 在跑则拒绝（不再静默 stop_nav2）；孤儿 amcl 下面清掉
    ok_nav, msg_nav = _run_shell(
        ENV_PREFIX
        + r"""
if pgrep -f '/opt/ros/humble/bin/ros2 launch [u]gv_nav nav.launch.py' >/dev/null 2>&1; then
  echo NAV_ALIVE
else
  echo NAV_ABSENT
fi
true
""",
        20,
    )
    if ok_nav and "NAV_ALIVE" in str(msg_nav):
        _set_mapping_status_safe("failed", detail="nav_alive")
        return False, "当前正在导航，请先关闭导航后再建图"
    # 仅清探索残留 / 孤儿 map_server（非正式 nav.launch）
    _run_shell(
        ENV_PREFIX
        + r"""
pkill -TERM -f 'explore_node|explore_lite' 2>/dev/null || true
pkill -TERM -f 'slam_nav.yaml' 2>/dev/null || true
pkill -TERM -f '[m]ap_server' 2>/dev/null || true
pkill -TERM -f '[a]mcl' 2>/dev/null || true
# 多实例会抢 /robot_pose 导致开局朝向乱；路径用 robo[t]_ 防 pgrep 误杀本 bash
for p in $(pgrep -f '/lib/robot_pose_publisher/robo[t]_pose_publisher' 2>/dev/null); do
  kill -TERM "$p" 2>/dev/null || true
done
sleep 1
for p in $(pgrep -f '/lib/robot_pose_publisher/robo[t]_pose_publisher' 2>/dev/null); do
  kill -KILL "$p" 2>/dev/null || true
done
sleep 1
echo MAP_SERVER_CLEARED
true
""",
        30,
    )
    ok_lidar, msg_lidar = lidar_start()
    if not ok_lidar:
        _set_mapping_status_safe("failed", detail="lidar_start_failed")
        return False, "lidar_start_failed:" + str(msg_lidar)
    # 雷达固定 TF：缺则 gmapping 丢扫、预览朝向与车体不一致
    _ensure_lidar_static_tf()
    # 等雷达话题就绪（最长约 20s）
    wait_scan = ENV_PREFIX + r"""
ok=0
for i in $(seq 1 20); do
  n=$(timeout 2 ros2 topic info /scan 2>/dev/null | grep -c 'Publisher' || true)
  if [ "${n:-0}" -ge 1 ]; then ok=1; break; fi
  sleep 1
done
if [ "$ok" = "1" ]; then echo SCAN_READY; else echo SCAN_WAIT_TIMEOUT; fi
true
"""
    ok_scan, msg_scan = _run_shell(wait_scan, 60)
    if "SCAN_READY" not in str(msg_scan):
        _set_mapping_status_safe("failed", detail="scan_not_ready")
        return False, "scan_not_ready:" + str(msg_scan)

    ok_alive, msg_alive = _run_shell(_mapping_alive_script(), 30)
    if "MAPPING_ALIVE" in str(msg_alive):
        # 上面已清 robot_pose；gmapping 仍在时须补回单实例，否则落图无 map 位姿
        _ensure_single_robot_pose_publisher()
        _set_mode_safe("MAPPING")
        _set_mapping_status_safe("running", detail="already")
        return True, "MAPPING_ALREADY"

    # launch 与探测分两次 shell，避免 bash -c 命令行自匹配
    launch = ENV_PREFIX + r"""
nohup ros2 launch ugv_slam gmapping.launch.py use_rviz:=false use_bringup:=false >/tmp/gmapping.log 2>&1 &
sleep 5
echo LAUNCH_SENT
true
"""
    ok_launch, msg_launch = _run_shell(launch, 60)
    if not ok_launch:
        _set_mapping_status_safe("failed", detail="mapping_launch_failed")
        return False, "mapping_launch_failed:" + str(msg_launch)

    ok_alive2, msg_alive2 = _run_shell(_mapping_alive_script(), 30)
    if "MAPPING_ALIVE" in str(msg_alive2):
        _ensure_single_robot_pose_publisher()
        _set_mode_safe("MAPPING")
        _set_mapping_status_safe("running", detail="launched")
        return True, "MAPPING_LAUNCHED"
    # 再等一轮：部分机上 slam 节点晚于 launch 几秒才起来
    time.sleep(4)
    ok_alive3, msg_alive3 = _run_shell(_mapping_alive_script(), 30)
    if "MAPPING_ALIVE" in str(msg_alive3):
        _ensure_single_robot_pose_publisher()
        _set_mode_safe("MAPPING")
        _set_mapping_status_safe("running", detail="launched")
        return True, "MAPPING_LAUNCHED"
    log_tail = _run_shell("tail -40 /tmp/gmapping.log 2>/dev/null || true", 15)[1]
    _set_mapping_status_safe("failed", detail="MAPPING_FAIL")
    return False, "MAPPING_FAIL:" + str(log_tail or msg_alive3)


def _ensure_single_robot_pose_publisher():
    """保证恰好一个 robot_pose_publisher：map→base_footprint、PoseStamped。

    厂商 launch 默认 base_link + use_sim_time，本机 TF 是 base_footprint 且无 sim_time，
    会导致 /robot_pose 不发或类型变成 Pose，Agent 解析失败、开局朝向乱。
    """
    script = ENV_PREFIX + r"""
for p in $(pgrep -f '/lib/robot_pose_publisher/robo[t]_pose_publisher' 2>/dev/null); do
  kill -KILL "$p" 2>/dev/null || true
done
sleep 1
PKG=robot_pose_publisher
BIN=robot_pose_publisher
nohup ros2 run "$PKG" "$BIN" --ros-args \
  -p use_sim_time:=false \
  -p is_stamped:=true \
  -p map_frame:=map \
  -p base_frame:=base_footprint \
  >/tmp/robot_pose_publisher_one.log 2>&1 &
sleep 2
n2=$(pgrep -f '/lib/robot_pose_publisher/robo[t]_pose_publisher' 2>/dev/null | grep -c . || true)
echo ROBOT_POSE_N=$n2
timeout 3 ros2 topic echo /robot_pose --once 2>/dev/null | head -8 || echo ROBOT_POSE_NO_MSG
true
"""
    return _run_shell(script, 45)


def _formal_nav_alive():
    """正式 ugv_nav nav.launch 是否在跑（与建图/探索互斥）。"""
    ok_nav, msg_nav = _run_shell(
        ENV_PREFIX
        + r"""
if pgrep -f '/opt/ros/.*/bin/ros2 launch [u]gv_nav nav.launch.py' >/dev/null 2>&1 \
   || pgrep -f 'ros2 launch [u]gv_nav nav.launch' >/dev/null 2>&1; then
  echo NAV_ALIVE
else
  echo NAV_ABSENT
fi
true
""",
        20,
    )
    return bool(ok_nav and "NAV_ALIVE" in str(msg_nav))


def _start_mapping_xdzs(payload=None):
    """xdzs_ugv：先保底盘/odom(DOMAIN=20)+YDLidar，再启 async_slam_toolbox。"""
    busy = _mission_busy_reason()
    # 残留 mode=MAPPING 但无 slam 进程时清掉，否则永久「请先停止建图」
    if busy and ("建图" in str(busy)):
        ok_alive, msg_alive = _run_shell(_mapping_alive_script(), 15)
        if "MAPPING_ALIVE" not in str(msg_alive or ""):
            _set_mapping_status_safe("stopped", detail="reconcile:stale_mapping_mode")
            busy = _mission_busy_reason()
    if busy:
        return False, busy
    _set_mapping_status_safe("starting", detail="opening")
    # 与微雪一致：正式导航在跑则拒绝（AMCL 与 SLAM 抢 map→odom）
    if _formal_nav_alive():
        _set_mapping_status_safe("failed", detail="nav_alive")
        return False, "当前正在导航，请先关闭导航后再建图"
    ok_ch, msg_ch = ensure_chassis()
    if not ok_ch:
        _set_mapping_status_safe("failed", detail="chassis_failed")
        return False, "chassis_failed:" + str(msg_ch)
    ok_lidar, msg_lidar = lidar_start()
    if not ok_lidar:
        _set_mapping_status_safe("failed", detail="lidar_start_failed")
        return False, "lidar_start_failed:" + str(msg_lidar)
    wait_scan = ENV_PREFIX + r"""
ok=0
for i in $(seq 1 20); do
  n=$(timeout 2 ros2 topic info /scan 2>/dev/null | grep -c 'Publisher count: [1-9]' || true)
  if [ "${n:-0}" -ge 1 ]; then ok=1; break; fi
  sleep 1
done
if [ "$ok" = "1" ]; then echo SCAN_READY; else echo SCAN_WAIT_TIMEOUT; fi
true
"""
    ok_scan, msg_scan = _run_shell(wait_scan, 60)
    if "SCAN_READY" not in str(msg_scan):
        _set_mapping_status_safe("failed", detail="scan_not_ready")
        return False, "scan_not_ready:" + str(msg_scan)

    ok_alive, msg_alive = _run_shell(_mapping_alive_script(), 30)
    if "MAPPING_ALIVE" in str(msg_alive):
        _set_mode_safe("MAPPING")
        _set_mapping_status_safe("running", detail="already")
        return True, "MAPPING_ALREADY"

    domain = _ros_domain()
    launch = ENV_PREFIX + r"""
export ROS_DOMAIN_ID=%s
nohup ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file %s >/tmp/slam_toolbox.log 2>&1 &
sleep 5
echo LAUNCH_SENT
true
""" % (
        domain,
        _SLAM_PARAMS,
    )
    ok_launch, msg_launch = _run_shell(launch, 60)
    if not ok_launch:
        _set_mapping_status_safe("failed", detail="mapping_launch_failed")
        return False, "mapping_launch_failed:" + str(msg_launch)

    for _ in range(2):
        ok_alive2, msg_alive2 = _run_shell(_mapping_alive_script(), 30)
        if "MAPPING_ALIVE" in str(msg_alive2):
            _set_mode_safe("MAPPING")
            _set_mapping_status_safe("running", detail="launched")
            return True, "MAPPING_LAUNCHED"
        time.sleep(3)
    log_tail = _run_shell("tail -40 /tmp/slam_toolbox.log 2>/dev/null || true", 15)[1]
    _set_mapping_status_safe("failed", detail="MAPPING_FAIL")
    return False, "MAPPING_FAIL:" + str(log_tail or msg_alive2)


def stop_mapping(payload=None):
    """停建图：微雪 gmapping；xdzs_ugv 停 slam_toolbox（不杀雷达）。"""
    if _is_xdzs():
        return _stop_mapping_xdzs(payload)
    script = ENV_PREFIX + r"""
collect_pids() {
  pgrep -f '[s]lam_gmapping' 2>/dev/null || true
  pgrep -f '/opt/ros/.*/bin/ros2 launch [u]gv_slam gmapping' 2>/dev/null || true
  # 停建图必须带走位姿节点，否则下次叠启多实例抢 /robot_pose
  pgrep -f '/lib/robot_pose_publisher/robo[t]_pose_publisher' 2>/dev/null || true
}
kill_pids() {
  sig="$1"
  for p in $(collect_pids); do
    kill -"$sig" "$p" 2>/dev/null || true
  done
}
kill_pids 2
sleep 2
kill_pids 15
sleep 2
left=$(collect_pids | tr '\n' ' ' | sed 's/[[:space:]]*$//')
if [ -n "$left" ]; then
  echo MAPPING_ESCALATE_KILL pids=$left
  kill_pids 9
  sleep 1
fi
left=$(collect_pids | tr '\n' ' ' | sed 's/[[:space:]]*$//')
if [ -n "$left" ]; then
  echo MAPPING_STOP_FAIL pids=$left
  exit 1
fi
echo MAPPING_STOPPED
true
"""
    _set_mapping_status_safe("stopping", detail="closing")
    ok, msg = _run_shell(script, 60)
    if ok:
        busy = _mission_busy_reason()
        if not busy:
            _set_mode_safe("IDLE")
        _set_mapping_status_safe("stopped", detail=str(msg or "")[:160])
    else:
        _set_mapping_status_safe("failed", detail="stop_failed:" + str(msg or "")[:140])
    return ok, msg


def _kill_slam_toolbox_procs(sig=15):
    """按 /proc cmdline 杀 async_slam_toolbox；禁止 bash -c + pgrep（易自匹配自杀 exit=-2）。"""
    killed = []
    try:
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            # 真实节点：lib 路径或 ros2 run 启动的 async_slam_toolbox_node
            if "async_slam_toolbox_node" not in raw:
                continue
            if "bash -lc" in raw or "_dbg_" in raw or "stack_local" in raw:
                continue
            try:
                os.kill(int(name), int(sig))
                killed.append(name)
            except (OSError, ValueError):
                pass
    except (IOError, OSError):
        pass
    return killed


def _proc_has_async_slam():
    try:
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % name, "rb") as f:
                    raw = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
            except (IOError, OSError):
                continue
            if "async_slam_toolbox_node" in raw and "bash -lc" not in raw:
                return True
    except (IOError, OSError):
        pass
    return False


def _stop_mapping_xdzs(payload=None):
    """停 slam_toolbox；保留 YDLidar / 底盘。"""
    _set_mapping_status_safe("stopping", detail="closing")
    _kill_slam_toolbox_procs(15)
    time.sleep(1.5)
    if _proc_has_async_slam():
        _kill_slam_toolbox_procs(9)
        time.sleep(0.8)
    if _proc_has_async_slam():
        _set_mapping_status_safe("failed", detail="stop_failed:still_alive")
        return False, "MAPPING_STOP_FAIL"
    busy = _mission_busy_reason()
    if not busy:
        _set_mode_safe("IDLE")
    _set_mapping_status_safe("stopped", detail="MAPPING_STOPPED")
    return True, "MAPPING_STOPPED"


def save_mapping(payload=None):
    """本机 map_saver 落盘 map_list/{dir}/map.pgm|yaml；ack 成功消息为 JSON。

    平台再经 pullMap + MinIO 登记，不再走 SSH/SFTP。
    payload 可选：fileName / displayName（仅写入回报，不影响目录名）。
    """
    import json as _json
    import time as _time

    payload = payload or {}
    display = str(
        payload.get("fileName") or payload.get("displayName") or payload.get("name") or ""
    ).strip()
    # 建图须在跑，否则 map_saver 无活 /map
    ok_alive, msg_alive = _run_shell(_mapping_alive_script(), 30)
    if "MAPPING_ALIVE" not in str(msg_alive):
        return False, "建图未在运行，请先开始建图后再保存"
    _set_mapping_status_safe("saving", detail="map_saver", display_name=display)

    dir_name = _time.strftime("%Y%m%d_%H%M%S")
    map_base = _map_list_base()
    map_dir = map_base + "/" + dir_name
    map_prefix = map_dir + "/map"
    remote_pgm = map_dir + "/map.pgm"
    remote_yaml = map_dir + "/map.yaml"
    if not display:
        display = "map_" + dir_name

    script = (
        ENV_PREFIX
        + "mkdir -p '%s' && " % map_dir
        + "ros2 run nav2_map_server map_saver_cli -f '%s' "
        "--ros-args -p save_map_timeout:=20.0 "
        "; echo MAP_SAVER_EXIT:$?; sync; "
        "if test -s '%s' && test -s '%s'; then echo MAP_FILES_OK; "
        "else echo MAP_FILES_MISSING; fi; "
        "ls -la '%s'"
        % (map_prefix, remote_pgm, remote_yaml, map_dir)
    )
    ok, msg = _run_shell(script, 100)
    files_ok = "MAP_FILES_OK" in str(msg)
    wrote_hint = ("Map saved" in str(msg)) or ("Writing map occupancy" in str(msg))
    if not files_ok:
        # 偶发落盘延迟：再探几次
        for _ in range(8 if wrote_hint else 3):
            time.sleep(0.5)
            chk = _run_shell(
                "if test -s '%s' && test -s '%s'; then echo MAP_FILES_OK; else echo MISS; fi"
                % (remote_pgm, remote_yaml),
                10,
            )[1]
            if "MAP_FILES_OK" in str(chk):
                files_ok = True
                break
    if not files_ok:
        _run_shell(
            "if [ -d '%s' ] && [ -z \"$(ls -A '%s' 2>/dev/null)\" ]; then rmdir '%s'; fi; true"
            % (map_dir, map_dir, map_dir),
            10,
        )
        _set_mapping_status_safe("running", detail="save_failed")
        return False, "地图文件未生成，请确认建图运行一段时间后再保存"

    _set_mapping_status_safe(
        "running", detail="saved", dir_name=dir_name, display_name=display
    )
    body = {
        "dir": dir_name,
        "displayName": display,
        "savePath": map_dir,
        "status": "saved",
    }
    return True, _json.dumps(body, ensure_ascii=False)


_SLAM_NAV_PARAMS = (
    "/home/ws/third_party/waveshare/ugv/src/ugv_main/ugv_nav/param/slam_nav.yaml"
)


def _explore_alive():
    ok, msg = _run_shell(
        "if pgrep -f '[e]xplore_node' >/dev/null 2>&1 "
        "|| pgrep -f 'explore_lite/[e]xplore' >/dev/null 2>&1; then "
        "echo EXPLORE_ALIVE; else echo EXPLORE_IDLE; fi",
        15,
    )
    return bool(ok and "EXPLORE_ALIVE" in str(msg))


def _slam_nav_alive():
    """临时探索 Nav2（navigation_launch + slam_nav.yaml），非正式 nav.launch。

    勿用「pgrep -af navigation_launch.py | grep slam_nav.yaml」写在同一条 bash -c：
    探测命令行自带两串字会自命中，假阳后跳过启栈 → explore 干等 costmap。
    """
    ok, msg = _run_shell(
        "ps -eo args= 2>/dev/null | grep '[n]avigation_launch.py' | grep -F 'slam_nav.yaml' "
        ">/dev/null && echo SLAM_NAV_ALIVE || echo SLAM_NAV_IDLE",
        15,
    )
    return bool(ok and "SLAM_NAV_ALIVE" in str(msg))


def _explore_costmap_ready():
    """临时 Nav2 的 global costmap 是否已有发布者（探索可订阅）。"""
    ok, msg = _run_shell(
        ENV_PREFIX
        + "timeout 8 ros2 topic info /global_costmap/costmap 2>/dev/null | "
        "grep -E 'Publisher count: *[1-9]' >/dev/null "
        "&& echo COSTMAP_OK || echo COSTMAP_IDLE",
        20,
    )
    return bool(ok and "COSTMAP_OK" in str(msg))


def _explore_log_connected():
    """explore_lite 是否已连上导航（不再只 Waiting for costmap）。"""
    ok, msg = _run_shell(
        "tail -80 /tmp/explore_lite.log 2>/dev/null | "
        "grep -E 'Connected to move_base|Got a new plan|Move Base' >/dev/null "
        "&& echo EXPLORE_READY || echo EXPLORE_WAIT",
        15,
    )
    return bool(ok and "EXPLORE_READY" in str(msg))


def start_explore(payload=None):
    """建图中启自动探索：临时 slam_nav + explore_lite（对齐业务 autoExploreStart）。

    正式 Nav2 在跑则拒绝；须建图进程在。
    """
    payload = payload or {}
    if _formal_nav_alive():
        return False, "当前正在导航，请先关闭导航后再自动探索"
    ok_map, msg_map = _run_shell(_mapping_alive_script(), 25)
    if "MAPPING_ALIVE" not in str(msg_map):
        return False, "请先开始建图，再建图完成一段时间后启动自动探索"
    if _explore_alive():
        # 进程在但可能干等 costmap：未真正连上则清掉重来
        if _explore_log_connected() or (_slam_nav_alive() and _explore_costmap_ready()):
            return True, "自动探索已在运行"
        stop_explore({})

    # 临时 Nav2（SLAM 定位参数）；勿用 slam_nav.launch
    if not _slam_nav_alive():
        launch_nav = (
            ENV_PREFIX
            + "rm -f /tmp/slam_nav_explore.log\n"
            + "nohup ros2 launch nav2_bringup navigation_launch.py "
            "use_sim_time:=false use_composition:=False autostart:=true "
            "params_file:=" + _SLAM_NAV_PARAMS + " "
            ">/tmp/slam_nav_explore.log 2>&1 &\n"
            "sleep 5\n"
            "echo SLAM_NAV_SENT\n"
            "true\n"
        )
        ok_n, msg_n = _run_shell(launch_nav, 60)
        if not ok_n:
            return False, "临时导航启动失败:" + str(msg_n)[:160]
        # 冷启 costmap 常需十余秒；alive + publisher 双门禁
        ready = False
        for _ in range(8):
            time.sleep(2)
            ctrl_ok, ctrl_msg = _run_shell(
                "pgrep -f '[c]ontroller_server' >/dev/null && echo CTRL_OK || echo CTRL_IDLE",
                10,
            )
            has_ctrl = bool(ctrl_ok and "CTRL_OK" in str(ctrl_msg))
            if _slam_nav_alive() and (has_ctrl or _explore_costmap_ready()):
                ready = True
                break
        if not ready and not _slam_nav_alive():
            tail = _run_shell(
                "tail -40 /tmp/slam_nav_explore.log 2>/dev/null || true", 15
            )[1]
            return False, "临时导航未起来:" + str(tail or msg_n)[:200]
        if not _explore_costmap_ready():
            # 再给 costmap 一点时间
            for _ in range(6):
                time.sleep(2)
                if _explore_costmap_ready():
                    break
            if not _explore_costmap_ready():
                tail = _run_shell(
                    "tail -40 /tmp/slam_nav_explore.log 2>/dev/null || true", 15
                )[1]
                return False, (
                    "临时导航 costmap 未就绪，请稍后再试或先遥控扩大白区。"
                    + str(tail or "")[:160]
                )
    # 无 CM 时补 smoothed→cmd_vel 中继
    try:
        _ensure_cmd_vel_smoothed_relay()
    except Exception:
        pass
    time.sleep(1)

    explore_cmd = (
        ENV_PREFIX
        + "rm -f /tmp/explore_lite.log\n"
        + "nohup ros2 run explore_lite explore --ros-args "
        "-p use_sim_time:=false "
        "-p costmap_topic:=/global_costmap/costmap "
        "-p costmap_updates_topic:=/global_costmap/costmap_updates "
        "-p min_frontier_size:=0.05 "
        "-p return_to_init:=false "
        "-p progress_timeout:=300.0 "
        "-p planner_frequency:=0.25 "
        "-r __node:=explore_node "
        "-r /tf:=tf -r /tf_static:=tf_static "
        ">/tmp/explore_lite.log 2>&1 &\n"
        "sleep 2\n"
        "echo EXPLORE_SENT\n"
        "true\n"
    )
    ok_e, msg_e = _run_shell(explore_cmd, 40)
    if not ok_e:
        return False, "自动探索启动失败:" + str(msg_e)[:160]
    # 须真正连上导航，禁止「进程在、只 Waiting for costmap」假成功
    for _ in range(10):
        time.sleep(1.5)
        if not _explore_alive():
            break
        if _explore_log_connected():
            return True, "自动探索已启动，请确认电量并注意周围安全"
        # 已有代价地图且进程仍在：多数现场随后会 Connected
        if _explore_costmap_ready() and _ > 4:
            return True, "自动探索已启动，请确认电量并注意周围安全"
    tail = _run_shell("tail -40 /tmp/explore_lite.log 2>/dev/null || true", 15)[1]
    if _explore_alive() and "Waiting for costmap" in str(tail):
        stop_explore({})
        return False, (
            "自动探索在等 costmap 未连上导航，已停止。请确认临时导航已起，"
            "并先遥控扩大白区后再试。" + str(tail)[:120]
        )
    if _explore_alive():
        return True, "自动探索已启动，请确认电量并注意周围安全"
    return False, (
        "自动探索未能持续运行：附近可走区域可能不足，请先遥控扩大白区。"
        + str(tail or "")[:160]
    )


def stop_explore(payload=None):
    """停 explore_lite；刹停残留目标；不杀建图。临时 slam_nav 一并清掉以免抢 map。"""
    script = (
        ENV_PREFIX
        + r"""
pkill -TERM -f 'explore_node|explore_lite' 2>/dev/null || true
pkill -TERM -f 'explore_lite/[e]xplore' 2>/dev/null || true
sleep 1
pkill -KILL -f 'explore_node|explore_lite' 2>/dev/null || true
# 临时探索 Nav2（带 slam_nav.yaml）；勿误杀正式 nav.launch；勿用会自命中的 pgrep|grep 同串
PIDS=$(ps -eo pid=,args= 2>/dev/null | grep '[n]avigation_launch.py' | grep -F 'slam_nav.yaml' | awk '{print $1}' || true)
for p in $PIDS; do kill -TERM "$p" 2>/dev/null || true; done
sleep 1
for p in $PIDS; do kill -KILL "$p" 2>/dev/null || true; done
# 零速
timeout 2 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1 || true
timeout 2 ros2 topic pub --once /cmd_vel_nav geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1 || true
echo EXPLORE_STOPPED
true
"""
    )
    ok, msg = _run_shell(script, 40)
    if ok and "EXPLORE_STOPPED" in str(msg):
        return True, "自动探索已停止"
    return bool(ok), str(msg or "stopExplore done")[:200]


def ensure_madgwick():
    """本机现行策略：禁止 imu_filter_madgwick。

    现场证据（2026-11-06）：madgwick 静止时 /odom yaw 可数秒转 80°~147°。
    现行航向改走官方 rf2o→/imu/data→base_node；本函数只清残留 madgwick，**不再拉起**。

    白名单动作名仍叫 ensureMadgwick，避免改平台/Agent 协议。
    """
    sh_path = "/tmp/_ensure_madgwick_once.sh"
    body = (
        "#!/bin/bash\nset +e\n"
        # [i] 括号技巧：勿匹配本脚本字面量
        + "PAT='/lib/imu_filter_madgwick/[i]mu_filter_madgwick_node'\n"
        + 'mapfile -t PIDS < <(pgrep -f "$PAT" 2>/dev/null | sort -n)\n'
        + "N=${#PIDS[@]}\n"
        + 'if [ "$N" -eq 0 ]; then\n'
        + "  echo madgwick_absent_ok_use_wheel_yaw\n"
        + "  exit 0\n"
        + "fi\n"
        + 'for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null || true; done\n'
        + "sleep 1\n"
        + 'for p in $(pgrep -f "$PAT" 2>/dev/null); do kill -KILL "$p" 2>/dev/null || true; done\n'
        + 'LEFT=$(pgrep -f "$PAT" 2>/dev/null | wc -l)\n'
        + 'echo madgwick_killed was=$N left=$LEFT\n'
        + 'if [ "$LEFT" -eq 0 ]; then exit 0; fi\n'
        + "exit 1\n"
    )
    try:
        with open(sh_path, "w") as f:
            f.write(body)
        os.chmod(sh_path, 0o755)
    except Exception as e:
        return False, "write_ensure_madgwick_sh:%s" % e
    return _run_shell("bash %s" % sh_path, 30)


def revive_odom():
    """热启 base_node：/odom 停更或位姿假死时自愈。

    注意：禁止在同一 bash -c 字面量里写 ``base_node`` 再 pgrep，否则会 SIGTERM 自杀
    （现场曾因此 /odom Publisher=0，探索永远等 costmap、车不动）。
    """
    # 先清旧 base_node（模式串 [b] 不自匹配）；保留官方 rf2o（航向源）
    _run_shell(
        "for p in $(pgrep -f '/ugv_base_node/lib/ugv_base_node/[b]ase_node' 2>/dev/null); do "
        "kill -TERM \"$p\" 2>/dev/null || true; done; sleep 2; "
        "for p in $(pgrep -f '/ugv_base_node/lib/ugv_base_node/[b]ase_node' 2>/dev/null); do "
        "kill -KILL \"$p\" 2>/dev/null || true; done; "
        "echo KILLED; true",
        20,
    )
    sh_path, log_path = _write_base_node_launcher("/tmp/base_node_revive.log")
    subprocess.Popen(
        ["bash", "-lc", "nohup %s >%s 2>&1 &" % (sh_path, log_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(3.0)
    _run_shell(
        "if pgrep -af 'odom_tf_rela[y]' | grep -v pgrep >/dev/null 2>&1; then echo RELAY_OK; "
        "elif [ -f /home/ws/services/mqtt_agent/src/odom_tf_relay.py ]; then "
        "nohup python3 -u /home/ws/services/mqtt_agent/src/odom_tf_relay.py >/tmp/odom_tf_relay.log 2>&1 & "
        "echo RELAY_LAUNCHED; fi; true",
        15,
    )
    # 补航向源：xdzs 真 IG2；微雪在雷达在跑时补官方 rf2o
    if _is_xdzs():
        _heading_source_start()
    else:
        alive_ok, alive_msg = _run_shell(
            "pgrep -f '[l]dlidar_node' >/dev/null 2>&1 && echo YES || echo NO", 10
        )
        if alive_ok and "YES" in str(alive_msg or ""):
            rf2o_start()
    if _base_node_running():
        return True, "odom_revived"
    try:
        with open(log_path, "r") as f:
            tail = f.read()[-800:]
    except Exception:
        tail = ""
    return False, ("odom_revive_failed\n" + tail).strip()


def ensure_laser_filter():
    """确保 scan_box_filter：/scan → /scan_obs（costmap 避障用，AMCL 仍订 /scan）。"""
    script = r"""
set -e
""" + ENV_PREFIX + r"""
FILTER=/home/ws/services/mqtt_agent/src/laser_filter/scan_box_filter.py
[ -f "$FILTER" ] || FILTER=/tmp/scan_box_filter.py
if pgrep -af 'scan_box_filter' | grep -v pgrep >/dev/null 2>&1; then
  echo laser_filter_already
  exit 0
fi
if [ ! -f "$FILTER" ]; then
  echo laser_filter_missing
  exit 1
fi
nohup python3 -u "$FILTER" >/tmp/scan_box_filter.log 2>&1 &
sleep 2
if pgrep -af 'scan_box_filter' | grep -v pgrep >/dev/null 2>&1; then
  echo laser_filter_started
  exit 0
fi
echo laser_filter_start_failed
tail -30 /tmp/scan_box_filter.log 2>/dev/null || true
exit 1
"""
    return _run_shell(script, 30)


def clear_local_costmap():
    """调用 Nav2 清局部代价图（堵死恢复）。"""
    script = (
        ENV_PREFIX
        + "timeout 8 ros2 service call /local_costmap/clear_entirely_local_costmap "
        + "nav2_msgs/srv/ClearEntireCostmap '{}' 2>/dev/null | head -20; "
        + "echo CLEAR_DONE"
    )
    return _run_shell(script, 20)


def execute(action, payload=None, sim=False):
    """串行执行白名单 stack 动作（进程内+文件锁）。"""
    action = str(action or "").strip()
    if action not in ALLOWED:
        return False, "unknown action: " + action
    if sim:
        return True, "sim ok"
    with _FileLock(LOCK_PATH):
        if action == "ensureChassis":
            return ensure_chassis()
        if action == "lidarStart":
            return lidar_start()
        if action == "lidarStop":
            return lidar_stop()
        if action == "lidarRestart":
            return lidar_restart()
        if action == "startNav2":
            return start_nav2(payload or {})
        if action == "stopNav2":
            return stop_nav2()
        if action == "startMapping":
            return start_mapping(payload or {})
        if action == "stopMapping":
            return stop_mapping(payload or {})
        if action == "saveMapping":
            return save_mapping(payload or {})
        if action == "startExplore":
            return start_explore(payload or {})
        if action == "stopExplore":
            return stop_explore(payload or {})
        if action == "ensureMadgwick":
            return ensure_madgwick()
        if action == "reviveOdom":
            return revive_odom()
        if action == "ensureLaserFilter":
            return ensure_laser_filter()
        if action == "clearLocalCostmap":
            return clear_local_costmap()
        if action == "getOdomCalib":
            from odom_calib_local import get_odom_calib

            return get_odom_calib(payload or {})
        if action == "setOdomCalib":
            from odom_calib_local import set_odom_calib

            return set_odom_calib(payload or {})
        if action == "restartAgent":
            return _restart_agent_fallback()
        if action == "restartSensorHub":
            return _restart_sensor_hub_fallback()
    return False, "unhandled"


def _restart_agent_fallback():
    """兼容兜底：进程退出，由 systemd 拉起（优先走 agent 内拦截）。"""
    import threading

    def _die():
        time.sleep(1.5)
        print("[stack_local] restartAgent → exit for systemd relaunch")
        os._exit(0)

    threading.Thread(target=_die, name="restart-agent-fallback", daemon=True).start()
    return True, "Agent 将在约 1.5s 后退出并由 systemd 拉起"


def _restart_sensor_hub_fallback():
    """兼容兜底：HTTP POST hub /api/admin/restart。"""
    try:
        from proximity_local import _hub_base_candidates

        bases = list(_hub_base_candidates() or [])
    except Exception:
        bases = []
    if not bases:
        bases = ["http://127.0.0.1:18765", "http://172.17.0.1:18765"]
    last = ""
    for base in bases:
        url = str(base).rstrip("/") + "/api/admin/restart"
        try:
            import urllib.request as _ur

            req = _ur.Request(url, data=b"{}")
            req.add_header("Content-Type", "application/json")
            resp = _ur.urlopen(req, timeout=3.0)
            try:
                body = resp.read().decode("utf-8", "replace")
            finally:
                try:
                    resp.close()
                except Exception:
                    pass
            if resp.getcode() and int(resp.getcode()) < 300:
                return True, "已请求重启 sensor_hub (%s) %s" % (url, (body or "")[:80])
            last = "http %s" % resp.getcode()
        except Exception as e:
            last = str(e)[:100]
            continue
    return False, "无法触达 sensor_hub 重启接口：" + (last or "unknown")
