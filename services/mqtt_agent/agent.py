#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机载 MQTT Agent（M1 上行 + M2 下行 + M3 stack + 推流 stream + 云台）。

用途：连 Broker；上行 presence/pose/battery/health/imu/cameras/event/nav/event/upgrade/event/control；
      下行 cmd/motion、cmd/nav、cmd/stack、cmd/map、cmd/stream、cmd/gimbal、cmd/led、cmd/mission、cmd/tts、cmd/upgrade、cmd/control。
      真 IMU（/imu/ig2/data）有帧才发 telemetry/imu；无设备不上行、health.imuPresent=false。
      多端控制租约：信封 from=serviceId；自动 claim；同级先后（后到挤先到）。
前置：pip install -r requirements.txt；Broker 账号与平台 mqtt.* 一致；推流需本机 ffmpeg。
禁止：非白名单 stack/stream/map/upgrade 动作；不替代局域网 direct 调试档；不自建 MediaMTX。
说明：任务占位/模式/泊位/速度链偏好落盘 onboard_state（对齐普维机载忙闲）。

模式：
  --sim          无 ROS：定时假上行 + 收到 cmd 打日志/ack（平台联调）
  （默认）       订本机 rosbridge；M2 运动/导航；M3 stack；推流 stream_local+ffmpeg；云台
"""
from __future__ import print_function

import argparse
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import uuid

# 保证从仓库根或 mqtt_agent 目录启动都能 import stack_local
_AGENT_DIR = os.path.dirname(os.path.abspath(__file__))
if _AGENT_DIR not in sys.path:
    sys.path.insert(0, _AGENT_DIR)

try:
    import paho.mqtt.client as mqtt
except ImportError:
    print("缺少 paho-mqtt，请: pip install paho-mqtt", file=sys.stderr)
    sys.exit(2)


def env(name, default=None):
    v = os.environ.get(name)
    return v if v not in (None, "") else default


def quat_from_yaw(yaw):
    half = float(yaw) * 0.5
    return {"x": 0.0, "y": 0.0, "z": math.sin(half), "w": math.cos(half)}


from agent_shared import NAV_STATUS_TEXT
from agent_control import ControlMixin
from agent_upgrade import UpgradeMixin
from agent_navigation import NavigationMixin
from agent_stack import StackMixin
from agent_vision import VisionMixin
from agent_hardware import HardwareMixin
from agent_voice import VoiceMixin
from agent_mapping import MappingMixin
from agent_motion import MotionMixin
from agent_health import HealthMixin
from agent_rosbridge import RosbridgeMixin


class MqttAgent(
    ControlMixin,
    UpgradeMixin,
    NavigationMixin,
    StackMixin,
    VisionMixin,
    HardwareMixin,
    VoiceMixin,
    MappingMixin,
    MotionMixin,
    HealthMixin,
    RosbridgeMixin,
):
    def __init__(self, args):
        self.sn = args.sn
        self.prefix = args.topic_prefix.rstrip("/")
        self.host = args.host
        self.port = args.port
        self.username = args.username
        self.password = args.password
        self.sim = args.sim
        self.rosbridge_url = args.rosbridge
        self.pose_hz = args.pose_hz
        self.battery_period = args.battery_period
        self.health_period = args.health_period
        self.motion_ttl_ms = args.motion_ttl_ms
        self._stop = threading.Event()
        self._client = None
        self._pose_frame = "map"
        self._last_pose = {"x": 0.0, "y": 0.0, "theta": 0.0, "frame": "map"}
        # 建图：落图用 /robot_pose（map 系，与 OccupancyGrid 同框）；rel* 仍由 odom 相对起点
        self._mapping_active = False
        self._mapping_pose_origin = None  # (x, y, theta) 或 None=待锁存
        self._mapping_rel = (0.0, 0.0, 0.0)  # 最近一帧相对 odom（状态栏）
        self._last_mapping_map_pose_mono = 0.0  # 最近 /robot_pose 时刻（仅缓存）
        self._last_mapping_map_pose = None  # 保存落图用 map 位姿缓存，不进 pose.updated
        self._last_battery = {"percentage": 80, "batteryLevel": 80, "voltage": 12.0}
        self._ros_ws = None
        self._ros_lock = threading.Lock()
        self._adv = {"cmd_vel": False, "goal_pose": False, "initialpose": False}
        self._last_motion_mono = 0.0
        self._motion_seq = -1
        self._cmd_stats = {
            "motion": 0, "nav": 0, "stack": 0, "map": 0, "stream": 0, "gimbal": 0, "lift": 0, "led": 0, "mission": 0,
        }
        # stack/map 在独立线程执行，避免阻塞 MQTT on_message（拉图/启栈可达数十秒）
        self._stack_lock = threading.Lock()
        self._map_lock = threading.Lock()
        # 升级/重启互斥：防重复下发与异步叠操作
        self._upgrade_lock = threading.Lock()
        self._upgrade_inflight = False
        self._restart_lock = threading.Lock()
        self._restart_pending = set()  # {"restartAgent"} / {"restartSensorHub"}
        # 启动时加载机载权威态（任务占位跨 Agent 重启仍在）
        try:
            from onboard_state import (
                load_state,
                snapshot_for_health,
                add_nav2_status_listener,
                add_mapping_status_listener,
            )
            self._onboard_boot = snapshot_for_health()
            print("[agent] onboard_state loaded mode=%s busy=%s"
                  % (self._onboard_boot.get("mode"), self._onboard_boot.get("missionBusy")))
            # Nav2 / 建图启停态一变就上行，不等 health_period
            add_nav2_status_listener(self._on_nav2_status_changed)
            add_mapping_status_listener(self._on_mapping_status_changed)
        except Exception as e:
            self._onboard_boot = {}
            print("[agent] onboard_state load skip:", e)
        self._stream_lock = threading.Lock()
        self._last_nav_status = -1
        self._nav_status_mono = 0.0
        # 新 goal 发出后忽略旧 GoalStatus SUCCEEDED，直到见到 ACCEPTED/EXECUTING
        self._nav_await_executing = False
        # 机载闭环等待（navigateToPoseAndWait / dock）可被 cancel/estop 打断
        self._nav_wait_abort = threading.Event()
        # 整段巡航 SM
        self._cruise_abort = threading.Event()
        self._cruise_pause = threading.Event()
        self._cruise_continue = threading.Event()
        self._cruise_active = False
        self._cruise_lock = threading.Lock()
        # 边缘计划快照：MQTT 连上后尝试续跑（防重复调度）
        self._plan_boot_handled = False
        # rosbridge 在话题尚无 publisher 时订阅会静默无数据，需周期性重订
        self._ros_resub_mono = 0.0
        self._cameras_period = float(getattr(args, "cameras_period", 30) or 30)
        self._camera_topic = env("ROBOT_CAMERA_TOPIC", "/usb_cam/image_raw/compressed")
        self._map_period = float(env("XDZS_MAP_PERIOD", "2.0") or 2.0)
        # 默认 160：约 25k 格仍远小于网关 WS 64KB；过小预览发糊
        self._map_max_side = int(env("XDZS_MAP_MAX_SIDE", "160") or 160)
        self._last_map_mono = 0.0
        self._last_map_stamp = None  # OccupancyGrid header stamp；未变则不上行，避免「更新时间」假刷新
        self._map_logged = False
        # 建图预览模式：scan=雷达（默认轻量）；grid=低频率 OccupancyGrid。
        # 兼容旧环境变量：XDZS_MAP_LIVE_PREVIEW=1 启动即 grid。
        _env_live = str(env("XDZS_MAP_LIVE_PREVIEW", "0") or "0").strip().lower()
        _env_mode = str(env("XDZS_MAP_PREVIEW_MODE", "") or "").strip().lower()
        if _env_mode in ("grid", "map", "occupancy", "occupancygrid"):
            self._map_preview_mode = "grid"
        elif _env_mode in ("scan", "radar", "lidar"):
            self._map_preview_mode = "scan"
        elif _env_live in ("1", "true", "yes"):
            self._map_preview_mode = "grid"
        else:
            self._map_preview_mode = "scan"
        # 兼容旧布尔读法（部分路径仍引用）
        self._map_live_preview = self._map_preview_mode == "grid"
        self._scan_period = float(env("XDZS_SCAN_PERIOD", "0.5") or 0.5)
        self._scan_max_beams = int(env("XDZS_SCAN_MAX_BEAMS", "120") or 120)
        self._last_scan_mono = 0.0
        self._scan_sub_active = False
        self._scan_logged = False
        # 非建图时也上行抽稀 /scan（与建图雷达预览共用 _publish_scan_preview）。
        # 建图+grid 仍互斥退订。默认开；现场可 env/MQTT 关流量。
        _env_live_scan = str(env("XDZS_LIVE_SCAN", "1") or "1").strip().lower()
        self._live_scan = _env_live_scan not in ("0", "false", "no", "off")
        # /map 原始 OccupancyGrid 经 rosbridge 可达数 MB；叠订+recv 持锁会拖死遥控
        self._map_sub_active = False
        self._map_job_q = queue.Queue(maxsize=1)
        self._map_drop_count = 0
        t_map = threading.Thread(target=self._map_preview_worker, name="map-preview")
        t_map.daemon = True
        t_map.start()
        # /odom 健康：导航也持续跟踪（不仅建图），供看门狗与 health 上行
        self._last_odom_mono = 0.0
        self._last_odom_hdr = None  # (sec, nanosec)
        self._last_odom_pose = None  # (x, y, theta)
        self._odom_same_hdr_since = 0.0
        self._odom_pose_unchanged_since = 0.0
        self._last_odom_revive_mono = 0.0
        self._odom_revive_count = 0
        # AMCL 质量：协方差 xy（m²）；过大则拒发 goal / 先清局部代价图
        self._amcl_cov_x = None
        self._amcl_cov_y = None
        self._amcl_pose_mono = 0.0
        self._last_clear_local_mono = 0.0
        # 默认：单轴 >0.6 软清图仍发；>2.0 硬拒（须重设初始位姿）
        self._amcl_soft_cov = float(env("XDZS_AMCL_SOFT_COV", "0.6") or 0.6)
        self._amcl_hard_cov = float(env("XDZS_AMCL_HARD_COV", "2.0") or 2.0)
        # 真 IMU（LPMS-IG2 /imu/ig2/data）：有帧才上行 telemetry/imu；无设备不上发
        self._imu_hz = float(env("XDZS_IMU_HZ", "5") or 5)
        self._last_imu_mono = 0.0
        self._last_imu_pub_mono = 0.0
        self._last_imu = None  # 最近一帧 rpy 载荷（含 present）
        self._imu_fresh_s = float(env("XDZS_IMU_FRESH_S", "3.0") or 3.0)
        # 多端控制租约（机载权威；平台 mqtt.service-id → 信封 from）
        try:
            from control_lease_local import ControlLease

            self._control_lease = ControlLease()
            print(
                "[agent] control_lease enabled=%s ttlMs=%s"
                % (self._control_lease.enabled, self._control_lease.ttl_ms)
            )
        except Exception as e:
            self._control_lease = None
            print("[agent] control_lease init skip:", e)
        # 整机运维日志上行：边沿/处置 → event/ops（业务端经平台 WS/API 订阅）
        try:
            import ops_log_local

            ops_log_local.set_uplink(self._publish_ops_event)
        except Exception as e:
            print("[agent] ops_log uplink skip:", e)

    # rosbridge 订阅表；先保证 pose/battery，导航 status 用宽松 type
    # /map 不进常订：仅建图会话订（否则大 OccupancyGrid JSON 堵死 cmd_vel）
    # /imu/ig2/data：真 IMU；无 publisher 时静默无帧 → health.imuPresent=false
    # 不订 rf2o 假 /imu/data（仅 yaw 喂 base_node，不作 HUD 姿态）
    ROS_SUBS = (
        ("/amcl_pose", "geometry_msgs/PoseWithCovarianceStamped"),
        # Humble 实际类型 std_msgs/msg/Float32；空 type 让 rosbridge 自推断更稳
        ("/voltage", ""),
        ("/odom", "nav_msgs/Odometry"),
        # gmapping 会话由 robot_pose_publisher 发 map→base；空 type 让 rosbridge 自推断更稳
        ("/robot_pose", ""),
        # 部分机载 rosbridge 对 action status 的 type 较严；空 type 让服务端自推断
        ("/navigate_to_pose/_action/status", ""),
        ("/imu/ig2/data", "sensor_msgs/Imu"),
    )
    ROS_SUB_MAP = ("/map", "")

    def topic(self, suffix):
        return "%s/%s/%s" % (self.prefix, self.sn, suffix)

    def envelope(self, channel, event, payload, request_id=None):
        obj = {
            "v": 1,
            "sn": self.sn,
            "ts": int(time.time() * 1000),
            "channel": channel,
            "event": event,
            "payload": payload,
        }
        if request_id:
            obj["requestId"] = request_id
        return obj

    def publish(self, suffix, obj, qos=0, retain=False):
        if not self._client:
            return
        body = json.dumps(obj, ensure_ascii=False)
        self._client.publish(self.topic(suffix), body, qos=qos, retain=retain)

    def publish_ack(self, request_id, ok, action, msg="", extra=None):
        if not request_id:
            return
        payload = {
            "ok": bool(ok),
            "action": action or "",
            "msg": msg or "",
            "ts": int(time.time() * 1000),
        }
        if isinstance(extra, dict):
            for k, v in extra.items():
                if k in ("ok", "action", "msg", "ts"):
                    continue
                payload[k] = v
        self.publish(
            "ack/%s" % request_id,
            self.envelope("ack", "cmd.ack", payload, request_id=request_id),
            qos=1,
        )

    def on_connect(self, client, userdata, flags, rc):
        print("[agent] MQTT connected rc=%s broker=%s:%s" % (rc, self.host, self.port))
        online = self.envelope("runtime", "presence.updated", {"status": "online", "presence": "online"})
        self.publish("presence", online, qos=1, retain=True)
        # M2：订下行
        client.subscribe(self.topic("cmd/motion"), qos=0)
        client.subscribe(self.topic("cmd/nav"), qos=1)
        client.subscribe(self.topic("cmd/stack"), qos=1)
        client.subscribe(self.topic("cmd/map"), qos=1)
        client.subscribe(self.topic("cmd/stream"), qos=1)
        client.subscribe(self.topic("cmd/gimbal"), qos=1)
        client.subscribe(self.topic("cmd/lift"), qos=1)
        client.subscribe(self.topic("cmd/led"), qos=1)
        client.subscribe(self.topic("cmd/tts"), qos=1)
        client.subscribe(self.topic("cmd/mission"), qos=1)
        client.subscribe(self.topic("cmd/upgrade"), qos=1)
        client.subscribe(self.topic("cmd/control"), qos=1)
        print("[agent] subscribed cmd/motion cmd/nav cmd/stack cmd/map cmd/stream "
              "cmd/gimbal cmd/lift cmd/led cmd/tts cmd/mission cmd/upgrade cmd/control")
        self._publish_cameras(retain=True)
        # 连上后尽快上报含 busy 的 health，供平台启任务前读机载
        try:
            self._publish_health()
        except Exception:
            pass
        # 边缘计划快照：稍等 rosbridge/Nav2，再续跑或标中断
        if not self._plan_boot_handled:
            self._plan_boot_handled = True
            threading.Thread(
                target=self._boot_plan_snapshot, name="plan-boot", daemon=True
            ).start()

    def on_message(self, client, userdata, msg):
        try:
            root = json.loads(msg.payload.decode("utf-8"))
        except Exception:
            print("[agent] bad json topic=", msg.topic)
            return
        if not isinstance(root, dict):
            return
        payload = root.get("payload")
        if not isinstance(payload, dict):
            payload = root
        request_id = root.get("requestId")
        topic = msg.topic or ""
        # 解析相对 cmd 名与 action，供控制租约门禁
        rel_cmd = ""
        for suf in (
            "cmd/motion", "cmd/nav", "cmd/stack", "cmd/map", "cmd/stream",
            "cmd/gimbal", "cmd/lift", "cmd/led", "cmd/tts", "cmd/mission", "cmd/upgrade", "cmd/control",
        ):
            if topic.endswith("/" + suf) or topic.endswith(suf):
                rel_cmd = suf
                break
        action = ""
        if isinstance(payload, dict):
            action = str(payload.get("action") or "").strip()
        if not action and root.get("event"):
            ev = str(root.get("event") or "")
            if "." in ev:
                action = ev.split(".", 1)[-1].strip()

        if rel_cmd == "cmd/control":
            self._handle_control(payload, request_id, root)
            return

        if not self._gate_control_lease(rel_cmd, action, root, payload, request_id):
            return

        if topic.endswith("/cmd/motion"):
            self._handle_motion(payload, request_id)
        elif topic.endswith("/cmd/nav"):
            self._handle_nav(payload, request_id, root)
        elif topic.endswith("/cmd/stack"):
            self._handle_stack(payload, request_id, root)
        elif topic.endswith("/cmd/map"):
            self._handle_map(payload, request_id, root)
        elif topic.endswith("/cmd/stream"):
            self._handle_stream(payload, request_id, root)
        elif topic.endswith("/cmd/gimbal"):
            self._handle_gimbal(payload, request_id, root)
        elif topic.endswith("/cmd/lift"):
            self._handle_lift(payload, request_id, root)
        elif topic.endswith("/cmd/led"):
            self._handle_led(payload, request_id, root)
        elif topic.endswith("/cmd/tts"):
            self._handle_tts(payload, request_id, root)
        elif topic.endswith("/cmd/mission"):
            self._handle_mission(payload, request_id, root)
        elif topic.endswith("/cmd/upgrade"):
            self._handle_upgrade(payload, request_id, root)

    def start_mqtt(self):
        client_id = "robot-agent-%s-%s" % (self.sn, int(time.time()) % 100000)
        self._client = mqtt.Client(client_id=client_id, clean_session=True)
        if self.username:
            self._client.username_pw_set(self.username, self.password)
        will = self.envelope("runtime", "presence.updated", {"status": "offline", "presence": "offline"})
        self._client.will_set(self.topic("presence"), json.dumps(will), qos=1, retain=True)
        self._client.on_connect = self.on_connect
        self._client.on_message = self.on_message
        self._client.connect(self.host, self.port, keepalive=30)
        self._client.loop_start()
        t = threading.Thread(target=self._motion_watchdog)
        t.daemon = True
        t.start()
        # 轻量 health 上行：供平台 capability-status / mapping/status 免 SSH
        ht = threading.Thread(target=self._health_loop)
        ht.daemon = True
        ht.start()
        ot = threading.Thread(target=self._odom_watchdog_loop)
        ot.daemon = True
        ot.start()

    def stop(self):
        self._stop.set()
        try:
            try:
                from stream_local import stop_push

                stop_push(sim=self.sim)
            except Exception:
                pass
            self._apply_cmd_vel(0.0, 0.0)
            offline = self.envelope("runtime", "presence.updated", {"status": "offline", "presence": "offline"})
            if self._client:
                self.publish("presence", offline, qos=1, retain=True)
                time.sleep(0.3)
                self._client.loop_stop()
                self._client.disconnect()
        except Exception as e:
            print("[agent] stop err:", e)

    def run_sim(self):
        t0 = time.time()
        next_batt = 0.0
        next_health = 0.0
        next_cameras = 0.0
        period = 1.0 / max(self.pose_hz, 0.1)
        while not self._stop.is_set():
            now = time.time()
            ang = (now - t0) * 0.2
            pose = {
                "x": 0.5 * math.cos(ang),
                "y": 0.5 * math.sin(ang),
                "theta": ang,
                "frame": self._pose_frame,
                "linearVel": 0.0,
                "angularVel": 0.2,
                "ts": int(now * 1000),
            }
            self._last_pose = pose
            self.publish(
                "telemetry/pose",
                self.envelope("telemetry", "pose.updated", pose),
                qos=0,
            )
            if now >= next_batt:
                batt = {
                    "percentage": 78,
                    "batteryLevel": 78,
                    "voltage": 12.1,
                    "current": 0.0,
                    "ts": int(now * 1000),
                }
                self._last_battery = batt
                self.publish(
                    "telemetry/battery",
                    self.envelope("telemetry", "battery.updated", batt),
                    qos=1,
                )
                next_batt = now + self.battery_period
            if now >= next_health:
                # sim 与真机共用快照字段；_health_loop 也会发，此处保留兼容短周期
                self._publish_health()
                next_health = now + self.health_period
            if now >= next_cameras:
                self._publish_cameras(retain=True)
                next_cameras = now + max(5.0, self._cameras_period)
            self._stop.wait(period)

    def run_rosbridge(self):
        """同步 create_connection + recv 循环（WebSocketApp 在本机偶发收不到 publish）。"""
        try:
            import websocket
        except ImportError:
            print("rosbridge 模式需要 websocket-client", file=sys.stderr)
            sys.exit(2)

        rate_lock = threading.Lock()
        next_pose = [0.0]
        next_batt = [0.0]
        pose_rx = [0]

        def handle_message(message):
            try:
                msg = json.loads(message)
            except Exception:
                return
            op = msg.get("op")
            if op and op != "publish":
                if op == "status" and msg.get("level") not in (None, "none", "info"):
                    print("[agent] rosbridge status:", msg.get("msg") or msg)
                return
            topic = msg.get("topic") or ""
            msg_data = msg.get("msg") or {}
            now = time.time()
            if topic in ("/amcl_pose", "/robot_pose", "/odom"):
                if pose_rx[0] < 3:
                    pose_rx[0] += 1
                    print("[agent] ros pose msg#%s topic=%s" % (pose_rx[0], topic))
            # 建图：落图用 /robot_pose(map)；忽略 AMCL。导航：amcl/robot_pose 均可
            if topic in ("/amcl_pose", "/robot_pose"):
                if self._mapping_active and topic == "/amcl_pose":
                    return
                # PoseWithCovariance / PoseStamped / 裸 Pose 三种布局
                if topic == "/amcl_pose":
                    cov = (msg_data.get("pose") or {}).get("covariance") or msg_data.get("covariance")
                    if isinstance(cov, (list, tuple)) and len(cov) >= 8:
                        try:
                            self._amcl_cov_x = float(cov[0])
                            self._amcl_cov_y = float(cov[7])
                            self._amcl_pose_mono = now
                        except Exception:
                            pass
                pose = (
                    msg_data.get("pose", {}).get("pose")
                    or msg_data.get("pose")
                    or msg_data
                )
                pos = pose.get("position") or {}
                ori = pose.get("orientation") or {}
                if not pos:
                    return
                z = float(ori.get("z") or 0.0)
                w = float(ori.get("w") or 1.0)
                theta = math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)
                x = float(pos.get("x") or 0.0)
                y = float(pos.get("y") or 0.0)
                if self._mapping_active:
                    # map 位姿缓存供保存落图；栅格预览时再上行，与 OccupancyGrid 同框落标
                    self._last_mapping_map_pose = {
                        "x": x,
                        "y": y,
                        "theta": theta,
                        "frame": "map",
                        "ts": int(now * 1000),
                    }
                    self._last_mapping_map_pose_mono = now
                    if self._map_preview_mode != "grid":
                        # 雷达模式：状态栏走 odom+rel*，勿用 map 绝对坐标刷姿态
                        return
                    rel_x, rel_y, rel_th = self._mapping_rel or (0.0, 0.0, 0.0)
                    payload = {
                        "x": x,
                        "y": y,
                        "theta": theta,
                        "relX": rel_x,
                        "relY": rel_y,
                        "relTheta": rel_th,
                        "frame": "map",
                        "ts": int(now * 1000),
                    }
                    with rate_lock:
                        if now < next_pose[0]:
                            return
                        next_pose[0] = now + 1.0 / max(self.pose_hz, 0.1)
                    self._last_pose = payload
                    self.publish(
                        "telemetry/pose",
                        self.envelope("telemetry", "pose.updated", payload),
                        qos=0,
                    )
                    return
                payload = {
                    "x": x,
                    "y": y,
                    "theta": theta,
                    "frame": "map",
                    "ts": int(now * 1000),
                }
                with rate_lock:
                    if now < next_pose[0]:
                        return
                    next_pose[0] = now + 1.0 / max(self.pose_hz, 0.1)
                self._last_pose = payload
                self.publish("telemetry/pose", self.envelope("telemetry", "pose.updated", payload), qos=0)
            elif topic == "/odom":
                pose = msg_data.get("pose", {}).get("pose") or {}
                pos = pose.get("position") or {}
                ori = pose.get("orientation") or {}
                if not pos:
                    return
                z = float(ori.get("z") or 0.0)
                w = float(ori.get("w") or 1.0)
                theta = math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)
                x = float(pos.get("x") or 0.0)
                y = float(pos.get("y") or 0.0)
                # 导航/建图都跟踪：假死看门狗依赖（非建图仍不上行 pose.updated）
                self._note_odom_msg(msg_data, x, y, theta, now)
                if not self._mapping_active:
                    return
                # 建图：rel* 相对开局锁存；雷达模式上行 odom，栅格模式只刷新 rel*
                rel_x, rel_y, rel_th = self._relative_mapping_odom(x, y, theta)
                self._mapping_rel = (rel_x, rel_y, rel_th)
                if self._map_preview_mode == "grid":
                    return
                payload = {
                    "x": x,
                    "y": y,
                    "theta": theta,
                    "relX": rel_x,
                    "relY": rel_y,
                    "relTheta": rel_th,
                    "frame": "odom",
                    "ts": int(now * 1000),
                }
                with rate_lock:
                    if now < next_pose[0]:
                        return
                    next_pose[0] = now + 1.0 / max(self.pose_hz, 0.1)
                self._last_pose = payload
                self.publish("telemetry/pose", self.envelope("telemetry", "pose.updated", payload), qos=0)
            elif topic == "/navigate_to_pose/_action/status":
                self._on_nav_status_msg(msg_data)
            elif topic == "/map":
                if not self._mapping_active or self._map_preview_mode != "grid":
                    return
                # 仅入队；大 JSON 解析已发生，下采样切后台，尽快回到 recv/遥控
                self._enqueue_map_preview(msg_data)
            elif topic == "/scan":
                if not self._want_scan_uplink():
                    return
                self._publish_scan_preview(msg_data)
            elif topic == "/imu/ig2/data":
                self._on_imu_msg(msg_data, now)
            elif topic == "/voltage":
                data = msg_data.get("data", msg_data)
                try:
                    voltage = float(data)
                except Exception:
                    return
                pct = max(0, min(100, int((voltage - 10.5) / (12.6 - 10.5) * 100)))
                payload = {
                    "percentage": pct,
                    "batteryLevel": pct,
                    "voltage": voltage,
                    "ts": int(now * 1000),
                }
                self._last_battery = payload
                with rate_lock:
                    if now < next_batt[0]:
                        return
                    next_batt[0] = now + self.battery_period
                if not getattr(self, "_battery_logged", False):
                    self._battery_logged = True
                    print("[agent] battery from /voltage V=%.2f pct=%s" % (voltage, pct))
                self.publish(
                    "telemetry/battery",
                    self.envelope("telemetry", "battery.updated", payload),
                    qos=1,
                )

        def do_subscribe():
            # 稳定 id + 先退再订；/map 仅建图会话
            self._resubscribe_ros_topics(force=True)

        while not self._stop.is_set():
            ws = None
            try:
                print("[agent] rosbridge connecting", self.rosbridge_url)
                ws = websocket.create_connection(self.rosbridge_url, timeout=10)
                ws.settimeout(0.3)
                with self._ros_lock:
                    self._ros_ws = ws
                    self._adv = {"cmd_vel": False, "goal_pose": False, "initialpose": False}
                print("[agent] rosbridge open", self.rosbridge_url)
                do_subscribe()
                print("[agent] subscribed ros topics + nav status")
                next_cameras = time.time() + 2.0
                while not self._stop.is_set():
                    now = time.time()
                    if now >= next_cameras:
                        self._publish_cameras(retain=True)
                        next_cameras = now + max(5.0, self._cameras_period)
                    # 禁止周期性 unsubscribe+/odom：15s 退订空窗会被看门狗当成假死，
                    # 连环热杀 base_node → 平台 ensureOdomHealthy stamp2 空 → 导航起不来。
                    # 话题晚启动只靠栈动作后的 force 重订（见 _handle_stack）。
                    try:
                        # 禁止在锁内 recv：大 /map JSON 可读数秒，持锁会饿死 cmd_vel
                        message = ws.recv()
                    except Exception as e:
                        # 超时继续；其它错误重连
                        en = type(e).__name__
                        if "Timeout" in en or "timed out" in str(e).lower():
                            continue
                        print("[agent] rosbridge recv err:", e)
                        break
                    if isinstance(message, bytes):
                        message = message.decode("utf-8", "replace")
                    handle_message(message)
            except Exception as e:
                print("[agent] rosbridge loop err:", e)
            finally:
                with self._ros_lock:
                    if self._ros_ws is ws:
                        self._ros_ws = None
                try:
                    if ws is not None:
                        ws.close()
                except Exception:
                    pass
                print("[agent] rosbridge closed")
            if not self._stop.is_set():
                self._stop.wait(3.0)

    def _ensure_rosbridge_boot(self):
        """冷启自愈：只保 ugv_driver + TCP:9090，不杀 base_node（避免 odom 假死）。"""
        try:
            from stack_local import ensure_driver_and_rosbridge

            ok, msg = ensure_driver_and_rosbridge()
            print("[agent] boot ensure_rb ok=%s msg=%s" % (ok, (msg or "")[:240]))
        except Exception as e:
            print("[agent] boot ensure_rb err: %s" % e)

    def _boot_lidar_nav_async(self):
        """冷启后台：默认拉雷达；有上次 mapDir 时再启 Nav2（平台 presence 也会用 initMapId 补启）。"""
        def _env_on(name, default="1"):
            return str(os.environ.get(name, default) or default).strip().lower() not in (
                "0",
                "false",
                "no",
                "off",
            )

        def _run():
            try:
                time.sleep(2.0)
                from stack_local import execute as stack_execute

                if _env_on("XDZS_BOOT_LIDAR", "1"):
                    ok, msg = stack_execute("lidarStart", {}, sim=self.sim)
                    print(
                        "[agent] boot lidarStart ok=%s msg=%s"
                        % (ok, (msg or "")[:160])
                    )
                else:
                    print("[agent] boot lidar skipped (XDZS_BOOT_LIDAR=0)")

                if not _env_on("XDZS_BOOT_NAV", "1"):
                    print("[agent] boot nav skipped (XDZS_BOOT_NAV=0)")
                    return
                map_dir = ""
                map_id = ""
                map_name = "map.yaml"
                try:
                    from onboard_state import load_state

                    n2 = (load_state() or {}).get("nav2") or {}
                    map_dir = str(n2.get("mapDir") or "").strip()
                    map_id = str(n2.get("mapId") or "").strip()
                except Exception:
                    pass
                env_dir = (os.environ.get("XDZS_BOOT_MAP_DIR") or "").strip()
                if env_dir:
                    map_dir = env_dir
                if not map_dir:
                    print("[agent] boot nav skipped (no mapDir in state/env)")
                    return
                payload = {"mapDir": map_dir, "mapName": map_name}
                if map_id:
                    payload["mapId"] = map_id
                ok, msg = stack_execute("startNav2", payload, sim=self.sim)
                print(
                    "[agent] boot startNav2 ok=%s mapDir=%s msg=%s"
                    % (ok, map_dir[:80], (msg or "")[:160])
                )
            except Exception as e:
                print("[agent] boot lidar/nav err: %s" % e)

        threading.Thread(target=_run, name="boot-lidar-nav", daemon=True).start()

    def run(self):
        self.start_mqtt()
        time.sleep(1.0)
        if self.sim:
            print("[agent] sim mode sn=%s (M1 uplink + M2 cmd log/ack)" % self.sn)
            self.run_sim()
        else:
            # 断电冷启常只有 Agent、无 :9090；先保底盘+rosbridge 再连
            self._ensure_rosbridge_boot()
            self._boot_lidar_nav_async()
            print("[agent] rosbridge mode sn=%s url=%s" % (self.sn, self.rosbridge_url))
            self.run_rosbridge()


def _acquire_instance_lock():
    """单实例：避免多 Agent 同订 cmd/stack 叠启 Nav2。"""
    path = "/tmp/mqtt_agent_instance.lock"
    try:
        import fcntl
    except ImportError:
        return open(path, "w")  # noqa: 非 Linux 仅占位
    fd = open(path, "w")
    try:
        fcntl.flock(fd.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except (IOError, OSError):
        print("[agent] 已有实例在跑（锁 %s），退出" % path, file=sys.stderr)
        fd.close()
        sys.exit(3)
    fd.write(str(os.getpid()) + "\n")
    fd.flush()
    return fd


def _ensure_file_stdio():
    """避免被父进程用管道接住 stdout 后无人读导致 print 堵死整进程。

    现场曾见 fd1→pipe 时日志停在 MQTT connected，建图雷达永不武装。
    """
    log_path = env("MQTT_AGENT_LOG", "/tmp/mqtt_agent.log") or "/tmp/mqtt_agent.log"
    try:
        import stat

        def _is_pipe(fd):
            try:
                return stat.S_ISFIFO(os.fstat(fd).st_mode)
            except Exception:
                return False

        if _is_pipe(1) or _is_pipe(2):
            log_f = open(log_path, "a", buffering=1, encoding="utf-8", errors="replace")
            os.dup2(log_f.fileno(), 1)
            os.dup2(log_f.fileno(), 2)
            # 保持引用，避免被 GC 关掉
            globals()["_agent_stdio_log_f"] = log_f
            print("[agent] stdio rebound to %s (was pipe)" % log_path)
    except Exception as e:
        try:
            sys.stderr.write("[agent] stdio rebind failed: %s\n" % e)
        except Exception:
            pass


def _load_debug_console_mqtt_config():
    """调试台 settings 持久化的 MQTT 配置：文件 > 环境变量 > 内置默认。

    由 debug_console PUT /api/settings/mqtt 写盘（mqtt.json）；Agent 下次启动生效。
    """
    candidates = [
        os.environ.get("DEBUG_CONSOLE_MQTT_CONFIG") or "",
        os.path.join(_AGENT_DIR, os.pardir, "debug_console", "config", "mqtt.json"),
        "/home/ws/services/debug_console/config/mqtt.json",
        "/home/jetson/robot/services/debug_console/config/mqtt.json",
    ]
    key_map = {
        "host": "MQTT_HOST",
        "port": "MQTT_PORT",
        "username": "MQTT_USERNAME",
        "password": "MQTT_PASSWORD",
        "topicPrefix": "MQTT_TOPIC_PREFIX",
        "sn": "ROBOT_SN",
        "hwProfile": "ROBOT_HW_PROFILE",
    }
    for path in candidates:
        if not path:
            continue
        try:
            if not os.path.isfile(path):
                continue
            with open(path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            if not isinstance(cfg, dict):
                continue
            applied = []
            for k, env_k in key_map.items():
                v = cfg.get(k)
                if v in (None, ""):
                    continue
                os.environ[env_k] = str(v)
                applied.append(env_k)
            print("[agent] mqtt config from %s → %s"
                  % (path, ",".join(applied) or "nothing"))
            return
        except Exception as e:
            print("[agent] mqtt config read skip %s: %s" % (path, e))


def main():
    _load_debug_console_mqtt_config()
    p = argparse.ArgumentParser(description="ROS2 机载 MQTT Agent M1+M2")
    p.add_argument("--sn", default=env("ROBOT_SN", "1"), help="robotSn")
    p.add_argument("--host", default=env("MQTT_HOST", "47.115.129.167"))
    p.add_argument("--port", type=int, default=int(env("MQTT_PORT", "1883")))
    p.add_argument("--username", default=env("MQTT_USERNAME", "admin"))
    p.add_argument("--password", default=env("MQTT_PASSWORD", "123456"))
    p.add_argument("--topic-prefix", default=env("MQTT_TOPIC_PREFIX", "xdzs/robot/v1"))
    p.add_argument("--sim", action="store_true", help="无 ROS 模拟上行+下行 ack")
    p.add_argument("--rosbridge", default=env("ROSBRIDGE_URL", "ws://127.0.0.1:9090"))
    p.add_argument("--pose-hz", type=float, default=2.0)
    p.add_argument("--battery-period", type=float, default=2.0)
    p.add_argument("--health-period", type=float, default=5.0,
                   help="telemetry/health 周期秒（供平台 status 免 SSH）")
    p.add_argument("--cameras-period", type=float, default=30.0, help="telemetry/cameras 周期秒")
    p.add_argument("--motion-ttl-ms", type=int, default=int(env("MQTT_MOTION_TTL_MS", "500")))
    args = p.parse_args()
    _ensure_file_stdio()
    # 宿主机/容器常注入不可达 HTTP_PROXY，导致 MinIO 拉图/回传超时；地图与常用 HTTP 一律直连
    for _k in ("HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY", "http_proxy", "https_proxy", "all_proxy"):
        if _k in os.environ:
            print("[agent] unset inherited proxy", _k, "=", os.environ.get(_k))
            os.environ.pop(_k, None)
    os.environ["NO_PROXY"] = "*"
    os.environ["no_proxy"] = "*"
    # 持有至进程结束，防止第二实例
    _instance_lock_fd = _acquire_instance_lock()
    agent = MqttAgent(args)

    def _sig(*_):
        agent.stop()

    signal.signal(signal.SIGINT, _sig)
    try:
        signal.signal(signal.SIGTERM, _sig)
    except Exception:
        pass
    try:
        agent.run()
    finally:
        agent.stop()
        try:
            _instance_lock_fd.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
