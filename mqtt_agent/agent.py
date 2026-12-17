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


NAV_STATUS_TEXT = {
    1: "已接受",
    2: "导航中",
    3: "取消中",
    4: "到达目标",
    5: "已取消",
    6: "导航失败",
}


class MqttAgent(object):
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

    def _gate_control_lease(self, rel_cmd, action, root, payload, request_id):
        """写通道控制租约门禁；返回 False 表示已拒并 ack，调用方勿再执行。"""
        lease = getattr(self, "_control_lease", None)
        if lease is None or not lease.enabled:
            return True
        try:
            from control_lease_local import extract_service_id, is_bypass_action, needs_lease
        except Exception as e:
            print("[agent] control_lease import err:", e)
            return True
        if not needs_lease(rel_cmd, action):
            return True
        sid = extract_service_id(root, payload)
        bypass = is_bypass_action(rel_cmd, action)
        # 急停可夺权；abortCruise 只放行不夺权（防丢失方二次 abort 抢回）
        steal = action == "emergencyStop"
        # 巡航/闭环启动钉住租约，防等待 Action 时空闲 TTL 放权
        pin = action in (
            "startCruise",
            "navigateToPoseAndWait",
            "dockToPose",
            "returnHome",
        ) or (rel_cmd == "cmd/mission" and action in ("start", "phase"))
        allowed, info = lease.ensure(sid, bypass=bypass, pin=pin, steal=steal)
        preempted_from = (info or {}).get("preempted_from") or ""
        kind = (info or {}).get("kind") or ""
        if preempted_from:
            self._on_control_preempted(preempted_from, sid or "", kind)
        if not allowed:
            msg = (info or {}).get("msg") or "control_rejected"
            print("[agent] control reject rel=%s action=%s msg=%s" % (rel_cmd, action, msg))
            self.publish_ack(
                request_id,
                False,
                action or rel_cmd,
                msg,
                extra={"controlRejected": True, "activePeer": (info or {}).get("peer") or ""},
            )
            return False
        if kind in ("granted", "preempted"):
            print(
                "[agent] control %s peer=%s from=%s"
                % (kind, sid, preempted_from or "-")
            )
            self._publish_control_event(
                "control.granted",
                {
                    "serviceId": sid,
                    "kind": kind,
                    "preemptedFrom": preempted_from or "",
                    "ts": int(time.time() * 1000),
                },
            )
        return True

    def _on_control_preempted(self, old_peer, new_peer, kind="preempted"):
        """被挤：中止本机巡航/等待，并通知原持约方。"""
        try:
            self._cruise_abort.set()
            self._cruise_pause.clear()
            self._cruise_continue.set()
            self._nav_wait_abort.set()
            try:
                self._apply_cancel()
                self._apply_cmd_vel(0.0, 0.0)
            except Exception:
                pass
            try:
                from plan_snapshot import mark_terminal

                mark_terminal("aborted", "control_preempted")
            except Exception:
                pass
            try:
                from onboard_state import release_mission

                release_mission()
            except Exception:
                pass
        except Exception as e:
            print("[agent] control preempt halt err:", e)
        self._publish_control_event(
            "control.lost",
            {
                "serviceId": old_peer,
                "takenBy": new_peer or "",
                "reason": kind or "preempted",
                "ts": int(time.time() * 1000),
            },
        )
        try:
            if self._control_lease:
                # 新持约若尚未 pin，任务中止后勿保持旧 pin
                if not new_peer:
                    self._control_lease.set_pinned(False)
        except Exception:
            pass

    def _publish_control_event(self, event, payload):
        """上行 event/control（control.granted / control.lost）。"""
        try:
            body = payload if isinstance(payload, dict) else {}
            snap = self._control_lease.snapshot() if self._control_lease else {}
            body.setdefault("activePeer", snap.get("activePeer") or "")
            body.setdefault("controlSeq", snap.get("controlSeq") or 0)
            self.publish(
                "event/control",
                self.envelope("event", event, body),
                qos=1,
            )
        except Exception as e:
            print("[agent] control event err:", e)

    def _handle_control(self, payload, request_id, root):
        """cmd/control：claimControl / releaseControl / queryControl。"""
        action = (
            str(payload.get("action") or "").strip()
            or str(root.get("event") or "").replace("control.", "").strip()
        )
        try:
            from control_lease_local import extract_service_id
        except Exception as e:
            self.publish_ack(request_id, False, action or "control", str(e))
            return
        lease = self._control_lease
        if lease is None:
            self.publish_ack(request_id, False, action or "control", "lease_unavailable")
            return
        sid = extract_service_id(root, payload)
        if action in ("queryControl", "query", ""):
            snap = lease.snapshot()
            self.publish_ack(request_id, True, "queryControl", "ok", extra=snap)
            return
        if action in ("releaseControl", "release"):
            ok, old = lease.release(sid or None)
            if ok and old:
                self._publish_control_event(
                    "control.released",
                    {"serviceId": old, "by": sid or old, "ts": int(time.time() * 1000)},
                )
            self.publish_ack(
                request_id,
                ok,
                "releaseControl",
                "released" if ok else "not_owner",
                extra=lease.snapshot(),
            )
            return
        if action in ("claimControl", "claim"):
            allowed, info = lease.ensure(sid, bypass=False, pin=False)
            preempted_from = (info or {}).get("preempted_from") or ""
            if preempted_from:
                self._on_control_preempted(preempted_from, sid, (info or {}).get("kind"))
            if allowed and (info or {}).get("kind") in ("granted", "preempted", "renewed"):
                self._publish_control_event(
                    "control.granted",
                    {
                        "serviceId": sid,
                        "kind": (info or {}).get("kind"),
                        "preemptedFrom": preempted_from,
                        "ts": int(time.time() * 1000),
                    },
                )
            self.publish_ack(
                request_id,
                allowed,
                "claimControl",
                (info or {}).get("msg") or ((info or {}).get("kind") or ""),
                extra=lease.snapshot(),
            )
            return
        self.publish_ack(request_id, False, action or "control", "unknown_action")

    def _handle_upgrade(self, payload, request_id, root):
        """导航升级包：只收 URL+sha256；install/rollback/query；进度走 event/upgrade。"""
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("upgrade.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["upgrade"] = int(self._cmd_stats.get("upgrade") or 0) + 1

        # queryVersion 可并发；安装/回滚互斥且与重启互斥
        mutating = action in ("installNav", "rollbackNav")
        if mutating:
            with self._upgrade_lock:
                if self._upgrade_inflight:
                    self.publish_ack(request_id, False, action, "升级进行中，请勿重复下发")
                    return
                with self._restart_lock:
                    if self._restart_pending:
                        self.publish_ack(
                            request_id,
                            False,
                            action,
                            "重启进行中，请稍后再升级",
                        )
                        return
                self._upgrade_inflight = True

        def _emit(stage, msg=""):
            try:
                body = {
                    "action": action,
                    "stage": stage,
                    "msg": (msg or "")[:160],
                    "ts": int(time.time() * 1000),
                }
                try:
                    from upgrade_local import current_version_info
                    body.update(current_version_info())
                except Exception:
                    pass
                self.publish(
                    "event/upgrade",
                    self.envelope("event", "upgrade." + stage, body, request_id=request_id),
                    qos=1,
                )
            except Exception as e:
                print("[agent] upgrade event err:", e)

        def _run():
            restart = False
            try:
                from upgrade_local import execute as upgrade_execute
                from onboard_state import snapshot_for_health

                # 任务忙且未允许：拒装（query/rollback 仍可）
                allow_busy = bool(payload.get("allowBusy"))
                if action == "installNav" and not allow_busy:
                    try:
                        if bool((snapshot_for_health() or {}).get("missionBusy")):
                            self.publish_ack(request_id, False, action, "机载任务执行中，禁止升级")
                            _emit("failed", "missionBusy")
                            return
                    except Exception:
                        pass

                def progress(stage, msg=""):
                    _emit(stage, msg)

                ok, msg = upgrade_execute(action, payload, progress=progress, sim=self.sim)
                print("[agent] upgrade action=%s ok=%s msg=%s" % (action, ok, (msg or "")[:160]))
                self.publish_ack(request_id, ok, action, msg or "")
                if ok and action in ("installNav", "rollbackNav"):
                    # 进度条只展示短文案；完整 JSON 报告走 ack，避免 UI 混入原始 JSON
                    done_hint = "安装成功"
                    try:
                        if msg and str(msg).strip().startswith("{"):
                            import json as _json

                            _rep = _json.loads(msg)
                            _ver = str((_rep or {}).get("version") or "").strip()
                            if _ver:
                                done_hint = "安装成功 " + _ver
                        elif msg:
                            done_hint = str(msg)[:80]
                    except Exception:
                        pass
                    _emit("done", done_hint)
                    restart = bool(payload.get("restartAgent", True))
                    # 立刻刷 health 版本号
                    try:
                        self._publish_health()
                    except Exception:
                        pass
                elif not ok:
                    _emit("failed", (msg or "")[:120])
            except Exception as e:
                print("[agent] upgrade EXC", e)
                self.publish_ack(request_id, False, action or "upgrade", "升级失败，请稍后重试")
                _emit("failed", str(e))
            finally:
                if mutating:
                    with self._upgrade_lock:
                        self._upgrade_inflight = False
            if restart:
                with self._restart_lock:
                    self._restart_pending.add("restartAgent")

                def _die():
                    time.sleep(1.5)
                    print("[agent] upgrade restartAgent → exit for systemd relaunch")
                    os._exit(0)

                threading.Thread(target=_die, name="upgrade-restart", daemon=True).start()

        threading.Thread(target=_run, name="upgrade-" + (action or "noop"), daemon=True).start()

    def _handle_mission(self, payload, request_id, root):
        """任务占位/模式/泊位/速度链：机载权威态，减少平台 Redis 空窗干扰。"""
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("mission.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["mission"] = int(self._cmd_stats.get("mission") or 0) + 1
        try:
            from onboard_state import (
                claim_mission,
                update_mission_phase,
                release_mission,
                try_set_mode,
                set_home,
                set_vel_chain,
                snapshot_for_health,
                load_state,
                MODE_NAV,
                MODE_IDLE,
            )

            ok = True
            msg = ""
            force = bool(payload.get("force"))
            if action in ("start", "claim"):
                ok, res = claim_mission(payload, force=force)
                msg = "" if ok else str(res)
            elif action in ("phase", "updatePhase"):
                ok, res = update_mission_phase(payload.get("phase"), payload)
                msg = "" if ok else str(res)
            elif action in ("finish", "clear", "release"):
                keep = payload.get("keepMode")
                if keep is None:
                    # 正式 Nav2 仍在则保留 NAV，否则 IDLE
                    nav2 = self._pgrep_count("navigation_launch.py") > 0 or \
                           self._pgrep_count("/opt/ros/humble/lib/nav2_") > 0
                    keep = MODE_NAV if nav2 else MODE_IDLE
                ok, res = release_mission(keep_mode=str(keep))
                msg = "" if ok else str(res)
            elif action in ("abort", "stop"):
                ok, res = release_mission(keep_mode=MODE_NAV)
                msg = "" if ok else str(res)
                # 同步零速+取消导航，避免占位清了车还在跑
                try:
                    self._apply_cmd_vel(0.0, 0.0)
                    self._apply_cmd_vel_nav(0.0, 0.0)
                    self._apply_cancel()
                except Exception:
                    pass
            elif action in ("setMode", "mode"):
                ok, res = try_set_mode(payload.get("mode"), allow_from_mission=force)
                msg = "" if ok else str(res)
            elif action in ("setHome", "home"):
                home = payload.get("home") if isinstance(payload.get("home"), dict) else payload
                ok, res = set_home(home)
                msg = "" if ok else str(res)
            elif action in ("setVelChain", "velChain"):
                vel = payload.get("velChain") if isinstance(payload.get("velChain"), dict) else payload
                ok, res = set_vel_chain(vel)
                msg = "" if ok else str(res)
            elif action in ("query", "get", "status"):
                ok, res = True, load_state()
                msg = ""
            else:
                ok, msg = False, "unknown mission action: " + action

            snap = snapshot_for_health()
            # 立刻上行 health，平台启任务可马上看到 busy
            try:
                self._publish_health()
            except Exception:
                pass
            # event/mission 便于台账观测
            try:
                self.publish(
                    "event/mission",
                    self.envelope(
                        "event",
                        "mission." + (action or "noop"),
                        {
                            "ok": bool(ok),
                            "action": action,
                            "msg": msg or "",
                            "mode": snap.get("mode"),
                            "missionBusy": snap.get("missionBusy"),
                            "missionPhase": snap.get("missionPhase"),
                            "runId": snap.get("runId"),
                            "missionId": snap.get("missionId"),
                            "ts": int(time.time() * 1000),
                        },
                    ),
                    qos=1,
                )
            except Exception:
                pass
            ack_msg = msg
            if ok and action in ("query", "get", "status"):
                ack_msg = json.dumps(snap, ensure_ascii=False)
            self.publish_ack(request_id, ok, action or "mission", ack_msg)
            print("[agent] mission action=%s ok=%s busy=%s phase=%s"
                  % (action, ok, snap.get("missionBusy"), snap.get("missionPhase")))
        except Exception as e:
            self.publish_ack(request_id, False, action or "mission", str(e))
            print("[agent] mission err:", e)

    def _handle_stack(self, payload, request_id, root):
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("stack.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["stack"] += 1

        # 建图预览模式：须改 Agent 订阅态，不经 stack_local
        if action in ("getMapPreviewMode", "setMapPreviewMode"):
            def _run_preview():
                try:
                    if action == "getMapPreviewMode":
                        body = self._map_preview_mode_snapshot()
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            json.dumps(body, ensure_ascii=False),
                        )
                        return
                    mode = payload.get("mode")
                    period = payload.get("periodSec")
                    if period is not None:
                        try:
                            self._map_period = max(1.0, min(10.0, float(period)))
                        except Exception:
                            pass
                    max_side = payload.get("maxSide")
                    if max_side is not None:
                        try:
                            self._map_max_side = max(64, min(256, int(max_side)))
                        except Exception:
                            pass
                    ok, msg = self._set_map_preview_mode(mode)
                    self.publish_ack(request_id, bool(ok), action, msg or "")
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_preview, name="stack-" + action, daemon=True
            ).start()
            return

        # 实时雷达上行（与建图 scan 预览共用管道；仅门禁/开关）
        if action in ("getLiveScan", "setLiveScan"):
            def _run_live_scan():
                try:
                    if action == "getLiveScan":
                        body = self._live_scan_snapshot()
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            json.dumps(body, ensure_ascii=False),
                        )
                        return
                    enabled = payload.get("enabled")
                    if enabled is None:
                        enabled = payload.get("live")
                    if enabled is None:
                        enabled = payload.get("liveScan")
                    ok, msg = self._set_live_scan(enabled)
                    self.publish_ack(request_id, bool(ok), action, msg or "")
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_live_scan, name="stack-" + action, daemon=True
            ).start()
            return

        # 近距超声闸参数：热改运行时 + 落盘；不经 stack_local
        if action in ("getProximityParams", "setProximityParams"):
            def _run_prox():
                try:
                    from proximity_local import apply_params, params_snapshot

                    if action == "getProximityParams":
                        body = params_snapshot()
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            json.dumps(body, ensure_ascii=False),
                        )
                        return
                    ok, msg, snap = apply_params(payload or {}, persist=True)
                    self.publish_ack(
                        request_id,
                        bool(ok),
                        action,
                        json.dumps(snap, ensure_ascii=False) if ok else (msg or "set failed"),
                    )
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_prox, name="stack-" + action, daemon=True
            ).start()
            return

        # 语音/音频偏好：经宿主机 :8020（机载权威）
        if action in ("getVoiceAudioParams", "setVoiceAudioParams"):
            def _run_voice_audio():
                try:
                    from tts_play_local import get_voice_audio_params, set_voice_audio_params

                    if action == "getVoiceAudioParams":
                        ok, body = get_voice_audio_params(payload or {})
                        self.publish_ack(
                            request_id,
                            bool(ok),
                            action,
                            json.dumps(body, ensure_ascii=False)
                            if isinstance(body, dict)
                            else str(body or ""),
                        )
                        return
                    ok, body = set_voice_audio_params(payload or {})
                    self.publish_ack(
                        request_id,
                        bool(ok),
                        action,
                        json.dumps(body, ensure_ascii=False)
                        if isinstance(body, dict)
                        else str(body or "set failed"),
                    )
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_voice_audio, name="stack-" + action, daemon=True
            ).start()
            return

        # 3D 车模：只收 URL 自拉落盘；不经 stack_local
        if action in (
            "pushVisualModel",
            "listVisualModels",
            "setActiveVisualModel",
            "removeVisualModel",
        ):
            def _run_visual():
                try:
                    from visual_local import execute as visual_execute

                    ok, msg = visual_execute(action, payload or {}, sim=self.sim)
                    self.publish_ack(
                        request_id, bool(ok), action, (msg or "") if ok else (msg or "visual failed")
                    )
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_visual, name="stack-" + action, daemon=True
            ).start()
            return

        # 运维日志列表：机载权威；不经 stack_local
        if action == "listOpsLog":
            def _run_ops_list():
                try:
                    import ops_log_local

                    limit = 100
                    module = None
                    level = None
                    since_ms = None
                    if isinstance(payload, dict):
                        if payload.get("limit") is not None:
                            try:
                                limit = int(payload.get("limit"))
                            except Exception:
                                pass
                        module = payload.get("module")
                        level = payload.get("level")
                        if payload.get("sinceMs") is not None:
                            try:
                                since_ms = int(payload.get("sinceMs"))
                            except Exception:
                                since_ms = None
                    rows = ops_log_local.list_entries(
                        limit=limit, module=module, level=level, since_ms=since_ms
                    )
                    body = {"items": rows, "count": len(rows)}
                    self.publish_ack(
                        request_id, True, action, json.dumps(body, ensure_ascii=False)
                    )
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_ops_list, name="stack-listOpsLog", daemon=True
            ).start()
            return

        # 调试台无 SSH：经 MQTT 重启 Agent / sensor_hub（不依赖调试参数里的 SSH）
        if action in ("restartAgent", "restartSensorHub"):
            with self._upgrade_lock:
                upgrading = bool(self._upgrade_inflight)
            with self._restart_lock:
                if upgrading:
                    self.publish_ack(request_id, False, action, "升级进行中，请稍后再重启")
                    return
                if action in self._restart_pending:
                    # 重复下发：幂等成功（Agent 已在退出 / hub 已在重启）
                    self.publish_ack(
                        request_id,
                        True,
                        action,
                        "重启已在进行中，请勿重复点击",
                    )
                    return
                if self._restart_pending:
                    self.publish_ack(
                        request_id,
                        False,
                        action,
                        "另一重启进行中，请稍后再试",
                    )
                    return
                self._restart_pending.add(action)

            def _run_restart():
                try:
                    if action == "restartAgent":
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            "Agent 将在约 1.5s 后退出并由 systemd 拉起",
                        )
                        try:
                            self._publish_health()
                        except Exception:
                            pass

                        def _die():
                            time.sleep(1.5)
                            print("[agent] restartAgent → exit for systemd relaunch")
                            os._exit(0)

                        threading.Thread(
                            target=_die, name="restart-agent", daemon=True
                        ).start()
                        return

                    # restartSensorHub：HTTP POST 宿主机 hub，让其自退并由 systemd 拉起
                    ok, msg = self._restart_sensor_hub_http()
                    self.publish_ack(request_id, bool(ok), action, msg or "")
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))
                finally:
                    if action == "restartSensorHub":
                        with self._restart_lock:
                            self._restart_pending.discard(action)

            threading.Thread(
                target=_run_restart, name="stack-" + action, daemon=True
            ).start()
            return

        def _run():
            try:
                from stack_local import execute as stack_execute

                with self._stack_lock:
                    ok, msg = stack_execute(action, payload, sim=self.sim)
                if self.sim:
                    print(
                        "[agent][sim] stack action=%s payload=%s"
                        % (action, json.dumps(payload, ensure_ascii=False)[:200])
                    )
                else:
                    print(
                        "[agent] stack action=%s ok=%s msg=%s"
                        % (action, ok, (msg or "")[:120])
                    )
                # 运维日志：栈写操作带 context（业务端可订 event/ops）
                try:
                    import ops_log_local

                    ops_log_local.note_action(
                        action,
                        ok,
                        msg or "",
                        context={"via": "mqtt", "requestId": request_id or ""},
                        source="mqtt_stack",
                    )
                except Exception:
                    pass
                # 成功也带回 msg（saveMapping 需 JSON dir；start/stop 可带状态串）
                self.publish_ack(
                    request_id, ok, action, (msg or "") if ok else (msg or "stack failed")
                )
                if ok and action == "startMapping":
                    self._begin_mapping_pose_origin()
                elif ok and action in ("stopMapping", "startNav2"):
                    self._end_mapping_pose_origin()
                # 启停结束立刻再发一包 health（starting/stopping 已在落盘时即时上行）
                if action in (
                    "startMapping", "stopMapping", "saveMapping", "startNav2", "stopNav2"
                ):
                    try:
                        self._publish_health()
                    except Exception:
                        pass
                # 启栈后话题才出现：强制重订，避免早期空订导致无 pose/map 上行
                if ok and action in (
                    "ensureChassis",
                    "lidarStart",
                    "lidarRestart",
                    "startNav2",
                    "startMapping",
                    "reviveOdom",
                ):
                    time.sleep(2.0)
                    self._resubscribe_ros_topics(force=True)
                    try:
                        self._publish_health()
                    except Exception:
                        pass
            except Exception as e:
                self.publish_ack(request_id, False, action or "stack", str(e))

        threading.Thread(target=_run, name="stack-" + action, daemon=True).start()

    def _handle_map(self, payload, request_id, root):
        """地图运维：只收 URL，本机拉取落盘（对齐无人机航线取址）。"""
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("map.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["map"] = int(self._cmd_stats.get("map") or 0) + 1

        def _run():
            try:
                from map_local import execute as map_execute

                # 仅串行写盘；网络拉/传不要长时间占锁，否则 push/delete 会被同步拖死
                if action in ("listMaps", "deleteMap"):
                    with self._map_lock:
                        ok, msg = map_execute(action, payload, sim=self.sim)
                else:
                    ok, msg = map_execute(action, payload, sim=self.sim)
                if self.sim:
                    print(
                        "[agent][sim] map action=%s payload=%s"
                        % (action, json.dumps(payload, ensure_ascii=False)[:200])
                    )
                else:
                    print(
                        "[agent] map action=%s ok=%s msg=%s"
                        % (action, ok, (msg or "")[:160])
                    )
                # listMaps 成功时 msg 为 JSON 目录列表，原样回传
                self.publish_ack(request_id, ok, action, msg or "")
            except Exception as e:
                print("[agent] map action=%s EXC %s" % (action, e))
                self.publish_ack(request_id, False, action or "map", "操作失败，请稍后重试")

        threading.Thread(target=_run, name="map-" + (action or "noop"), daemon=True).start()

    def _handle_stream(self, payload, request_id, root):
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("stream.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["stream"] += 1

        def _run():
            try:
                from stream_local import execute as stream_execute

                with self._stream_lock:
                    ok, msg = stream_execute(action, payload, sim=self.sim)
                if self.sim:
                    print(
                        "[agent][sim] stream action=%s payload=%s"
                        % (action, json.dumps(payload, ensure_ascii=False)[:200])
                    )
                else:
                    print(
                        "[agent] stream action=%s ok=%s msg=%s"
                        % (action, ok, (msg or "")[:160])
                    )
                extra = None
                # grabFrame / captureStill：JPEG 进 ack（平台上传 OSS）
                if ok and action in ("grabFrame", "captureStill"):
                    extra = self._grab_ack_extra(msg, payload)
                self.publish_ack(
                    request_id,
                    ok,
                    action,
                    "" if ok else (msg or "stream failed"),
                    extra=extra,
                )
                # 启停后刷新目录（含 available）；grab 不改目录
                if action in ("startPush", "stopPush", "captureStill"):
                    self._publish_cameras(retain=True)
            except Exception as e:
                self.publish_ack(request_id, False, action or "stream", str(e))

        threading.Thread(target=_run, name="stream-" + action, daemon=True).start()

    def _grab_ack_extra(self, msg, payload):
        """从 grab 成功 msg 解析 JPEG：优先 ctl JSON 内 jpegBase64（宿主机经 SSH）。"""
        import base64
        import re

        text = (msg or "").strip()
        # hik ctl 整行 JSON
        if text.startswith("{"):
            try:
                obj = json.loads(text)
                if isinstance(obj, dict):
                    extra = {"path": obj.get("path") or obj.get("out_path") or "/tmp/hik_web.jpg"}
                    # 透出实际输出宽，便于核对是否仍被 ctl/snap 缩到 960
                    for k_src, k_dst in (
                        ("outW", "outW"),
                        ("out_w", "outW"),
                        ("outH", "outH"),
                        ("out_h", "outH"),
                        ("maxW", "maxW"),
                        ("width", "sensorW"),
                        ("height", "sensorH"),
                    ):
                        if obj.get(k_src) is not None and k_dst not in extra:
                            extra[k_dst] = obj.get(k_src)
                    if obj.get("jpegBase64"):
                        extra["jpegBase64"] = obj["jpegBase64"]
                        extra["jpegBytes"] = int(obj.get("jpegBytes") or obj.get("jpg_bytes") or 0)
                        return extra
                    if obj.get("jpegSkip"):
                        extra["jpegSkip"] = obj["jpegSkip"]
            except Exception:
                pass
        path = None
        m = re.search(r"path=([^;\s]+)", text)
        if m:
            path = m.group(1).strip()
        if not path and isinstance(payload, dict):
            path = str(payload.get("outPath") or "").strip() or None
        if not path:
            path = "/tmp/hik_web.jpg"
        extra = {"path": path}
        # 容器可读共享路径时兜底读盘
        try:
            with open(path, "rb") as f:
                raw = f.read()
            if not raw:
                extra["jpegSkip"] = "empty"
                return extra
            if len(raw) > 450 * 1024:
                extra["jpegSkip"] = "too_large:%d" % len(raw)
                return extra
            extra["jpegBase64"] = base64.b64encode(raw).decode("ascii")
            extra["jpegBytes"] = len(raw)
        except Exception as e:
            extra["jpegSkip"] = "read_fail:%s" % e
        return extra

    def _handle_gimbal(self, payload, request_id, root):
        """云台：与 Debug HTTP 同一 gimbal_local（期望态权威 + 尽力实控）。"""
        self._cmd_stats["gimbal"] += 1
        try:
            from gimbal_local import execute as gimbal_execute

            body = dict(payload or {})
            # MQTT 默认 setGimbal；可带 action
            action = str(body.get("action") or "setGimbal").strip()
            ok, msg = gimbal_execute(action, body, sim=bool(self.sim))
            text = ""
            if isinstance(msg, dict):
                if msg.get("hwApplied"):
                    text = "ok"
                elif msg.get("hwError"):
                    text = "desired_ok;hw=" + str(msg.get("hwError"))[:80]
                else:
                    text = str(msg.get("detail") or "ok")
            else:
                text = str(msg or "")
            self.publish_ack(request_id, bool(ok), "gimbal.setAngle", text if ok else (text or "gimbal failed"))
        except Exception as e:
            self.publish_ack(request_id, False, "gimbal.setAngle", str(e))

    def _handle_lift(self, payload, request_id, root):
        """升降：与 Debug HTTP 同一 lift_local.execute。"""
        self._cmd_stats["lift"] = int(self._cmd_stats.get("lift") or 0) + 1
        try:
            from lift_local import execute as lift_execute

            action = str((payload or {}).get("action") or "getLiftStatus").strip()
            ok, msg = lift_execute(action, payload or {})
            detail = ""
            if isinstance(msg, dict):
                detail = json.dumps(msg, ensure_ascii=False)[:400]
            else:
                detail = str(msg or "")[:240]
            self.publish_ack(request_id, bool(ok), "lift." + action, detail)
        except Exception as e:
            self.publish_ack(request_id, False, "lift.error", str(e))

    def _normalize_led_level(self, value, default=0.0):
        """灯亮度 0–255。兼容 on/true/1 开关语义（固件 IO 几乎看不见 1）。"""
        if value is None:
            return float(default)
        if isinstance(value, bool):
            return 255.0 if value else 0.0
        if isinstance(value, str):
            s = value.strip().lower()
            if s in ("1", "true", "on", "yes"):
                return 255.0
            if s in ("0", "false", "off", "no", ""):
                return 0.0
            try:
                value = float(s)
            except Exception:
                return float(default)
        try:
            v = float(value)
        except Exception:
            return float(default)
        # 0~1 开关量（含 1）拉满；>1 按亮度钳制
        if 0.0 < v <= 1.0:
            return 255.0
        if v < 0.0:
            return 0.0
        if v > 255.0:
            return 255.0
        return v

    def _handle_led(self, payload, request_id, root):
        """补光灯：平台 cmd/led → led_local（发 /ugv/led_ctrl + 落盘最后态）。"""
        self._cmd_stats["led"] += 1
        try:
            from led_local import set_led, get_led_state

            src = payload if isinstance(payload, dict) else {}
            if src.get("chassis") is None and src.get("head") is None and root.get("on") is not None:
                src = dict(src)
                src["on"] = root.get("on")
            # getLed：只读落盘态
            act = str(src.get("action") or "").strip()
            if act in ("getLed", "led.get", "get"):
                st = get_led_state()
                self.publish_ack(request_id, True, "led.get", json.dumps(st, ensure_ascii=False))
                return
            ok, data = set_led(src, sim=bool(self.sim))
            if ok and isinstance(data, dict):
                print(
                    "[agent] led set chassis=%.0f head=%.0f"
                    % (float(data.get("chassis") or 0), float(data.get("head") or 0))
                )
                self.publish_ack(request_id, True, "led.set", "")
            else:
                self.publish_ack(request_id, False, "led.set", str(data or "led failed")[:160])
        except Exception as e:
            self.publish_ack(request_id, False, "led.set", str(e))

    def _handle_tts(self, payload, request_id, root):
        """TTS：平台 cmd/tts → 宿主机 :8020（容器经 172.17.0.1 访问）。"""
        self._cmd_stats["tts"] = self._cmd_stats.get("tts", 0) + 1
        text = str(payload.get("text") or "").strip()
        try:
            volume = float(payload.get("volume") if payload.get("volume") is not None else 0.8)
        except Exception:
            volume = 0.8
        if volume < 0:
            volume = 0.0
        # 与调试台/:8020 一致：允许至 2.0（200% 软件放大）
        if volume > 2:
            volume = 2.0
        spk = payload.get("ttsSpeaker")
        if spk is None:
            spk = payload.get("speaker")
        try:
            spk = int(spk) if spk is not None else None
        except Exception:
            spk = None
        if spk is not None and (spk < 0 or spk > 173):
            spk = None
        if not text:
            self.publish_ack(request_id, False, "tts.play", "text required")
            return
        if len(text) > 200:
            text = text[:200]

        def _run():
            try:
                if self.sim:
                    print("[agent][sim] tts text=%s volume=%.2f spk=%s" % (text, volume, spk))
                    self.publish_ack(request_id, True, "tts.play", "")
                    return
                import json as _json
                import urllib.request

                body_obj = {"text": text, "volume": volume}
                if spk is not None:
                    body_obj["ttsSpeaker"] = spk
                    body_obj["speaker"] = spk
                body = _json.dumps(body_obj, ensure_ascii=False).encode("utf-8")
                # 优先本机 :8020（本机容器多为 host 网络）；再试 Docker 网桥网关。
                # 超时必须用标量秒数：机载 Python urllib 不接受 (connect, read) 元组。
                preferred = (os.environ.get("XDZS_TTS_HOST") or "").strip()
                hosts = []
                for h in (preferred, "127.0.0.1", "172.17.0.1"):
                    if h and h not in hosts:
                        hosts.append(h)

                def _health(host, timeout=1.5):
                    try:
                        urllib.request.urlopen(
                            "http://%s:8020/healthz" % host, timeout=float(timeout)
                        )
                        return True
                    except Exception:
                        return False

                last_err = ""
                for host in hosts:
                    if not _health(host):
                        print("[agent] tts health fail %s" % host)
                        last_err = "healthz unreachable"
                        continue
                    url = "http://%s:8020/robot_platform/tts/play" % host
                    try:
                        req = urllib.request.Request(
                            url,
                            data=body,
                            headers={"Content-Type": "application/json; charset=utf-8"},
                            method="POST",
                        )
                        # play 可能等播完才返回；给足时间，勿用 2s 掐断
                        with urllib.request.urlopen(req, timeout=20.0) as resp:
                            raw = resp.read().decode("utf-8", errors="replace")
                        ok = "\"played\":true" in raw or '"played": true' in raw or "played" in raw
                        print("[agent] tts via %s ok=%s %s" % (host, ok, raw[:120]))
                        if ok:
                            self.publish_ack(request_id, True, "tts.play", "")
                            return
                        last_err = raw[:160] or "tts not played"
                    except Exception as e:
                        last_err = str(e)
                        print("[agent] tts try %s failed: %s" % (host, last_err[:120]))
                self.publish_ack(request_id, False, "tts.play", last_err or "tts unreachable")
            except Exception as e:
                self.publish_ack(request_id, False, "tts.play", str(e))

        threading.Thread(target=_run, name="tts-play", daemon=True).start()

    def _publish_cameras(self, retain=False):
        try:
            from stream_local import discover_cameras

            if self.sim:
                catalog = {
                    "cameras": [
                        {
                            "id": "usb_front",
                            "name": "前视 USB(sim)",
                            "sourceType": "v4l2",
                            "device": "/dev/video0",
                            "roles": ["preview", "capture"],
                            "available": True,
                        }
                    ],
                    "defaultCameraId": "usb_front",
                    "ts": int(time.time() * 1000),
                }
            else:
                catalog = discover_cameras(camera_topic=self._camera_topic)
            self.publish(
                "telemetry/cameras",
                self.envelope("telemetry", "cameras.updated", catalog),
                qos=1,
                retain=retain,
            )
        except Exception as e:
            print("[agent] publish cameras failed:", e)

    @staticmethod
    def _sub_id_for_topic(topic):
        """稳定订阅 id：重订前先 unsubscribe 同 id，避免每 15s 叠一份 /map。"""
        return "sub-" + str(topic or "").replace("/", "_").strip("_") or "sub-unknown"

    def _ros_ws_send_raw(self, obj):
        """在已持有或不持有锁的情况下发送；调用方负责并发策略。"""
        with self._ros_lock:
            ws = self._ros_ws
            if ws is None:
                return False
            try:
                ws.send(json.dumps(obj))
                return True
            except Exception as e:
                print("[agent] rosbridge send err:", e)
                return False

    def _unsubscribe_topic(self, topic):
        sid = self._sub_id_for_topic(topic)
        self._ros_ws_send_raw({"op": "unsubscribe", "id": sid, "topic": topic})

    def _subscribe_topic(self, topic, typ="", throttle_rate=None, queue_length=1):
        """订阅话题；固定 id + queue_length=1，避免积压旧帧。"""
        body = {
            "op": "subscribe",
            "id": self._sub_id_for_topic(topic),
            "topic": topic,
            "queue_length": int(queue_length) if queue_length else 1,
        }
        if typ:
            body["type"] = typ
        if throttle_rate is not None and float(throttle_rate) > 0:
            # rosbridge 要求 throttle_rate 为 int（Hz）；传 2.0 会直接拒订 /scan
            body["throttle_rate"] = max(1, int(round(float(throttle_rate))))
        return self._ros_ws_send_raw(body)

    def _map_preview_mode_snapshot(self):
        """建图预览模式快照（供 ack / health）。"""
        return {
            "mode": self._map_preview_mode,
            "periodSec": float(self._map_period or 2.0),
            "maxSide": int(self._map_max_side or 160),
            "scanSub": bool(self._scan_sub_active),
            "mapSub": bool(self._map_sub_active),
            "mappingActive": bool(self._mapping_active),
            "liveScan": bool(self._live_scan),
            "scanUplink": bool(self._want_scan_uplink()),
        }

    def _live_scan_snapshot(self):
        """实时雷达上行快照（与建图 scan 预览共用管道）。"""
        return {
            "liveScan": bool(self._live_scan),
            "scanSub": bool(self._scan_sub_active),
            "scanUplink": bool(self._want_scan_uplink()),
            "mappingActive": bool(self._mapping_active),
            "mapPreviewMode": self._map_preview_mode,
            "periodSec": float(self._scan_period or 0.5),
            "maxBeams": int(self._scan_max_beams or 120),
        }

    def _want_scan_uplink(self):
        """是否应订 /scan 并抽稀上行（建图雷达预览 或 非 grid 时的 liveScan）。"""
        if self._mapping_active and self._map_preview_mode == "scan":
            return True
        if self._live_scan:
            # 建图 grid 预览互斥占用 /map，此时不上行 scan
            if self._mapping_active and self._map_preview_mode == "grid":
                return False
            return True
        return False

    def _set_live_scan(self, enabled):
        """开关非建图时的实时雷达上行；管道仍是 _publish_scan_preview。"""
        if isinstance(enabled, str):
            v = enabled.strip().lower() in ("1", "true", "yes", "on")
        else:
            v = bool(enabled)
        prev = bool(self._live_scan)
        self._live_scan = v
        self._refresh_scan_subscription()
        print("[agent] liveScan %s -> %s uplink=%s" % (prev, v, self._want_scan_uplink()))
        return True, json.dumps(self._live_scan_snapshot(), ensure_ascii=False)

    def _refresh_scan_subscription(self):
        """按 _want_scan_uplink 武装或退订 /scan。"""
        self._set_scan_subscription(self._want_scan_uplink())

    def _set_map_preview_mode(self, mode):
        """运行时切换建图预览：scan|grid；仅影响上行，不改 map_saver 成图。"""
        m = str(mode or "").strip().lower()
        if m in ("radar", "lidar"):
            m = "scan"
        if m in ("map", "occupancy", "occupancygrid"):
            m = "grid"
        if m not in ("scan", "grid"):
            return False, "mode 须为 scan 或 grid"
        prev = self._map_preview_mode
        self._map_preview_mode = m
        self._map_live_preview = m == "grid"
        if self._mapping_active:
            self._apply_mapping_preview_subs()
        else:
            self._refresh_scan_subscription()
        print(
            "[agent] mapPreviewMode %s -> %s period=%.1fs"
            % (prev, m, float(self._map_period or 2.0))
        )
        return True, json.dumps(self._map_preview_mode_snapshot(), ensure_ascii=False)

    def _apply_mapping_preview_subs(self):
        """按当前预览模式武装/退订 /scan 与 /map（互斥，避免 telemetry/map 抢道）。"""
        if not self._mapping_active:
            self._set_map_subscription(False)
            self._refresh_scan_subscription()
            return
        if self._map_preview_mode == "grid":
            self._set_scan_subscription(False)
            self._set_map_subscription(True)
        else:
            self._set_map_subscription(False)
            self._set_scan_subscription(True)

    def _set_map_subscription(self, enabled):
        """建图 OccupancyGrid 预览。仅 mode=grid 且建图会话时订 /map。"""
        want = bool(enabled) and self._map_preview_mode == "grid"
        if not want:
            if self._map_sub_active:
                self._unsubscribe_topic("/map")
                self._map_sub_active = False
                try:
                    while True:
                        self._map_job_q.get_nowait()
                except Exception:
                    pass
                print("[agent] /map unsubscribed (mode=%s)" % self._map_preview_mode)
            return
        # 低频率：period 默认 2s → throttle 约 1Hz；rosbridge 侧再靠队列丢旧
        hz = 1.0 / max(float(self._map_period or 2.0), 1.0)
        thr = max(1, min(2, int(round(hz))))
        self._unsubscribe_topic("/map")
        ok = self._subscribe_topic(
            "/map",
            typ="",
            throttle_rate=thr,
            queue_length=1,
        )
        self._map_sub_active = bool(ok)
        print("[agent] /map subscribe ok=%s throttle=%sHz period=%.1fs" % (
            ok, thr, float(self._map_period or 2.0)
        ))

    def _set_scan_subscription(self, enabled):
        """订精简 /scan 作实时上行（建图雷达预览与 liveScan 共用）。"""
        want = bool(enabled)
        if not want:
            if self._scan_sub_active:
                self._unsubscribe_topic("/scan")
                self._scan_sub_active = False
                print("[agent] /scan unsubscribed")
            return
        hz = 1.0 / max(float(self._scan_period or 0.5), 0.25)
        thr = max(1, min(4, int(round(hz))))
        self._unsubscribe_topic("/scan")
        ok = self._subscribe_topic(
            "/scan",
            typ="",
            throttle_rate=thr,
            queue_length=1,
        )
        self._scan_sub_active = bool(ok)
        print("[agent] /scan subscribe ok=%s throttle=%sHz" % (ok, thr))

    def _restart_sensor_hub_http(self):
        """经 HTTP 让宿主机 sensor_hub 自退并由 systemd 拉起；不依赖 SSH。"""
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
        return False, "无法触达 sensor_hub 重启接口（需 :18765 可达且已支持 /api/admin/restart）：" + (
            last or "unknown"
        )

    def _hw_profile_name(self):
        """当前硬件档案名；缺省 weixue_ugv。委托 health_local（与 Debug HTTP 同源）。"""
        from health_local import hw_profile_name
        return hw_profile_name(agent_dir=_AGENT_DIR)

    def _scan_frame_to_base_yaw(self, frame_id):
        """雷达消息坐标系 → base_link 的 yaw（弧度）。

        预览上行必须先转到车体系：angle=0 表示车头前方。
        禁止把机型安装角丢给前端按档案 if/else。
        """
        fid = str(frame_id or "").strip().lstrip("/")
        if fid in ("base_link", "base_footprint"):
            return 0.0
        hp = str(self._hw_profile_name() or "").strip().lower()
        # 原型机：static TF base_link→laser yaw=0
        if hp == "xdzs_ugv" or hp.startswith("xdzs_"):
            return 0.0
        # 微雪：URDF base_lidar_link yaw=π/2（与 stack_local 静态 TF 一致）
        return math.pi / 2.0

    def _publish_scan_preview(self, msg_data):
        """LaserScan 抽稀后上行 telemetry/scan（建图雷达预览与 liveScan 共用）。

        角度统一旋到 base_link（车头=0），前端只按车体系画，不再按 hwProfile 补角。
        """
        if not self._want_scan_uplink():
            return
        now = time.time()
        if (now - float(self._last_scan_mono or 0.0)) < max(0.2, float(self._scan_period or 0.5)):
            return
        ranges = msg_data.get("ranges")
        if not isinstance(ranges, list) or not ranges:
            return
        try:
            angle_min = float(msg_data.get("angle_min") or 0.0)
            angle_inc = float(msg_data.get("angle_increment") or 0.0)
            range_max = float(msg_data.get("range_max") or 12.0)
        except Exception:
            return
        header = msg_data.get("header") if isinstance(msg_data.get("header"), dict) else {}
        frame_id = header.get("frame_id") or msg_data.get("frame_id") or ""
        yaw_to_base = float(self._scan_frame_to_base_yaw(frame_id))
        # 输出端对齐：angleMin 已是车体系（前方=0，CCW 为正，ROS 惯例）
        angle_min_base = angle_min + yaw_to_base
        n = len(ranges)
        max_beams = max(36, int(self._scan_max_beams or 120))
        step = max(1, int(math.ceil(float(n) / float(max_beams))))
        out = []
        hits = 0
        for i in range(0, n, step):
            try:
                v = float(ranges[i])
            except Exception:
                out.append(0.0)
                continue
            # NaN / inf / 顶格量程（常为无回波）视为无效
            if v != v or v < 0.05 or v >= (range_max * 0.995):
                out.append(0.0)
            else:
                out.append(round(v, 3))
                hits += 1
        payload = {
            "kind": "scan",
            "frame": "base_link",
            "anglesInBase": True,
            "srcFrame": str(frame_id or ""),
            "yawToBase": round(yaw_to_base, 6),
            "angleMin": angle_min_base,
            "angleIncrement": angle_inc * step,
            "rangeMax": range_max,
            "ranges": out,
            "beamCount": len(out),
            "hitCount": hits,
            "srcBeamCount": n,
            "downsampleStep": step,
            "ts": int(now * 1000),
        }
        self._last_scan_mono = now
        # 走 telemetry/map：旧 jar 只转发 map，前端 normalize 认 kind=scan。
        # 同时发 telemetry/scan，供已热更 jar 的 scan.updated 路径。
        env_map = self.envelope("telemetry", "map.updated", payload)
        self.publish("telemetry/map", env_map, qos=0)
        self.publish(
            "telemetry/scan",
            self.envelope("telemetry", "scan.updated", payload),
            qos=0,
        )
        if not self._scan_logged:
            self._scan_logged = True
            print(
                "[agent] scan preview uplink beams=%s hits=%s (src=%s step=%s "
                "frame=%s yawToBase=%.3f anglesInBase=1)"
                % (len(out), hits, n, step, frame_id or "?", yaw_to_base)
            )

    def _resubscribe_ros_topics(self, force=False):
        """向当前 rosbridge 连接重发订阅（话题晚于 Agent 启动时必需）。

        使用稳定 id：先 unsubscribe 再 subscribe，禁止每 15s 叠订（曾导致 /map 洪水、
        预览延迟几十秒、停建图后遥控仍卡几秒）。
        """
        now = time.time()
        if not force and (now - self._ros_resub_mono) < 15.0:
            return
        with self._ros_lock:
            ws = self._ros_ws
            if ws is None:
                return
        try:
            for t, typ in self.ROS_SUBS:
                self._unsubscribe_topic(t)
                self._subscribe_topic(t, typ=typ or "", queue_length=1)
            # 建图：scan / grid 互斥；非建图：liveScan 可订 /scan
            if self._mapping_active:
                self._apply_mapping_preview_subs()
            else:
                self._set_map_subscription(False)
                self._refresh_scan_subscription()
            self._ros_resub_mono = now
            if force:
                print("[agent] resubscribed ros topics (after stack)")
        except Exception as e:
            print("[agent] resubscribe failed:", e)

    def _handle_motion(self, payload, request_id):
        try:
            linear = float(payload.get("linear") or 0.0)
            angular = float(payload.get("angular") or 0.0)
            seq = payload.get("seq")
            if seq is not None:
                try:
                    seq_i = int(seq)
                    if seq_i <= self._motion_seq:
                        return
                    self._motion_seq = seq_i
                except Exception:
                    pass
            ttl = payload.get("ttlMs")
            if ttl is not None:
                try:
                    self.motion_ttl_ms = max(100, int(ttl))
                except Exception:
                    pass
            self._last_motion_mono = time.time()
            self._cmd_stats["motion"] += 1
            # 近距超声闸（阶段 B）：倒车看身后 stop/warn；无传感器放行
            gate_info = None
            try:
                from proximity_local import gate_teleop_cmd

                linear, angular, gate_info = gate_teleop_cmd(linear, angular)
                if gate_info and gate_info.get("gated"):
                    self._cmd_stats["prox_gate"] = int(self._cmd_stats.get("prox_gate") or 0) + 1
                    # 节流：日志 + 事件上行，避免摇杆 10Hz 刷屏
                    act = str(gate_info.get("action") or "")
                    side = str(gate_info.get("side") or "")
                    key = "%s:%s" % (act, side)
                    last = getattr(self, "_last_prox_gate_log", None)
                    now_m = time.time()
                    if last != key or (now_m - float(getattr(self, "_last_prox_gate_mono", 0))) > 1.0:
                        tip = str(gate_info.get("tip") or "")
                        print(
                            "[agent] prox_gate %s side=%s zone=%s mm=%s lin=%.3f tip=%s"
                            % (
                                act,
                                side,
                                gate_info.get("zone"),
                                gate_info.get("mm"),
                                linear,
                                tip[:60],
                            )
                        )
                        try:
                            body = {
                                "action": act,
                                "side": side,
                                "zone": gate_info.get("zone"),
                                "mm": gate_info.get("mm"),
                                "scale": gate_info.get("scale"),
                                "tip": tip,
                                "level": "error" if act == "stop" else "warn",
                                "ts": int(time.time() * 1000),
                            }
                            self.publish(
                                "event/proximity",
                                self.envelope(
                                    "event",
                                    "proximity.alert",
                                    body,
                                    request_id=request_id,
                                ),
                                qos=0,
                            )
                        except Exception as pe:
                            print("[agent] prox event err:", pe)
                        self._last_prox_gate_log = key
                        self._last_prox_gate_mono = now_m
            except Exception as e:
                print("[agent] prox_gate err:", e)
            # Nav2 保持开启（与建图互斥，不因遥控关栈）。smoother/behavior 常直写
            # /cmd_vel，只发 /cmd_vel 会被刷零；非零摇杆时取消进行中 goal，并双写
            # /cmd_vel + /cmd_vel_nav（入口+出口）抢速。
            moving = abs(linear) > 1e-4 or abs(angular) > 1e-4
            if moving:
                try:
                    self._preempt_nav_for_teleop()
                except Exception as e:
                    print("[agent] teleop preempt err:", e)
            ok_out = self._apply_cmd_vel(linear, angular)
            ok_in = self._apply_cmd_vel_nav(linear, angular)
            ok = bool(ok_out or ok_in)
            if self.sim:
                print("[agent][sim] motion linear=%.3f angular=%.3f" % (linear, angular))
            ack_msg = ""
            if not ok:
                ack_msg = "cmd_vel failed"
            elif gate_info and gate_info.get("gated"):
                ack_msg = "prox_%s_%s" % (
                    gate_info.get("action") or "gate",
                    gate_info.get("side") or "?",
                )
            self.publish_ack(request_id, ok, "motion.cmd_vel", ack_msg)
        except Exception as e:
            self.publish_ack(request_id, False, "motion.cmd_vel", str(e))

    def _handle_nav(self, payload, request_id, root):
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("nav.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["nav"] += 1
        try:
            if action == "navigateToPoseAndWait":
                # 机载闭环：ack 在线程结束后再发
                self._start_navigate_and_wait(payload, request_id)
                return
            if action == "startCruise":
                self._start_cruise(payload, request_id)
                return
            if action == "pauseCruise":
                self._cruise_pause.set()
                self._nav_wait_abort.set()
                try:
                    self._apply_cancel()
                    self._apply_cmd_vel(0.0, 0.0)
                except Exception:
                    pass
                self.publish_ack(request_id, True, "pauseCruise", "paused")
                return
            if action == "resumeCruise":
                self._nav_wait_abort.clear()
                self._cruise_pause.clear()
                self.publish_ack(request_id, True, "resumeCruise", "resumed")
                return
            if action == "continueCruise":
                self._cruise_continue.set()
                self.publish_ack(request_id, True, "continueCruise", "continued")
                return
            if action == "abortCruise":
                self._cruise_abort.set()
                self._cruise_pause.clear()
                self._cruise_continue.set()  # 解除 need_action 等待
                self._nav_wait_abort.set()
                try:
                    self._apply_cancel()
                    self._apply_cmd_vel(0.0, 0.0)
                except Exception:
                    pass
                try:
                    from plan_snapshot import mark_terminal
                    mark_terminal("aborted", "abortCruise")
                except Exception:
                    pass
                self.publish_ack(request_id, True, "abortCruise", "aborted")
                return
            if action == "navigateToPose":
                # 兼容：wait=true 走闭环；默认仍火发（控制页点目标）
                wait_flag = payload.get("wait")
                if wait_flag in (True, 1, "1", "true", "TRUE", "yes"):
                    self._start_navigate_and_wait(payload, request_id)
                    return
                ok = self._apply_goal(
                    float(payload.get("x") or 0.0),
                    float(payload.get("y") or 0.0),
                    float(payload.get("theta") or 0.0),
                )
            elif action == "returnHome":
                # 平台手动返航常发 returnHome（仅带 map/home）。贴墙泊位 Nav2 火发易被
                # inflation 挡死；与 dockToPose 同一套直控贴靠（含双写 cmd_vel）。
                self._start_dock_to_pose(payload, request_id)
                return
            elif action == "dockToPose":
                # 机载对接 SM：ack 在线程结束后再发
                self._start_dock_to_pose(payload, request_id)
                return
            elif action == "initialPose":
                ok = self._apply_initial_pose(
                    float(payload.get("x") or 0.0),
                    float(payload.get("y") or 0.0),
                    float(payload.get("theta") or 0.0),
                )
            elif action in ("cancel", "emergencyStop"):
                self._nav_wait_abort.set()
                self._cruise_abort.set()
                self._cruise_continue.set()
                # 内核 ros_prim_local.emergency_stop（与 Debug HTTP 同一实现）：
                # 双路零速 → 取消全目标 → 急停再短时压制（后台线程，不阻塞 MQTT 回调）
                import ros_prim_local

                hold_sched = None
                if action == "emergencyStop":
                    # Spin/backup 常直写 /cmd_vel，须连消并短时压制，否则急停后仍转
                    def hold_sched(sec):
                        threading.Thread(
                            target=self._hold_zero_cmd,
                            args=(sec,),
                            name="estop-zero-hold",
                            daemon=True,
                        ).start()

                if self.sim:
                    ok = True
                else:
                    ok = ros_prim_local.emergency_stop(
                        call_service=self._ros_call_service,
                        zero=self._zero_both,
                        hold=hold_sched,
                        hold_sec=2.5,
                    )
            else:
                ok = False
                self.publish_ack(request_id, False, action or "nav", "unknown action")
                return
            if self.sim:
                print("[agent][sim] nav action=%s payload=%s" % (action, json.dumps(payload, ensure_ascii=False)[:200]))
            fail_msg = ""
            if not ok and action in ("navigateToPose", "returnHome"):
                if self._amcl_quality_level() == "hard":
                    fail_msg = "定位不确定，请重设初始位姿后再导航"
                else:
                    fail_msg = "nav apply failed"
            self.publish_ack(request_id, ok, action, fail_msg)
        except Exception as e:
            self.publish_ack(request_id, False, action or "nav", str(e))

    def _pose_dict(self):
        p = self._last_pose or {}
        try:
            return {
                "x": float(p.get("x") or 0.0),
                "y": float(p.get("y") or 0.0),
                "theta": float(p.get("theta") or 0.0),
            }
        except Exception:
            return None

    def _start_navigate_and_wait(self, payload, request_id):
        """机载单点导航闭环；完成后 ack（平台可长等）。"""
        def _run():
            try:
                from goal_local import navigate_to_pose_and_wait, available
                if not available() or navigate_to_pose_and_wait is None:
                    self.publish_ack(request_id, False, "navigateToPoseAndWait", "goal_exec 未部署")
                    return
                x = float(payload.get("x") if payload.get("x") is not None else 0.0)
                y = float(payload.get("y") if payload.get("y") is not None else 0.0)
                theta = float(payload.get("theta") if payload.get("theta") is not None else 0.0)
                timeout_s = float(
                    payload.get("timeoutSec")
                    if payload.get("timeoutSec") is not None
                    else (float(payload.get("timeoutMs") or 120000) / 1000.0)
                )
                near_tol = float(payload.get("nearTol") if payload.get("nearTol") is not None else 0.30)
                allow_near = payload.get("allowNear")
                if allow_near is None:
                    allow_near = True
                else:
                    allow_near = allow_near not in (False, 0, "0", "false", "FALSE", "no")
                require_yaw = payload.get("requireYaw") in (True, 1, "1", "true", "TRUE", "yes")
                yaw_tol = float(payload.get("yawTol") if payload.get("yawTol") is not None else 0.35)
                # 默认关：到点前持续尝试；仅 payload 显式 true 才早停
                progress_abort = payload.get("progressAbort") in (True, 1, "1", "true", "TRUE", "yes")

                self._nav_wait_abort.clear()

                def get_pose():
                    return self._pose_dict()

                def send_goal(gx, gy, gth):
                    return self._apply_goal(gx, gy, gth)

                def cancel_goal():
                    try:
                        self._apply_cancel()
                    except Exception:
                        pass

                def get_nav_status():
                    return self._last_nav_status

                def progress(stage, msg=""):
                    try:
                        body = {
                            "stage": stage,
                            "msg": (msg or "")[:120],
                            "x": x,
                            "y": y,
                            "theta": theta,
                            "ts": int(time.time() * 1000),
                        }
                        self.publish(
                            "event/nav",
                            self.envelope("event", "nav.goal." + str(stage), body, request_id=request_id),
                            qos=1,
                        )
                    except Exception:
                        pass

                if self.sim:
                    self.publish_ack(request_id, True, "navigateToPoseAndWait", "sim goal ok")
                    return

                ok, msg = navigate_to_pose_and_wait(
                    get_pose,
                    send_goal,
                    cancel_goal,
                    x,
                    y,
                    theta,
                    timeout_s=timeout_s,
                    near_tol=near_tol,
                    allow_near=allow_near,
                    require_yaw=require_yaw,
                    yaw_tol=yaw_tol,
                    progress_abort=progress_abort,
                    get_nav_status=get_nav_status,
                    progress=progress,
                    abort_check=lambda: self._nav_wait_abort.is_set(),
                )
                print("[agent] navigateToPoseAndWait ok=%s msg=%s" % (ok, (msg or "")[:160]))
                self.publish_ack(request_id, ok, "navigateToPoseAndWait", msg or "")
            except Exception as e:
                print("[agent] navigateToPoseAndWait EXC", e)
                self.publish_ack(request_id, False, "navigateToPoseAndWait", "导航失败，请稍后重试")
            finally:
                try:
                    if self._control_lease:
                        self._control_lease.set_pinned(False)
                except Exception:
                    pass

        threading.Thread(target=_run, name="nav-goal-wait", daemon=True).start()

    def _boot_plan_snapshot(self):
        """Agent 重启后处理未完成计划：默认续跑；XDZS_PLAN_AUTO_RESUME=0 则标中断。"""
        try:
            time.sleep(8.0)  # 等 MQTT/rosbridge 就绪
            from plan_snapshot import (
                load_plan,
                is_active,
                to_resume_payload,
                mark_terminal,
                update_progress,
            )
            plan = load_plan()
            if not is_active(plan):
                return
            auto = str(os.environ.get("XDZS_PLAN_AUTO_RESUME", "1") or "1").strip().lower() in (
                "1", "true", "yes", "on"
            )
            idx = int(plan.get("index") if plan.get("index") is not None else 0)
            run_id = str(plan.get("runId") or "")
            print("[agent] plan snapshot active status=%s index=%s runId=%s autoResume=%s" % (
                plan.get("status"), idx, run_id, auto))
            if not auto:
                mark_terminal("interrupted", "agent restart; auto-resume off")
                body = {
                    "kind": "interrupted",
                    "index": idx,
                    "msg": "计划中断：Agent 重启且未开启自动续跑",
                    "runId": run_id,
                    "missionId": str(plan.get("missionId") or ""),
                    "ts": int(time.time() * 1000),
                }
                try:
                    self.publish(
                        "event/nav",
                        self.envelope("event", "nav.cruise.interrupted", body),
                        qos=1,
                    )
                except Exception:
                    pass
                try:
                    from onboard_state import release_mission, MODE_NAV
                    release_mission(keep_mode=MODE_NAV)
                except Exception:
                    pass
                try:
                    self._publish_health()
                except Exception:
                    pass
                return
            payload = to_resume_payload(plan)
            if not payload:
                mark_terminal("interrupted", "bad snapshot")
                return
            update_progress(status="resuming", detail="agent restart resume")
            rid = "resume-%s" % int(time.time() * 1000)
            body = {
                "kind": "resumed",
                "index": int(payload.get("startIndex") or 0),
                "msg": "Agent 重启后续跑计划",
                "runId": run_id,
                "missionId": str(plan.get("missionId") or ""),
                "ts": int(time.time() * 1000),
            }
            try:
                self.publish(
                    "event/nav",
                    self.envelope("event", "nav.cruise.resumed", body, request_id=rid),
                    qos=1,
                )
            except Exception:
                pass
            self._start_cruise(payload, rid)
        except Exception as e:
            print("[agent] plan boot skip:", e)

    def _start_cruise(self, payload, request_id):
        """整段任务 SM：航点 + 可选末尾 dock；need_action 等 continue 或超时跳过。"""
        def _run():
            try:
                from cruise_local import run_cruise, available
                if not available() or run_cruise is None:
                    self.publish_ack(request_id, False, "startCruise", "cruise_exec 未部署")
                    return
                wps = payload.get("waypoints") or []
                if not isinstance(wps, list) or not wps:
                    self.publish_ack(request_id, False, "startCruise", "waypoints 为空")
                    return
                timeout_s = float(
                    payload.get("timeoutSecPerWp")
                    if payload.get("timeoutSecPerWp") is not None
                    else (float(payload.get("timeoutMsPerWp") or 1_800_000) / 1000.0)
                )
                near_tol = float(payload.get("nearTol") if payload.get("nearTol") is not None else 0.30)
                auto_return = payload.get("autoReturnHome") in (True, 1, "1", "true", "TRUE", "yes")
                home = payload.get("home") if isinstance(payload.get("home"), dict) else None
                if home is None:
                    # 回退机载落盘泊位（平台曾 setHome）
                    try:
                        from onboard_state import load_state
                        st = load_state() or {}
                        h = st.get("home") if isinstance(st, dict) else None
                        if isinstance(h, dict) and (h.get("x") is not None or h.get("y") is not None):
                            home = h
                    except Exception:
                        home = None
                dock_tol = float(payload.get("dockTol") if payload.get("dockTol") is not None else 0.05)
                # 对齐普维 ang_err≈2°
                yaw_tol = float(payload.get("yawTol") if payload.get("yawTol") is not None else 0.035)
                # 平台掉线时到点动作不永久卡死（默认 120s 跳过）
                action_wait_s = float(
                    payload.get("actionWaitTimeoutSec")
                    if payload.get("actionWaitTimeoutSec") is not None
                    else (float(payload.get("actionWaitTimeoutMs") or 120_000) / 1000.0)
                )
                try:
                    start_index = int(payload.get("startIndex") or 0)
                except Exception:
                    start_index = 0
                if start_index < 0:
                    start_index = 0
                resume = payload.get("resumeFromSnapshot") in (True, 1, "1", "true", "TRUE", "yes")

                with self._cruise_lock:
                    if self._cruise_active:
                        self.publish_ack(request_id, False, "startCruise", "巡航已在进行")
                        return
                    self._cruise_active = True
                self._cruise_abort.clear()
                self._cruise_pause.clear()
                self._cruise_continue.clear()
                self._nav_wait_abort.clear()

                # 边缘计划快照：完整计划 + 游标（重启可续）
                try:
                    from plan_snapshot import build_plan_from_payload, save_plan, update_progress
                    if resume:
                        update_progress(
                            index=start_index, status="running",
                            detail="resumed", request_id=request_id,
                        )
                    else:
                        plan = build_plan_from_payload(payload, request_id=request_id)
                        plan["index"] = start_index
                        plan["status"] = "running"
                        save_plan(plan)
                except Exception as e:
                    print("[agent] plan snapshot save skip:", e)

                def get_pose():
                    p = self._pose_dict()
                    try:
                        from path_trace import append_pose

                        append_pose(p)
                    except Exception:
                        pass
                    return p

                def send_goal(gx, gy, gth):
                    return self._apply_goal(gx, gy, gth)

                def cancel_goal():
                    try:
                        self._apply_cancel()
                    except Exception:
                        pass

                def get_nav_status():
                    return self._last_nav_status

                try:
                    from path_trace import begin as path_trace_begin

                    if not resume:
                        path_trace_begin()
                except Exception as e:
                    print("[agent] path_trace begin skip:", e)

                def on_event(kind, index, wp, msg):
                    # navigating 仅更新快照游标，不上行（避免刷屏）
                    if kind == "navigating":
                        try:
                            from plan_snapshot import update_progress
                            update_progress(index=index, status="running", detail="navigating")
                        except Exception:
                            pass
                        return
                    body = {
                        "kind": kind,
                        "index": int(index) if index is not None else -1,
                        "msg": (msg or "")[:160],
                        "ts": int(time.time() * 1000),
                    }
                    if isinstance(wp, dict):
                        body["x"] = wp.get("x")
                        body["y"] = wp.get("y")
                        body["theta"] = wp.get("theta")
                        body["name"] = wp.get("name")
                        body["waitAction"] = bool(wp.get("waitAction"))
                    try:
                        self.publish(
                            "event/nav",
                            self.envelope("event", "nav.cruise." + str(kind), body, request_id=request_id),
                            qos=1,
                        )
                    except Exception:
                        pass
                    # 快照游标
                    try:
                        from plan_snapshot import update_progress, mark_terminal
                        if kind == "arrived":
                            update_progress(index=index, status="running", detail="arrived")
                        elif kind == "need_action":
                            update_progress(index=index, status="need_action", detail="wait action")
                        elif kind == "paused":
                            update_progress(index=index, status="paused", detail="paused")
                        elif kind == "returning":
                            update_progress(index=index, status="returning", detail="dock")
                        elif kind == "done":
                            mark_terminal("done", msg or "ok")
                        elif kind == "failed":
                            mark_terminal("failed", msg or "failed")
                        elif kind == "action_skipped":
                            update_progress(index=index, status="running", detail="action_skipped")
                    except Exception:
                        pass
                    # 权威态：返航中更新 phase；整段结束后自行释 busy（Java 挂了也能清占位）
                    try:
                        from onboard_state import update_mission_phase, release_mission, MODE_NAV
                        if kind == "returning":
                            update_mission_phase("returning")
                        elif kind in ("done", "failed"):
                            release_mission(keep_mode=MODE_NAV)
                    except Exception:
                        pass

                def wait_continue(index):
                    self._cruise_continue.clear()
                    deadline = time.time() + max(5.0, action_wait_s)
                    while not self._cruise_abort.is_set():
                        if self._cruise_continue.wait(0.2):
                            self._cruise_continue.clear()
                            return True
                        if self._cruise_pause.is_set():
                            time.sleep(0.2)
                            continue
                        if time.time() >= deadline:
                            on_event("action_skipped", index, wps[index] if index < len(wps) else None,
                                     "action wait timeout")
                            print("[agent] startCruise action_skipped index=%s after %.0fs" % (
                                index, action_wait_s))
                            return True
                    return False

                def dock_fn(home_pose):
                    from dock_local import dock_to_pose, available as dock_ok
                    if not dock_ok() or dock_to_pose is None:
                        return False, "dock_exec 未部署"
                    hx = float(home_pose.get("x") if home_pose.get("x") is not None else 0.0)
                    hy = float(home_pose.get("y") if home_pose.get("y") is not None else 0.0)
                    hth = float(home_pose.get("theta") if home_pose.get("theta") is not None else 0.0)

                    def cmd_vel(lin, ang):
                        # 与遥控一致：双写出口+入口，避免 smoother/behavior 刷零导致贴靠蠕不动
                        self._apply_dock_cmd_vel(float(lin), float(ang))

                    # 有来时轨迹则先倒序回走近泊位，失败仍直控 dock
                    try:
                        from path_return import follow_reverse_trace
                        from path_trace import end as path_trace_end

                        path_trace_end(keep=True)
                        attempted, tok, tmsg = follow_reverse_trace(
                            get_pose,
                            send_goal,
                            cancel_goal,
                            get_nav_status,
                            home_pose,
                            abort_check=lambda: self._cruise_abort.is_set(),
                            near_tol=max(0.30, float(near_tol)),
                        )
                        print(
                            "[agent] path_return attempted=%s ok=%s msg=%s"
                            % (attempted, tok, (tmsg or "")[:120])
                        )
                    except Exception as e:
                        print("[agent] path_return skip:", e)

                    def prox_snapshot():
                        try:
                            from proximity_local import fetch_proximity, get_params

                            prox = fetch_proximity(force=False) or {}
                            cfg = get_params() or {}
                            if isinstance(prox, dict) and cfg.get("stopMm") is not None:
                                prox = dict(prox)
                                prox["stopMm"] = cfg.get("stopMm")
                            return prox
                        except Exception:
                            return None

                    # prefer_direct：贴桩直控；assist_nav_m=0 避免膨胀原点 Nav2 空转
                    dok, dmsg = dock_to_pose(
                        get_pose,
                        send_goal,
                        cancel_goal,
                        cmd_vel,
                        hx,
                        hy,
                        hth,
                        dock_tol=dock_tol,
                        yaw_tol=yaw_tol,
                        prefer_direct=True,
                        assist_nav_m=0.0,
                        prox_snapshot=prox_snapshot,
                        abort_check=lambda: self._cruise_abort.is_set(),
                    )
                    if dok:
                        try:
                            from path_trace import clear as path_trace_clear

                            path_trace_clear("dock_ok")
                        except Exception:
                            pass
                    return dok, dmsg

                if self.sim:
                    if auto_return and home:
                        on_event("returning", len(wps) - 1, home, "sim")
                    on_event("done", len(wps) - 1, wps[-1], "sim")
                    self.publish_ack(request_id, True, "startCruise", "sim cruise ok")
                    return

                ok, msg = run_cruise(
                    wps,
                    get_pose,
                    send_goal,
                    cancel_goal,
                    get_nav_status,
                    on_event,
                    wait_continue,
                    timeout_s_per_wp=timeout_s,
                    near_tol=near_tol,
                    abort_check=lambda: self._cruise_abort.is_set(),
                    pause_check=lambda: self._cruise_pause.is_set(),
                    auto_return=auto_return,
                    home=home,
                    dock_fn=dock_fn if (auto_return and home) else None,
                    start_index=start_index,
                )
                print("[agent] startCruise ok=%s msg=%s autoReturn=%s startIndex=%s" % (
                    ok, (msg or "")[:160], auto_return and bool(home), start_index))
                # 异常退出未走 emit 时补终态
                try:
                    from plan_snapshot import is_active, mark_terminal
                    if is_active():
                        mark_terminal("done" if ok else "failed", msg or "")
                except Exception:
                    pass
                self.publish_ack(request_id, ok, "startCruise", msg or "")
            except Exception as e:
                print("[agent] startCruise EXC", e)
                try:
                    from plan_snapshot import mark_terminal
                    mark_terminal("failed", str(e)[:160])
                except Exception:
                    pass
                self.publish_ack(request_id, False, "startCruise", "巡航失败，请稍后重试")
            finally:
                with self._cruise_lock:
                    self._cruise_active = False
                try:
                    if self._control_lease:
                        self._control_lease.set_pinned(False)
                except Exception:
                    pass

        threading.Thread(target=_run, name="cruise-sm", daemon=True).start()

    def _start_dock_to_pose(self, payload, request_id):
        """机载闭环对接；完成后 ack（平台可长等）。"""
        def _run():
            try:
                from dock_local import dock_to_pose, available
                if not available() or dock_to_pose is None:
                    self.publish_ack(request_id, False, "dockToPose", "dock_exec 未部署")
                    return
                x = float(payload.get("x") if payload.get("x") is not None else 0.0)
                y = float(payload.get("y") if payload.get("y") is not None else 0.0)
                theta = float(payload.get("theta") if payload.get("theta") is not None else 0.0)
                dock_tol = float(payload.get("dockTol") if payload.get("dockTol") is not None else 0.05)
                yaw_tol = float(payload.get("yawTol") if payload.get("yawTol") is not None else 0.035)
                coarse_timeout = float(
                    payload.get("coarseTimeoutSec") if payload.get("coarseTimeoutSec") is not None else 180.0
                )
                fine_timeout = float(
                    payload.get("fineTimeoutSec") if payload.get("fineTimeoutSec") is not None else 90.0
                )

                def get_pose():
                    p = self._last_pose or {}
                    if not self._amcl_pose_mono or (time.time() - self._amcl_pose_mono) > 8.0:
                        # 无新鲜 AMCL 时仍返回最近 pose，由执行器超时
                        pass
                    try:
                        return {
                            "x": float(p.get("x") or 0.0),
                            "y": float(p.get("y") or 0.0),
                            "theta": float(p.get("theta") or 0.0),
                        }
                    except Exception:
                        return None

                def send_goal(gx, gy, gth):
                    return self._apply_goal(gx, gy, gth)

                def cancel_goal():
                    # 对接路径：Cancel 后勿长期压制，fine 还要发 cmd_vel
                    try:
                        self._apply_cancel()
                    except Exception:
                        pass

                def cmd_vel(lin, ang):
                    # 与遥控一致：双写出口+入口，避免 smoother/behavior 刷零导致贴靠蠕不动
                    self._apply_dock_cmd_vel(float(lin), float(ang))

                def prox_snapshot():
                    try:
                        from proximity_local import fetch_proximity, get_params

                        prox = fetch_proximity(force=False) or {}
                        cfg = get_params() or {}
                        if isinstance(prox, dict) and cfg.get("stopMm") is not None:
                            prox = dict(prox)
                            prox["stopMm"] = cfg.get("stopMm")
                        return prox
                    except Exception:
                        return None

                def progress(stage, msg=""):
                    try:
                        body = {
                            "stage": stage,
                            "msg": (msg or "")[:120],
                            "x": x,
                            "y": y,
                            "theta": theta,
                            "ts": int(time.time() * 1000),
                        }
                        # 对照观测：不对对接硬刹，只透出后方超声
                        try:
                            prox = prox_snapshot() or {}
                            if isinstance(prox, dict) and prox.get("present"):
                                body["rearMm"] = prox.get("minRearMm")
                                body["zoneRear"] = prox.get("zoneRear")
                                body["stopMm"] = prox.get("stopMm")
                        except Exception:
                            pass
                        self.publish(
                            "event/nav",
                            self.envelope("event", "nav.dock." + str(stage), body, request_id=request_id),
                            qos=1,
                        )
                    except Exception:
                        pass

                if self.sim:
                    self.publish_ack(request_id, True, "dockToPose", "sim dock ok")
                    return

                self._nav_wait_abort.clear()
                # 直控贴靠前先拆 Nav2 残留 goal，避免 behavior 持续占 /cmd_vel
                try:
                    self._apply_cancel(zero=True)
                except Exception:
                    pass
                # 手动返航：若有巡航来时轨迹，先倒序回走再对接
                use_trace = payload.get("usePathTrace") not in (False, 0, "0", "false", "FALSE", "no")
                if use_trace:
                    try:
                        from path_return import follow_reverse_trace

                        home = {"x": x, "y": y, "theta": theta}
                        attempted, tok, tmsg = follow_reverse_trace(
                            get_pose,
                            send_goal,
                            cancel_goal,
                            lambda: self._last_nav_status,
                            home,
                            abort_check=lambda: self._nav_wait_abort.is_set(),
                            progress=lambda stage, m="": progress("trace_" + str(stage), m),
                        )
                        print(
                            "[agent] dock path_return attempted=%s ok=%s msg=%s"
                            % (attempted, tok, (tmsg or "")[:120])
                        )
                    except Exception as e:
                        print("[agent] dock path_return skip:", e)

                # assist_nav 可由 payload 覆盖；默认 0=纯直控（贴桩/膨胀原点）
                assist_nav_m = 0.0
                if payload.get("assistNavM") is not None:
                    try:
                        assist_nav_m = float(payload.get("assistNavM"))
                    except Exception:
                        assist_nav_m = 0.0

                # prefer_direct：直控贴目标（无视膨胀）；超声只观测/禁退，不硬刹
                ok, msg = dock_to_pose(
                    get_pose,
                    send_goal,
                    cancel_goal,
                    cmd_vel,
                    x,
                    y,
                    theta,
                    dock_tol=dock_tol,
                    yaw_tol=yaw_tol,
                    coarse_timeout_s=coarse_timeout,
                    fine_timeout_s=fine_timeout,
                    prefer_direct=True,
                    assist_nav_m=assist_nav_m,
                    prox_snapshot=prox_snapshot,
                    progress=progress,
                    abort_check=lambda: self._nav_wait_abort.is_set(),
                )
                if ok:
                    try:
                        from path_trace import clear as path_trace_clear

                        path_trace_clear("dockToPose_ok")
                    except Exception:
                        pass
                print("[agent] dockToPose ok=%s msg=%s" % (ok, (msg or "")[:160]))
                self.publish_ack(request_id, ok, "dockToPose", msg or "")
            except Exception as e:
                print("[agent] dockToPose EXC", e)
                self.publish_ack(request_id, False, "dockToPose", "对接失败，请稍后重试")
            finally:
                try:
                    if self._control_lease:
                        self._control_lease.set_pinned(False)
                except Exception:
                    pass

        threading.Thread(target=_run, name="dock-to-pose", daemon=True).start()

    def _apply_cmd_vel(self, linear, angular):
        if self.sim:
            return True
        return self._ros_publish(
            "/cmd_vel",
            "geometry_msgs/Twist",
            {
                "linear": {"x": float(linear), "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": float(angular)},
            },
            adv_key="cmd_vel",
        )

    def _apply_cmd_vel_nav(self, linear, angular):
        """给 velocity_smoother 入口清零，避免只压 /cmd_vel 时 smoothed 仍吐角速度。"""
        if self.sim:
            return True
        return self._ros_publish(
            "/cmd_vel_nav",
            "geometry_msgs/Twist",
            {
                "linear": {"x": float(linear), "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": float(angular)},
            },
            adv_key="cmd_vel_nav",
        )

    def _apply_dock_cmd_vel(self, linear, angular):
        """对接直控速度：双写 /cmd_vel + /cmd_vel_nav，并节流抢占 Nav2。

        仅写 /cmd_vel 时 velocity_smoother/behavior 会持续刷零，表现为贴靠平面卡在
        十余厘米、朝向已齐却超时（现场：直控贴靠超时 平面0.16m/朝向0.0°）。
        """
        moving = abs(float(linear)) > 1e-4 or abs(float(angular)) > 1e-4
        if moving:
            try:
                self._preempt_nav_for_teleop()
            except Exception:
                pass
        ok_out = self._apply_cmd_vel(float(linear), float(angular))
        ok_in = self._apply_cmd_vel_nav(float(linear), float(angular))
        return bool(ok_out or ok_in)

    def _hold_zero_cmd(self, seconds):
        """短时连发零速（内核 ros_prim_local.hold_zero，与 Debug HTTP 同一实现）。"""
        import ros_prim_local
        ros_prim_local.hold_zero(self._zero_both, seconds)

    def _zero_both(self):
        """双路零速：/cmd_vel + /cmd_vel_nav（急停/取消共用注入）。"""
        self._apply_cmd_vel(0.0, 0.0)
        self._apply_cmd_vel_nav(0.0, 0.0)

    def _amcl_cov_xy(self):
        """最近 /amcl_pose 的 cov_xx / cov_yy；未知返回 (None, None)。"""
        return self._amcl_cov_x, self._amcl_cov_y

    def _amcl_quality_level(self):
        """返回 ok / soft / hard / unknown。"""
        cx, cy = self._amcl_cov_xy()
        if cx is None or cy is None:
            return "unknown"
        # 位姿过旧（>8s）视作未知，避免用过期协方差误拒
        if self._amcl_pose_mono and (time.time() - self._amcl_pose_mono) > 8.0:
            return "unknown"
        m = max(float(cx), float(cy))
        if m >= self._amcl_hard_cov:
            return "hard"
        if m >= self._amcl_soft_cov:
            return "soft"
        return "ok"

    def _clear_local_costmap(self):
        """堵死/定位飘时清局部代价图（对齐普维 blocked_map_clear）。"""
        now = time.time()
        if now - self._last_clear_local_mono < 8.0:
            return False
        self._last_clear_local_mono = now
        ok = self._ros_call_service(
            "/local_costmap/clear_entirely_local_costmap",
            "nav2_msgs/srv/ClearEntireCostmap",
            {},
        )
        print("[agent] clear_entirely_local_costmap ok=%s" % ok)
        return ok

    def _apply_goal(self, x, y, theta):
        if self.sim:
            return True
        level = self._amcl_quality_level()
        if level == "hard":
            cx, cy = self._amcl_cov_xy()
            msg = "定位不确定(cov≈%.2f/%.2f)，请在控制页重设初始位姿后再导航" % (
                float(cx or 0),
                float(cy or 0),
            )
            print("[agent] reject goal:", msg)
            self._publish_nav_event(6, msg)
            return False
        if level == "soft":
            self._clear_local_costmap()
            print("[agent] amcl soft cov, cleared local costmap then goal")
        # 消息形状与 Debug HTTP 共用（ros_prim_local.goal_pose_msg）
        import ros_prim_local
        topic, msg_type, msg = ros_prim_local.goal_pose_msg(x, y, theta)
        ok = self._ros_publish(topic, msg_type, msg, adv_key="goal_pose")
        if ok:
            # 粗到 Cancel 后 status_list 常残留 SUCCEEDED；新 goal 须先见执行态才认到达
            self._nav_await_executing = True
            self._last_nav_status = -1
        return ok

    def _apply_initial_pose(self, x, y, theta):
        if self.sim:
            return True
        # 消息/协方差与 Debug HTTP 共用（ros_prim_local.initialpose_msg）
        import ros_prim_local
        topic, msg_type, msg = ros_prim_local.initialpose_msg(x, y, theta)
        return self._ros_publish(topic, msg_type, msg, adv_key="initialpose")

    def _preempt_nav_for_teleop(self):
        """遥控抢速：取消进行中 Nav2 goal，不关栈、不先清零（随后由 motion 双写速度）。"""
        now = time.time()
        last = float(getattr(self, "_last_teleop_preempt_mono", 0.0) or 0.0)
        if now - last < 0.8:
            return
        self._last_teleop_preempt_mono = now
        self._apply_cancel(zero=False)

    def _apply_cancel(self, zero=True):
        """取消 Nav2 全部相关目标：navigate + follow_path + spin/backup 等。

        cancel 清单与顺序在 ros_prim_local（与 Debug HTTP 同一实现）。
        zero=True（默认）再双路零速；遥控抢速传 zero=False，避免刚 cancel 就把摇杆速度抹掉。
        """
        if self.sim:
            return True
        import ros_prim_local
        ros_prim_local.cancel_nav_goals(
            self._ros_call_service,
            zero=(self._zero_both if zero else None),
            on_error=lambda svc, e: self.log.warning("cancel %s failed: %s", svc, e),
        )
        return True

    def _publish_nav_event(self, status_code, status_text=None):
        code = int(status_code)
        text = status_text or NAV_STATUS_TEXT.get(code, "未知")
        navigating = code in (1, 2)
        reached = code == 4
        failed = code == 6
        payload = {
            "statusCode": code,
            "status": code,
            "statusText": text,
            "navigating": navigating,
            "reached": reached,
            "failed": failed,
            "ts": int(time.time() * 1000),
        }
        self.publish(
            "event/nav",
            self.envelope("event", "nav.status", payload),
            qos=1,
        )
        self._last_nav_status = code
        self._nav_status_mono = time.time()

    def _on_nav_status_msg(self, msg_data):
        """解析 GoalStatusArray，取最新一条上行 event/nav。"""
        status_list = msg_data.get("status_list") or []
        if not status_list:
            return
        latest = status_list[-1] if isinstance(status_list, list) else None
        if not isinstance(latest, dict):
            return
        try:
            code = int(latest.get("status"))
        except Exception:
            return
        # 新 goal 后：先见到 1/2 才允许再上报 4，避免旧 SUCCEEDED 造成平台假到达
        if self._nav_await_executing:
            if code in (1, 2):
                self._nav_await_executing = False
            elif code == 4:
                print("[agent] ignore stale nav SUCCEEDED (await executing after new goal)")
                return
        # 节流：同状态至少间隔 0.3s；终态立即发
        now = time.time()
        if code == self._last_nav_status and code not in (4, 5, 6) and (now - self._nav_status_mono) < 0.3:
            return
        # 导航失败：清一次局部代价图，便于下一航点/重试（堵死恢复）
        if code == 6 and self._last_nav_status != 6:
            try:
                self._clear_local_costmap()
            except Exception as e:
                print("[agent] clear local on nav fail:", e)
        self._publish_nav_event(code)

    def _enqueue_map_preview(self, msg_data):
        """把 /map 丢给后台线程；队列满则丢旧保新，recv 线程尽快回到遥控。"""
        if not self._mapping_active:
            return
        now = time.time()
        if (now - self._last_map_mono) < max(0.5, self._map_period):
            return
        try:
            self._map_job_q.put_nowait(msg_data)
        except queue.Full:
            try:
                self._map_job_q.get_nowait()
            except Exception:
                pass
            try:
                self._map_job_q.put_nowait(msg_data)
            except Exception:
                pass
            self._map_drop_count = int(self._map_drop_count) + 1
            if self._map_drop_count in (1, 5, 20) or self._map_drop_count % 50 == 0:
                print("[agent] map preview drop old jobs count=%s" % self._map_drop_count)

    def _map_preview_worker(self):
        """后台下采样 OccupancyGrid，避免堵 rosbridge recv/cmd_vel。"""
        while not self._stop.is_set():
            try:
                msg_data = self._map_job_q.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._publish_map_preview(msg_data)
            except Exception as e:
                print("[agent] map preview worker err:", e)

    def _publish_map_preview(self, msg_data):
        """OccupancyGrid 下采样后上行 telemetry/map（建图预览）。"""
        now = time.time()
        if (now - self._last_map_mono) < max(0.5, self._map_period):
            return
        info = msg_data.get("info") or {}
        data = msg_data.get("data")
        header = msg_data.get("header") or {}
        stamp = header.get("stamp") or {}
        try:
            stamp_sec = int(stamp.get("sec") or 0)
            stamp_nsec = int(stamp.get("nanosec") or stamp.get("nsec") or 0)
        except Exception:
            stamp_sec, stamp_nsec = 0, 0
        map_stamp = (stamp_sec, stamp_nsec)
        # 机载 /map 卡在首扫时 stamp 不变：勿反复上行，否则页面「更新时间」一直跳、图却不动
        if self._last_map_stamp is not None and map_stamp == self._last_map_stamp and map_stamp != (0, 0):
            return
        try:
            src_w = int(info.get("width") or 0)
            src_h = int(info.get("height") or 0)
            resolution = float(info.get("resolution") or 0.05)
        except Exception:
            return
        if src_w <= 0 or src_h <= 0 or not isinstance(data, list) or not data:
            return
        max_side = max(64, int(self._map_max_side or 256))
        step = 1
        if src_w > max_side or src_h > max_side:
            step = int(math.ceil(max(float(src_w) / max_side, float(src_h) / max_side)))
            step = max(1, step)
        out_w = max(1, src_w // step)
        out_h = max(1, src_h // step)
        out_res = resolution * step
        out = []
        # 按行抽样，控制 MQTT 体积
        for y in range(out_h):
            src_y = min(src_h - 1, y * step)
            row_base = src_y * src_w
            for x in range(out_w):
                src_x = min(src_w - 1, x * step)
                idx = row_base + src_x
                if 0 <= idx < len(data):
                    try:
                        out.append(int(data[idx]))
                    except Exception:
                        out.append(-1)
                else:
                    out.append(-1)
        origin = ((info.get("origin") or {}).get("position")) or {}
        try:
            ox = float(origin.get("x") or 0.0)
            oy = float(origin.get("y") or 0.0)
        except Exception:
            ox, oy = 0.0, 0.0
        # 优先用 OccupancyGrid 时间戳，避免「位姿在动、图未变」时本地 now 假装在更新
        if stamp_sec > 0:
            ts_ms = int(stamp_sec * 1000 + stamp_nsec / 1e6)
        else:
            ts_ms = int(now * 1000)
        payload = {
            "kind": "grid",
            "width": out_w,
            "height": out_h,
            # 预览图分辨率（已含下采样 step）；机载真分辨率见 fullResolution
            "resolution": out_res,
            "data": out,
            "fullWidth": src_w,
            "fullHeight": src_h,
            "fullResolution": resolution,
            "downsampleStep": step,
            "downsampled": step > 1,
            "origin": {"x": ox, "y": oy},
            "mapStamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
            "ts": ts_ms,
        }
        self._last_map_mono = now
        self._last_map_stamp = map_stamp
        self.publish(
            "telemetry/map",
            self.envelope("telemetry", "map.updated", payload),
            qos=0,
        )
        if not self._map_logged:
            self._map_logged = True
            print(
                "[agent] map preview uplink %sx%s (src %sx%s step=%s)"
                % (out_w, out_h, src_w, src_h, step)
            )

    def _ros_call_service(self, service, srv_type, args):
        return self._ros_send(
            {
                "op": "call_service",
                "id": "srv-%s" % uuid.uuid4().hex[:8],
                "service": service,
                "type": srv_type,
                "args": args or {},
            }
        )

    def _ros_send(self, obj):
        with self._ros_lock:
            ws = self._ros_ws
            if ws is None:
                return False
            try:
                ws.send(json.dumps(obj))
                return True
            except Exception as e:
                print("[agent] rosbridge send err:", e)
                return False

    def _ros_advertise(self, topic, msg_type, adv_key):
        if self._adv.get(adv_key):
            return True
        ok = self._ros_send(
            {
                "op": "advertise",
                "id": "adv-%s-%s" % (adv_key, uuid.uuid4().hex[:8]),
                "topic": topic,
                "type": msg_type,
            }
        )
        if ok:
            self._adv[adv_key] = True
        return ok

    def _ros_publish(self, topic, msg_type, msg, adv_key):
        if not self._ros_advertise(topic, msg_type, adv_key):
            return False
        return self._ros_send(
            {
                "op": "publish",
                "id": "pub-%s" % uuid.uuid4().hex[:8],
                "topic": topic,
                "msg": msg,
                "type": msg_type,
            }
        )

    def _motion_watchdog(self):
        """断流零速：超过 motion_ttl_ms 无新 motion 则发 0。"""
        while not self._stop.is_set():
            ttl = max(0.1, self.motion_ttl_ms / 1000.0)
            self._stop.wait(min(0.2, ttl / 2.0))
            if self._last_motion_mono <= 0:
                continue
            if (time.time() - self._last_motion_mono) * 1000.0 >= self.motion_ttl_ms:
                self._last_motion_mono = 0.0
                self._apply_cmd_vel(0.0, 0.0)
                if self.sim:
                    print("[agent][sim] motion TTL zero")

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

    @staticmethod
    def _pgrep_count(pattern):
        """pgrep -af 命中行数；实现委托 health_local（与 Debug HTTP 共用）。"""
        from health_local import pgrep_count
        return pgrep_count(pattern)

    def _mapping_proc_count(self):
        """建图进程数；实现委托 health_local（与 Debug HTTP 共用）。"""
        from health_local import mapping_proc_count
        return mapping_proc_count()

    def _halt_after_explore_stop(self):
        """探索自停后取消 Nav2 目标并零速；15s 内最多一次，避免 health 环刷 Cancel。"""
        now = time.time()
        last = float(getattr(self, "_last_explore_halt_ts", 0) or 0)
        if now - last < 15.0:
            return
        self._last_explore_halt_ts = now
        try:
            self._apply_cancel()
            self._apply_cmd_vel(0.0, 0.0)
            self.log.info("explore stopped → cancel Nav2 + zero cmd_vel")
        except Exception as e:
            self.log.warning("explore halt failed: %s", e)

    def _note_odom_msg(self, msg_data, x, y, theta, now):
        """记录 /odom 新鲜度；检测 header stamp 冻住（进程活着但积分假死）。"""
        self._last_odom_mono = float(now)
        self._last_odom_pose = (float(x), float(y), float(theta))
        hdr = (msg_data.get("header") or {}).get("stamp") or {}
        try:
            sec = int(hdr.get("sec") or 0)
            nsec = int(hdr.get("nanosec") or hdr.get("nsec") or 0)
        except Exception:
            sec, nsec = 0, 0
        cur = (sec, nsec)
        if self._last_odom_hdr == cur and cur != (0, 0):
            if self._odom_same_hdr_since <= 0:
                self._odom_same_hdr_since = float(now)
        else:
            self._last_odom_hdr = cur
            self._odom_same_hdr_since = 0.0

    def _odom_age_ms(self):
        last = float(self._last_odom_mono or 0.0)
        if last <= 0:
            return -1
        return int(max(0.0, (time.time() - last) * 1000.0))

    def _odom_is_live(self, max_age_sec=3.0, max_same_hdr_sec=4.0):
        """有近期消息且 header stamp 未长时间冻住。"""
        age = self._odom_age_ms()
        if age < 0 or age > int(max_age_sec * 1000):
            return False
        same_since = float(self._odom_same_hdr_since or 0.0)
        if same_since > 0 and (time.time() - same_since) >= float(max_same_hdr_sec):
            return False
        return True

    def _base_node_alive(self):
        """机载 base_node 进程是否在（不依赖 rosbridge 是否收到 /odom）。"""
        return self._pgrep_count("/ugv_base_node/lib/ugv_base_node/base_node") > 0 or (
            self._pgrep_count("ugv_base_node/base_node") > 0
        )

    def _revive_odom_local(self, reason):
        """本地热启 base_node；60s 冷却，避免抖振。

        rosbridge 间歇退订会造成「假 stale」；若 base_node 仍在，先只重订话题，
        禁止无脑 kill（否则平台 ensureOdomHealthy 采样 stamp2 空 → 导航起不来）。
        """
        now = time.time()
        if now - float(self._last_odom_revive_mono or 0.0) < 60.0:
            return False
        self._last_odom_revive_mono = now
        base_alive = self._base_node_alive()
        # 进程活着：优先重订 rosbridge，避免误杀
        if base_alive and str(reason).startswith(("stale", "never")):
            try:
                self._resubscribe_ros_topics(force=True)
                print("[agent] odom soft-resub reason=%s (base_node alive)" % reason)
            except Exception as e:
                print("[agent] odom soft-resub err:", e)
            self._stop.wait(2.5)
            if self._odom_is_live():
                try:
                    import ops_log_local

                    ops_log_local.note_action(
                        "reviveOdomSoftResub",
                        True,
                        "base_node alive → resub only",
                        context={
                            "reason": str(reason)[:120],
                            "baseNodeAlive": True,
                            "mode": "soft_resub",
                            "odomAgeMs": self._odom_age_ms(),
                        },
                        source="odom_watchdog",
                    )
                except Exception:
                    pass
                return True
            # 仍无消息才硬热启（本轮已占冷却，不会 5s 连环）
        try:
            from stack_local import revive_odom

            ok, msg = revive_odom()
            self._odom_revive_count = int(self._odom_revive_count) + 1
            print("[agent] odom revive reason=%s ok=%s msg=%s" % (reason, ok, msg))
            try:
                import ops_log_local

                ops_log_local.note_action(
                    "reviveOdom",
                    bool(ok),
                    msg or "",
                    context={
                        "reason": str(reason)[:120],
                        "baseNodeAlive": bool(base_alive),
                        "mode": "hard_revive",
                        "odomAgeMs": self._odom_age_ms(),
                        "odomReviveCount": int(self._odom_revive_count),
                    },
                    source="odom_watchdog",
                )
            except Exception:
                pass
            # 给新进程 + rosbridge 发现时间；勿清成 0 以免 reason=never 每分钟连环杀
            self._last_odom_mono = time.time()
            self._last_odom_hdr = None
            self._odom_same_hdr_since = 0.0
            self._odom_boot_revive_done = True
            return bool(ok)
        except Exception as e:
            print("[agent] odom revive err:", e)
            try:
                import ops_log_local

                ops_log_local.note_action(
                    "reviveOdom",
                    False,
                    str(e),
                    context={"reason": str(reason)[:120], "mode": "hard_revive"},
                    source="odom_watchdog",
                )
            except Exception:
                pass
            return False

    def _odom_watchdog_loop(self):
        """/odom 停更、stamp 冻住、或启动后从未收到 → 自动 reviveOdom；并尽量保证 madgwick。

        旧逻辑要求先收到过一帧才 revive；Publisher=0 时 _last_odom_mono 恒 0，永远不自愈，
        探索会卡在 Waiting for costmap、车不动。
        「never」只在开机后尝试一次；之后仅按 stale/冻 stamp 处理，避免 rosbridge
        周期性退订把 never 条件反复点燃。
        """
        # 启动后稍等 rosbridge 订阅
        self._stop.wait(12.0)
        madgwick_tick = 0
        boot_mono = time.time()
        self._odom_boot_revive_done = False
        while not self._stop.is_set():
            try:
                # 每轮都裁双开；0 个时补启。双 madgwick 会让 /imu/data 姿态静止疯转 → AMCL 飘
                madgwick_tick += 1
                if madgwick_tick == 1 or madgwick_tick % 3 == 0:
                    try:
                        from stack_local import ensure_madgwick

                        ok, msg = ensure_madgwick()
                        if madgwick_tick == 1 or (msg and "culled" in str(msg)):
                            print("[agent] ensureMadgwick ok=%s msg=%s" % (ok, msg))
                    except Exception as e:
                        print("[agent] ensureMadgwick err:", e)
                live = self._odom_is_live()
                never = (
                    (not self._odom_boot_revive_done)
                    and self._last_odom_mono <= 0
                    and (time.time() - boot_mono) >= 20.0
                )
                if never:
                    self._odom_boot_revive_done = True
                    self._revive_odom_local("never")
                elif not live:
                    age = self._odom_age_ms()
                    self._revive_odom_local("stale ageMs=%s" % age)
            except Exception as e:
                print("[agent] odom watchdog err:", e)
            self._stop.wait(5.0)

    def build_health_snapshot(self):
        """机载轻量健康快照（仅 ps/pgrep/文件，禁止 ros2 topic info）。

        合成逻辑在 health_local（与 Debug HTTP 同一实现）；本方法只负责：
        ① explore 自停对账副作用（pkill 僵死进程 + 零速，需 ROS 执行器）
        ② 组装 Agent 运行时 ctx 传入共享内核。
        """
        from health_local import build_health, explore_state, nav2_proc_count

        nav2_n = nav2_proc_count()
        explore, explore_stale = explore_state(nav2_count=nav2_n)
        # 探索自停对账：僵死 explore 由 Agent 本地清掉 + 取消目标零速（15s 冷却在 halt 内）
        if explore_stale:
            if explore > 0:
                try:
                    subprocess.call(
                        ["bash", "-lc",
                         "pkill -9 -f 'explore_lite/explore' 2>/dev/null || true; "
                         "pkill -9 -f explore_node 2>/dev/null || true"],
                        timeout=5,
                    )
                except Exception:
                    pass
                explore = 0
            # 保留临时 Nav2，但必须取消目标+零速，否则车会继续开到撞墙
            self._halt_after_explore_stop()
        with self._ros_lock:
            session_local = self._ros_ws is not None
        ctx = {
            "sim": bool(self.sim),
            "session_local": bool(session_local),
            # 仅 Agent 侧允许对账写 onboard_state；Debug HTTP 只读
            "reconcile_status": True,
            "source": "agent-pgrep",
            "nav2_count": int(nav2_n),
            "explore_count": int(explore),
            "explore_stale": bool(explore_stale),
            "last_battery": self._last_battery,
            "last_imu": self._last_imu,
            "last_imu_mono": self._last_imu_mono,
            "imu_fresh_s": self._imu_fresh_s,
            "map_preview_mode": self._map_preview_mode,
            "map_period": self._map_period,
            "live_scan": self._live_scan,
            "scan_uplink": self._want_scan_uplink(),
            "odom_revive_count": self._odom_revive_count,
            "odom_age_ms": self._odom_age_ms(),
            "odom_is_live": self._odom_is_live(),
            "amcl_quality": self._amcl_quality_level(),
            "amcl_cov_x": self._amcl_cov_x,
            "amcl_cov_y": self._amcl_cov_y,
        }
        health = build_health(ctx)
        try:
            if self._control_lease:
                health.update(self._control_lease.snapshot_for_health())
        except Exception:
            pass
        return health

    def _on_mapping_status_changed(self, status, label, detail):
        """建图权威态落盘后立即上行。"""
        try:
            print("[agent] mappingStatus -> %s (%s) %s" % (status, label, (detail or "")[:80]))
            body = {
                "mappingStatus": status,
                "mappingStatusLabel": label,
                "mappingDetail": (detail or "")[:160],
                "mappingRunning": status in ("running", "starting", "stopping", "saving"),
                "ts": int(time.time() * 1000),
            }
            self.publish(
                "telemetry/mapping",
                self.envelope("telemetry", "mapping.status", body),
                qos=1,
            )
            health = self.build_health_snapshot()
            health["mappingStatus"] = status
            health["mappingStatusLabel"] = label
            health["mappingDetail"] = (detail or "")[:160]
            health["mappingRunning"] = status in ("running", "starting", "stopping", "saving")
            self.publish(
                "telemetry/health",
                self.envelope("telemetry", "health.updated", health),
                qos=1,
            )
        except Exception as e:
            print("[agent] mapping status publish err:", e)

    def _on_nav2_status_changed(self, status, label, detail):
        """onboard_state.set_nav2_status 落盘后立即上行，平台/前端不必等周期 health。"""
        try:
            print("[agent] nav2Status -> %s (%s) %s" % (status, label, (detail or "")[:80]))
            body = {
                "nav2Status": status,
                "nav2StatusLabel": label,
                "nav2Detail": (detail or "")[:160],
                "nav2Running": status in ("running", "starting", "stopping"),
                "ts": int(time.time() * 1000),
            }
            # 先发轻量包：不经 build_health 对账，保证 starting/stopping 原样到达平台
            self.publish(
                "telemetry/nav2",
                self.envelope("telemetry", "nav2.status", body),
                qos=1,
            )
            # 再发完整 health，但用刚写入的权威态覆盖（防对账抖一下）
            health = self.build_health_snapshot()
            health["nav2Status"] = status
            health["nav2StatusLabel"] = label
            health["nav2Detail"] = (detail or "")[:160]
            health["nav2Running"] = status in ("running", "starting", "stopping")
            health["nav2"] = health["nav2Running"]
            self.publish(
                "telemetry/health",
                self.envelope("telemetry", "health.updated", health),
                qos=1,
            )
        except Exception as e:
            print("[agent] nav2 status uplink err:", e)

    @staticmethod
    def _quat_to_rpy_deg(ori):
        """sensor_msgs/Imu orientation → roll/pitch/yaw 度。"""
        if not isinstance(ori, dict):
            return None
        try:
            x = float(ori.get("x") or 0.0)
            y = float(ori.get("y") or 0.0)
            z = float(ori.get("z") or 0.0)
            w = float(ori.get("w") if ori.get("w") is not None else 1.0)
        except Exception:
            return None
        sinr = 2.0 * (w * x + y * z)
        cosr = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)
        siny = 2.0 * (w * z + x * y)
        cosy = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny, cosy)
        return {
            "roll": round(roll * 180.0 / math.pi, 2),
            "pitch": round(pitch * 180.0 / math.pi, 2),
            "yaw": round(yaw * 180.0 / math.pi, 2),
        }

    def _on_imu_msg(self, msg_data, now=None):
        """真 IMU 帧 → telemetry/imu（有设备才发；限频）。"""
        now = now if now is not None else time.time()
        ori = None
        if isinstance(msg_data, dict):
            ori = msg_data.get("orientation")
            # 偶发带 header 的嵌套
            if ori is None and isinstance(msg_data.get("imu"), dict):
                ori = msg_data["imu"].get("orientation")
        rpy = self._quat_to_rpy_deg(ori)
        if not rpy:
            return
        self._last_imu_mono = now
        payload = {
            "present": True,
            "source": "ig2",
            "topic": "/imu/ig2/data",
            "roll": rpy["roll"],
            "pitch": rpy["pitch"],
            "yaw": rpy["yaw"],
            "orientation": {
                "x": float(ori.get("x") or 0.0),
                "y": float(ori.get("y") or 0.0),
                "z": float(ori.get("z") or 0.0),
                "w": float(ori.get("w") if ori.get("w") is not None else 1.0),
            },
            "ts": int(now * 1000),
        }
        gyr = msg_data.get("angular_velocity") if isinstance(msg_data, dict) else None
        acc = msg_data.get("linear_acceleration") if isinstance(msg_data, dict) else None
        if isinstance(gyr, dict):
            payload["gyro"] = {
                "x": float(gyr.get("x") or 0.0),
                "y": float(gyr.get("y") or 0.0),
                "z": float(gyr.get("z") or 0.0),
            }
        if isinstance(acc, dict):
            payload["accel"] = {
                "x": float(acc.get("x") or 0.0),
                "y": float(acc.get("y") or 0.0),
                "z": float(acc.get("z") or 0.0),
            }
        self._last_imu = payload
        period = 1.0 / max(self._imu_hz, 0.1)
        if (now - self._last_imu_pub_mono) < period:
            return
        self._last_imu_pub_mono = now
        try:
            self.publish(
                "telemetry/imu",
                self.envelope("telemetry", "imu.updated", payload),
                qos=0,
            )
        except Exception as e:
            print("[agent] imu publish err:", e)

    def _publish_ops_event(self, entry):
        """机载运维日志单条上行 → event/ops（平台转 WS ops.appended）。"""
        try:
            body = entry if isinstance(entry, dict) else {"raw": str(entry)}
            self.publish(
                "event/ops",
                self.envelope("event", "ops.appended", body),
                qos=1,
            )
        except Exception as e:
            print("[agent] ops publish err:", e)

    def _publish_health(self):
        try:
            health = self.build_health_snapshot()
            try:
                import ops_log_local

                ops_log_local.observe_health(health)
            except Exception:
                pass
            self.publish(
                "telemetry/health",
                self.envelope("telemetry", "health.updated", health),
                qos=1,
            )
        except Exception as e:
            print("[agent] health publish err:", e)

    def _sync_mapping_live_from_process(self):
        """平台常走 SSH 启建图，未必发 MQTT startMapping。

        以 gmapping / async_slam_toolbox 进程为准武装雷达预览，否则会一直「等待雷达数据」。
        """
        mapping_proc = self._mapping_proc_count()
        want = mapping_proc > 0
        # rosbridge 未连上时不武装：否则 /scan 订失败且 health 线程空转刷日志
        if want and not self._mapping_active:
            if self._ros_ws is None:
                return
            print("[agent] detect mapping proc → arm scan live preview")
            self._begin_mapping_pose_origin()
        elif (not want) and self._mapping_active:
            # 仅当非 MQTT stack 路径武装时，随进程消失收口；
            # 若刚 MQTT stop 已 _end，这里 want=False 且 active=False，无操作。
            print("[agent] mapping proc gone → disarm scan live preview")
            self._end_mapping_pose_origin()
        elif want and self._mapping_active:
            # 已武装但订阅丢了（rosbridge 重连）→ 按模式补订
            need_scan = self._map_preview_mode == "scan" and not self._scan_sub_active
            need_map = self._map_preview_mode == "grid" and not self._map_sub_active
            if need_scan or need_map:
                self._apply_mapping_preview_subs()
        elif (not want) and self._want_scan_uplink() and not self._scan_sub_active:
            # 非建图 liveScan：rosbridge 重连后补订 /scan
            if self._ros_ws is not None:
                self._refresh_scan_subscription()

    def _health_loop(self):
        """周期上报 health；首包尽快发出，避免平台仍走 SSH。"""
        self._stop.wait(1.0)
        while not self._stop.is_set():
            try:
                self._sync_mapping_live_from_process()
            except Exception as e:
                print("[agent] mapping live sync err:", e)
            self._publish_health()
            self._stop.wait(max(2.0, float(self.health_period or 10.0)))

    def _begin_mapping_pose_origin(self):
        """建图启动：下一帧 odom 锁存为相对显示原点。

        不推假 (0,0,0)。落图优先 /robot_pose（map）；无则短时回退绝对 odom。
        相对量走 relX/relY（状态栏从 0 起）。
        """
        self._mapping_active = True
        self._mapping_pose_origin = None
        self._mapping_rel = (0.0, 0.0, 0.0)
        self._last_mapping_map_pose_mono = 0.0
        self._scan_logged = False
        self._map_logged = False
        self._apply_mapping_preview_subs()
        print(
            "[agent] mapping armed previewMode=%s (scan|grid toggle; full map on save)"
            % self._map_preview_mode
        )

    def _end_mapping_pose_origin(self):
        self._mapping_active = False
        self._mapping_pose_origin = None
        self._mapping_rel = (0.0, 0.0, 0.0)
        self._last_mapping_map_pose_mono = 0.0
        self._set_map_subscription(False)
        # 停建图后若 liveScan 开着，继续共用同一 /scan 上行
        self._refresh_scan_subscription()

    def _relative_mapping_odom(self, x, y, theta):
        """建图位姿相对启动原点；首帧锁存后返回 (0,0,Δθ≈0)。

        Δθ 用 atan2 归一到 (-π,π]，避免跨 ±π 跳变。
        近似静止（位移<2cm 且 |Δθ|<8°）时强制显示 0，避免开局轮式/IMU 噪声像「没动却有偏角」。
        """
        if self._mapping_pose_origin is None:
            self._mapping_pose_origin = (float(x), float(y), float(theta))
            print(
                "[agent] mapping pose origin locked x=%.3f y=%.3f th=%.3f"
                % (x, y, theta)
            )
            return 0.0, 0.0, 0.0
        ox, oy, ot = self._mapping_pose_origin
        dx = float(x) - ox
        dy = float(y) - oy
        # 航向差归一化，勿直接相减
        dth = math.atan2(math.sin(float(theta) - ot), math.cos(float(theta) - ot))
        # 死区过大时指针几乎不转；3° 够压开局噪声
        if (dx * dx + dy * dy) < (0.02 * 0.02) and abs(dth) < math.radians(3.0):
            return 0.0, 0.0, 0.0
        return dx, dy, dth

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
        "/home/ws/debug_console/config/mqtt.json",
        "/home/jetson/robot/debug_console/config/mqtt.json",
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
