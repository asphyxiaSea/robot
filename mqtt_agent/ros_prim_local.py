#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS 原语内核（取消 / 零速 / 急停）—— MQTT Agent 与 Debug HTTP 共用。

设计：注入式——调用方提供 call_service / zero 发送器；本模块持有**唯一**的
      Nav2 cancel 服务清单、消息形状与压制时序。禁止在 debug 侧复制第二份。
对齐：MQTT `emergencyStop` ≡ HTTP `POST /api/action/emergencyStop`（迁移文档 §2.4）。
"""
from __future__ import print_function

import json
import math
import os
import time
import uuid

# 顺序：先拆高层 navigate，再拆 controller/behavior，避免 Spin 残留
CANCEL_SERVICES = (
    "/navigate_to_pose/_action/cancel_goal",
    "/navigate_through_poses/_action/cancel_goal",
    "/follow_path/_action/cancel_goal",
    "/spin/_action/cancel_goal",
    "/backup/_action/cancel_goal",
    "/drive_on_heading/_action/cancel_goal",
    "/wait/_action/cancel_goal",
)

ZERO_TWIST = {
    "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
    "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
}


def cancel_goal_args():
    """action_msgs/srv/CancelGoal 通配参数（取消全部目标）。"""
    return {
        "goal_info": {
            "goal_id": {"uuid": [0] * 16},
            "stamp": {"sec": 0, "nanosec": 0},
        }
    }


def cancel_nav_goals(call_service, zero=None, on_error=None):
    """取消 Nav2 全部相关目标；zero() 可选，由调用方注入双路零速。

    call_service(service, srv_type, args) -> bool；on_error(svc, exc) 供记日志。
    """
    args = cancel_goal_args()
    for svc in CANCEL_SERVICES:
        try:
            call_service(svc, "action_msgs/srv/CancelGoal", args)
        except Exception as e:
            if on_error:
                try:
                    on_error(svc, e)
                except Exception:
                    pass
    if zero:
        zero()
    return True


def hold_zero(zero, seconds, interval=0.05):
    """短时连发零速，盖过 behavior_server Spin / smoother 残留。"""
    deadline = time.time() + max(0.2, float(seconds or 0))
    while time.time() < deadline:
        zero()
        time.sleep(max(0.01, float(interval)))


def emergency_stop(call_service, zero, hold=None, hold_sec=2.5):
    """急停/取消内核（与 MQTT emergencyStop 同一实现）。

    流程：双路零速 → 取消全目标（内部再零速一次）→ 可选调度短时压制。
    hold(sec)：调用方调度压制（Agent 起线程；HTTP 可阻塞或起线程）；None=不压制。
    """
    zero()
    cancel_nav_goals(call_service, zero=zero)
    if hold:
        hold(float(hold_sec))
    return True


def quat_from_yaw(yaw):
    """yaw → 四元数（与 Agent 同式）。"""
    half = float(yaw) * 0.5
    return {"x": 0.0, "y": 0.0, "z": math.sin(half), "w": math.cos(half)}


def goal_pose_msg(x, y, theta):
    """Nav2 点移目标 /goal_pose 消息（与 Agent _apply_goal 同一形状）。"""
    return (
        "/goal_pose",
        "geometry_msgs/PoseStamped",
        {
            "header": {"frame_id": "map", "stamp": {"sec": 0, "nanosec": 0}},
            "pose": {
                "position": {"x": float(x), "y": float(y), "z": 0.0},
                "orientation": quat_from_yaw(theta),
            },
        },
    )


def initialpose_msg(x, y, theta):
    """AMCL 初始位姿 /initialpose 消息（协方差与平台 buildCovariance 对齐）。

    全 0 协方差时 AMCL 常忽略/难收敛，故固定 cov。
    """
    cov = [0.0] * 36
    cov[0] = 0.25
    cov[7] = 0.25
    cov[35] = 0.068
    return (
        "/initialpose",
        "geometry_msgs/PoseWithCovarianceStamped",
        {
            "header": {"frame_id": "map", "stamp": {"sec": 0, "nanosec": 0}},
            "pose": {
                "pose": {
                    "position": {"x": float(x), "y": float(y), "z": 0.0},
                    "orientation": quat_from_yaw(theta),
                },
                "covariance": cov,
            },
        },
    )


def _ros_with(client_fn):
    """client_fn(RosbridgeClient) → 结果；连不上返回 (False, error_dict)。"""
    try:
        client = RosbridgeClient()
    except Exception as e:
        return False, {
            "ok": False,
            "error": "rosbridge_unreachable",
            "msg": str(e)[:160],
            "hint": "本机 rosbridge :9090 未就绪（或缺 websocket-client）",
        }
    try:
        return True, client_fn(client)
    except Exception as e:
        return False, {"ok": False, "error": str(e)[:200]}
    finally:
        client.close()


def read_scan(timeout=2.0):
    """一次性读 /scan（只订阅不启栈；无数据返回降级提示）。"""
    import json as _json

    deadline = time.time() + max(0.5, float(timeout))
    box = {}

    def _go(cli):
        sid = "scan-%s" % uuid.uuid4().hex[:8]
        cli._ws.send(_json.dumps({
            "op": "subscribe", "id": sid, "topic": "/scan",
            "type": "sensor_msgs/LaserScan",
        }))
        cli._ws.settimeout(max(0.5, float(timeout)))
        while time.time() < deadline:
            try:
                raw = cli._ws.recv()
            except Exception:
                break
            try:
                msg = _json.loads(raw)
            except Exception:
                continue
            if msg.get("op") == "publish" and msg.get("topic") == "/scan":
                box["msg"] = msg.get("msg") or {}
                break
        try:
            cli._ws.send(_json.dumps({"op": "unsubscribe", "id": sid,
                                      "topic": "/scan"}))
        except Exception:
            pass
        m = box.get("msg")
        if not m:
            return {
                "ok": False, "error": "no_data",
                "hint": "雷达未启动或无 /scan 发布（不会自动拉起）",
            }
        ranges = m.get("ranges") or []
        return {
            "ok": True,
            "angleMin": m.get("angle_min"),
            "angleMax": m.get("angle_max"),
            "angleIncrement": m.get("angle_increment"),
            "rangeMin": m.get("range_min"),
            "rangeMax": m.get("range_max"),
            "ranges": ranges,
            "frameId": (m.get("header") or {}).get("frame_id") or "",
        }

    connected, result = _ros_with(_go)
    if not connected:
        return result
    return result


def read_map(timeout=3.5, max_side=160):
    """一次性读 /map OccupancyGrid 并下采样（只订阅不启栈；无数据降级）。

    供调试台建图「栅格」预览；完整成图仍走 map_saver 保存。
    """
    import json as _json

    deadline = time.time() + max(1.0, float(timeout))
    box = {}
    try:
        max_side_i = max(48, min(320, int(max_side or 160)))
    except Exception:
        max_side_i = 160

    def _go(cli):
        sid = "map-%s" % uuid.uuid4().hex[:8]
        # OccupancyGrid 多为 latched；不设 throttle，短订等一帧
        cli._ws.send(_json.dumps({
            "op": "subscribe", "id": sid, "topic": "/map",
            "type": "nav_msgs/OccupancyGrid",
            "queue_length": 1,
        }))
        cli._ws.settimeout(max(0.8, float(timeout)))
        while time.time() < deadline:
            try:
                raw = cli._ws.recv()
            except Exception:
                break
            try:
                msg = _json.loads(raw)
            except Exception:
                continue
            if msg.get("op") == "publish" and msg.get("topic") == "/map":
                box["msg"] = msg.get("msg") or {}
                break
        try:
            cli._ws.send(_json.dumps({
                "op": "unsubscribe", "id": sid, "topic": "/map",
            }))
        except Exception:
            pass
        m = box.get("msg")
        if not m:
            return {
                "ok": False, "error": "no_data",
                "hint": "无 /map（须建图中且 SLAM 已出图；不会自动拉起）",
            }
        info = m.get("info") or {}
        data = m.get("data")
        try:
            src_w = int(info.get("width") or 0)
            src_h = int(info.get("height") or 0)
            resolution = float(info.get("resolution") or 0.05)
        except Exception:
            return {"ok": False, "error": "bad_info", "hint": "OccupancyGrid info 无效"}
        if src_w <= 0 or src_h <= 0 or not isinstance(data, list) or not data:
            return {"ok": False, "error": "empty", "hint": "栅格为空"}
        step = 1
        if src_w > max_side_i or src_h > max_side_i:
            step = int(math.ceil(max(float(src_w) / max_side_i, float(src_h) / max_side_i)))
            step = max(1, step)
        out_w = max(1, src_w // step)
        out_h = max(1, src_h // step)
        out = []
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
        header = m.get("header") if isinstance(m.get("header"), dict) else {}
        stamp = header.get("stamp") if isinstance(header.get("stamp"), dict) else {}
        try:
            stamp_sec = int(stamp.get("sec") or 0)
            stamp_nsec = int(stamp.get("nanosec") or stamp.get("nsec") or 0)
        except Exception:
            stamp_sec, stamp_nsec = 0, 0
        if stamp_sec > 0:
            ts_ms = int(stamp_sec * 1000 + stamp_nsec / 1e6)
        else:
            ts_ms = int(time.time() * 1000)
        return {
            "ok": True,
            "kind": "grid",
            "width": out_w,
            "height": out_h,
            "resolution": resolution * step,
            "origin": {"x": ox, "y": oy},
            "data": out,
            "srcWidth": src_w,
            "srcHeight": src_h,
            "step": step,
            "frameId": header.get("frame_id") or "",
            "ts": ts_ms,
        }

    connected, result = _ros_with(_go)
    if not connected:
        return result
    return result


def _grab_topic(cli, topic, typ, timeout_s):
    """短订阅一帧后取消；供 read_pose / peek_odom 复用。"""
    import json as _json
    sid = "grab-%s" % uuid.uuid4().hex[:8]
    cli._ws.send(_json.dumps({
        "op": "subscribe", "id": sid, "topic": topic, "type": typ,
    }))
    cli._ws.settimeout(max(0.3, float(timeout_s)))
    deadline = time.time() + float(timeout_s)
    got = None
    while time.time() < deadline:
        try:
            raw = cli._ws.recv()
        except Exception:
            break
        try:
            msg = _json.loads(raw)
        except Exception:
            continue
        if msg.get("op") == "publish" and msg.get("topic") == topic:
            got = msg.get("msg") or {}
            break
    try:
        cli._ws.send(_json.dumps({"op": "unsubscribe", "id": sid,
                                  "topic": topic}))
    except Exception:
        pass
    return got


def peek_odom(timeout=0.8):
    """只读探测 /odom 是否有近期帧（供 Debug health 里程计灯；不启栈）。"""
    def _go(cli):
        t0 = time.time()
        m = _grab_topic(cli, "/odom", "nav_msgs/Odometry", timeout)
        if not m:
            return {"ok": False, "live": False, "ageMs": -1, "error": "no_data"}
        age_ms = int(max(0.0, (time.time() - t0) * 1000))
        return {"ok": True, "live": True, "ageMs": age_ms}

    connected, result = _ros_with(_go)
    if not connected:
        return {"ok": False, "live": False, "ageMs": -1,
                "error": (result or {}).get("error") or "rosbridge_down"}
    return result


def read_pose(timeout=2.0):
    """一次性读位姿：优先 /amcl_pose（map 系），退回 /odom。只读不启栈。"""
    def _go(cli):
        m = _grab_topic(cli, "/amcl_pose",
                        "geometry_msgs/PoseWithCovarianceStamped", timeout)
        src = "amcl"
        if not m:
            m = _grab_topic(cli, "/odom", "nav_msgs/Odometry", timeout * 0.7)
            src = "odom"
        if not m:
            return {
                "ok": False, "error": "no_data",
                "hint": "无 /amcl_pose 与 /odom（定位/底盘未起，不会自动拉起）",
            }
        pose = (m.get("pose") or {}).get("pose") or {}
        pos = pose.get("position") or {}
        ori = pose.get("orientation") or {}
        yaw = _yaw_from_quat(ori)
        return {
            "ok": True, "source": src,
            "x": float(pos.get("x") or 0.0),
            "y": float(pos.get("y") or 0.0),
            "theta": yaw,
        }

    connected, result = _ros_with(_go)
    if not connected:
        return result
    return result


def _rpy_from_quat(q):
    """四元数 → roll/pitch/yaw（弧度）。"""
    try:
        x = float(q.get("x") or 0.0)
        y = float(q.get("y") or 0.0)
        z = float(q.get("z") or 0.0)
        w = float(q.get("w") or 1.0)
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
        return roll, pitch, yaw
    except Exception:
        return 0.0, 0.0, 0.0


def read_imu(timeout=2.0):
    """一次性读真 IMU（优先 /imu/ig2/data，退回 /imu/data）。只订阅不启栈。

    返回 roll/pitch/yaw 度 + 角速度/线加速度；无设备 → ok=false/no_data。
    """
    def _go(cli):
        m = _grab_topic(cli, "/imu/ig2/data", "sensor_msgs/Imu", timeout)
        topic = "/imu/ig2/data"
        if not m:
            m = _grab_topic(cli, "/imu/data", "sensor_msgs/Imu", timeout * 0.7)
            topic = "/imu/data"
        if not m:
            return {
                "ok": False, "error": "no_data", "present": False,
                "hint": "无 /imu/ig2/data 与 /imu/data（不会自动拉起 IMU）",
            }
        ori = m.get("orientation") or {}
        roll, pitch, yaw = _rpy_from_quat(ori)
        av = m.get("angular_velocity") or {}
        la = m.get("linear_acceleration") or {}
        return {
            "ok": True, "present": True, "topic": topic, "source": "ig2"
            if "ig2" in topic else "imu",
            "roll": round(roll * 180.0 / math.pi, 2),
            "pitch": round(pitch * 180.0 / math.pi, 2),
            "yaw": round(yaw * 180.0 / math.pi, 2),
            "gyro": {
                "x": float(av.get("x") or 0.0),
                "y": float(av.get("y") or 0.0),
                "z": float(av.get("z") or 0.0),
            },
            "accel": {
                "x": float(la.get("x") or 0.0),
                "y": float(la.get("y") or 0.0),
                "z": float(la.get("z") or 0.0),
            },
        }

    connected, result = _ros_with(_go)
    if not connected:
        return result
    return result


def _yaw_from_quat(q):
    """四元数 → yaw（绕 Z）。"""
    try:
        _r, _p, yaw = _rpy_from_quat(q)
        return yaw
    except Exception:
        return 0.0


class RosbridgeClient(object):
    """短连 rosbridge 客户端（Debug HTTP 侧用；Agent 用自己的长连，不走本类）。

    与 Agent `_ros_send` 同语义：fire-and-forget 发送，不等待 result。
    仅本机 :9090；禁止浏览器直连（迁移文档 §8）。
    """

    def __init__(self, url=None, timeout=5.0):
        import websocket  # 依赖 requirements: websocket-client

        self.url = str(
            url or os.environ.get("ROSBRIDGE_URL") or "ws://127.0.0.1:9090"
        ).strip()
        self.timeout = float(timeout)
        self._ws = websocket.create_connection(self.url, timeout=self.timeout)
        self._adv = set()

    def call_service(self, service, srv_type, args):
        self._ws.send(
            json.dumps(
                {
                    "op": "call_service",
                    "id": "srv-%s" % uuid.uuid4().hex[:8],
                    "service": service,
                    "type": srv_type,
                    "args": args or {},
                }
            )
        )
        return True

    def publish(self, topic, msg_type, msg):
        if topic not in self._adv:
            self._ws.send(
                json.dumps(
                    {
                        "op": "advertise",
                        "id": "adv-%s" % uuid.uuid4().hex[:8],
                        "topic": topic,
                        "type": msg_type,
                    }
                )
            )
            self._adv.add(topic)
        self._ws.send(
            json.dumps(
                {
                    "op": "publish",
                    "id": "pub-%s" % uuid.uuid4().hex[:8],
                    "topic": topic,
                    "msg": msg,
                    "type": msg_type,
                }
            )
        )
        return True

    def close(self):
        try:
            self._ws.close()
        except Exception:
            pass
