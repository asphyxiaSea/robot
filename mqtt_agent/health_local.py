#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机载健康聚合内核（只读）—— MQTT Agent 与 Debug HTTP 共用。

用途：进程/文件探测 + onboard_state / proximity / plan / upgrade 同源快照，合成 health 字典。
边界：默认无副作用——不写状态、不启停节点、不发指令；Nav2/建图状态与进程对账的
      写入仅当 ctx["reconcile_status"]=True（只有 MQTT Agent 调用时置真；Debug HTTP 只读）。
禁止：ros2 topic info；本模块内 pkill / launch / cmd_vel。
说明：explore 自停后的 pkill + 零速副作用留在 Agent（需 ROS 执行器），经 ctx 传入结果。
"""
from __future__ import print_function

import os
import subprocess
import time


def pgrep_count(pattern):
    """pgrep -af 命中行数（排除 pgrep 自身）；无匹配或失败返回 0。"""
    try:
        out = subprocess.check_output(
            ["pgrep", "-af", pattern],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3,
        )
    except subprocess.CalledProcessError:
        return 0
    except Exception:
        return 0
    n = 0
    for line in (out or "").splitlines():
        if "pgrep" in line:
            continue
        if line.strip():
            n += 1
    return n


def path_exists(path):
    try:
        return os.path.exists(path)
    except Exception:
        return False


def mapping_proc_count():
    """建图进程数：微雪 gmapping；xdzs_ugv 为 async_slam_toolbox_node。

    禁止裸匹配 slam_toolbox（检查脚本 cmdline 也会命中）。
    """
    n = pgrep_count("slam_gmapping")
    if n <= 0:
        n = pgrep_count("gmapping.launch.py")
    if n <= 0:
        n = pgrep_count("async_slam_toolbox_node")
    return int(n)


def lidar_proc_count():
    """雷达真实节点数（只计 install lib 二进制，不计 ros2 run 包装行）。

    微雪：lib/ldlidar/ldlidar_node；原型机：lib/ydlidar_ros2_driver/..._node。
    旧逻辑用裸 ydlidar_ros2_driver_node 会把 wrapper+node 计成 2 → 假重复告警。
    """
    n = pgrep_count("lib/ldlidar/ldlidar_node")
    if n <= 0:
        n = pgrep_count("/ldlidar/ldlidar_node")
    if n <= 0:
        n = pgrep_count("lib/ydlidar_ros2_driver/ydlidar_ros2_driver_node")
    return int(n)


def nav2_proc_count():
    """Nav2 进程数：正式栈 ugv_nav/nav.launch.py，兼容 nav2_bringup。"""
    n = pgrep_count("nav.launch.py")
    if n <= 0:
        n = pgrep_count("navigation_launch.py")
    if n <= 0:
        n = pgrep_count("/opt/ros/humble/lib/nav2_")
    return int(n)


def explore_proc_count():
    """explore_lite 进程数。"""
    n = pgrep_count("explore_lite/explore")
    if n <= 0:
        n = pgrep_count("explore_node")
    return int(n)


def explore_internally_stopped():
    """explore 日志已宣告停止，或卡在等 costmap（TF/odom 断链常见）。"""
    try:
        with open("/tmp/explore_lite.log", "r", encoding="utf-8", errors="replace") as f:
            tail = f.read()[-4000:]
    except Exception:
        return False
    if (
        "Exploration stopped" in tail
        or "All frontiers traversed" in tail
        or "No frontiers found" in tail
    ):
        return True
    # 仅卡在等 costmap：explore_lite 实际文案是 Connected/Exploration started，
    # 没有 "Moving to frontier"；误用该串会把已连上 Nav2、正在发 goal 的探索判成「空间不足」并杀掉。
    if "Waiting for costmap" in tail:
        progressed = (
            "Connected to move_base" in tail
            or "Exploration started" in tail
        )
        if not progressed:
            try:
                age = time.time() - os.path.getmtime("/tmp/explore_lite.log")
            except Exception:
                age = 0
            if age >= 12.0:
                return True
    return False


def explore_recently_stopped(max_age_sec=180):
    """explore 进程已退，但日志在 max_age_sec 内刚宣告停止（供 exploreStale）。"""
    try:
        age = time.time() - os.path.getmtime("/tmp/explore_lite.log")
    except Exception:
        return False
    if age < 0 or age > float(max_age_sec):
        return False
    return explore_internally_stopped()


def explore_state(nav2_count=None):
    """纯读 explore 态 → (进程数, stale)。不做 pkill/急停（副作用在 Agent）。"""
    n = explore_proc_count()
    if nav2_count is None:
        nav2_count = nav2_proc_count()
    stale = False
    if n > 0 and explore_internally_stopped():
        stale = True
    elif n <= 0 and int(nav2_count) > 0 and explore_recently_stopped():
        stale = True
    return int(n), stale


def hw_profile_name(agent_dir=None):
    """当前硬件档案名；缺省 weixue_ugv。与 Agent _hw_profile_name 同源。"""
    try:
        from upgrade_local import read_hw_profile

        p = str(read_hw_profile() or "").strip()
        if p:
            return p
    except Exception:
        pass
    candidates = [
        "/home/ws/xdzs_onboard/hw_profile",
        "/home/ws/mqtt_agent/hw_profile",
    ]
    if agent_dir:
        candidates.append(os.path.join(str(agent_dir), "hw_profile"))
    for path in candidates:
        try:
            if os.path.isfile(path):
                with open(path, "r") as f:
                    p = (f.readline() or "").strip()
                if p:
                    return p
        except Exception:
            pass
    return "weixue_ugv"


def _ctx_get(ctx, key, default=None):
    if ctx is None:
        return default
    return ctx.get(key, default)


def build_health(ctx=None):
    """合成 health 快照（只读；仅 reconcile_status=True 时做状态对账写入）。

    ctx 关键字段（均可选；MQTT Agent 全量传，Debug HTTP 只传 sn 等）：
      sim / session_local / reconcile_status
      nav2_count / explore_count / explore_stale   —— Agent 已算好则直接用
      last_battery / last_imu / last_imu_mono / imu_fresh_s
      map_preview_mode / map_period / live_scan / scan_uplink
      odom_revive_count / odom_age_ms / odom_is_live
      amcl_quality / amcl_cov_x / amcl_cov_y
    """
    ctx = ctx or {}
    ugv = pgrep_count("ugv_bringup/ugv_driver")
    if ugv <= 0:
        ugv = pgrep_count("lib/ugv_bringup/ugv_bringup")
    bringup = pgrep_count("ros2 launch ugv_bringup")
    lidar_n = lidar_proc_count()
    mapping = mapping_proc_count()
    if ctx.get("nav2_count") is not None:
        nav2 = int(ctx.get("nav2_count") or 0)
    else:
        nav2 = nav2_proc_count()
    if "explore_count" in ctx:
        explore = int(ctx.get("explore_count") or 0)
        explore_stale = bool(ctx.get("explore_stale"))
    else:
        explore, explore_stale = explore_state(nav2_count=nav2)

    voltage_ok = True
    last_battery = ctx.get("last_battery")
    if isinstance(last_battery, dict):
        try:
            v = float(last_battery.get("voltage") or 0)
            if v > 0:
                voltage_ok = v >= 10.0
        except Exception:
            pass
    session_local = bool(_ctx_get(ctx, "session_local")) or bool(ctx.get("sim"))
    dup = ugv >= 2 or lidar_n >= 2 or bringup >= 2
    health = {
        "stackReady": bool(ugv > 0 and voltage_ok),
        "sessionLocal": bool(session_local),
        "dockerRunning": True,
        "rosbridgePortOpen": True,
        "ugvDriver": ugv > 0,
        "ugvDriverCount": int(ugv),
        "baseNode": pgrep_count("base_node") > 0,
        "madgwick": pgrep_count("imu_filter_madgwick") > 0,
        "odomLive": bool(ctx.get("odom_is_live", False)),
        "odomAgeMs": int(ctx.get("odom_age_ms", -1)),
        "odomReviveCount": int(ctx.get("odom_revive_count", 0) or 0),
        "amclQuality": str(ctx.get("amcl_quality") or "unknown"),
        "amclCovX": ctx.get("amcl_cov_x"),
        "amclCovY": ctx.get("amcl_cov_y"),
        "laserFilter": pgrep_count("scan_box_filter") > 0,
        "lidar": lidar_n > 0,
        "lidarDevPresent": (
            path_exists("/dev/ttyUSB0")
            or path_exists("/dev/ttyACM0")
            or lidar_n > 0
        ),
        "lidarNodeCount": int(lidar_n),
        "bringupLaunchCount": int(bringup),
        "jsp": pgrep_count("joint_state_publisher") > 0,
        "jspSourceOk": True,
        "rsp": pgrep_count("robot_state_publisher") > 0,
        "rf2o": pgrep_count("rf2o_laser_odometry") > 0,
        "mappingRunning": mapping > 0,
        "exploring": explore > 0 and not explore_stale,
        "exploreStale": bool(explore_stale),
        "nav2Running": nav2 > 0,
        "nav2": nav2 > 0,
        "amclPub": False,
        "voltageOk": bool(voltage_ok),
        "scanPublishers": 1 if lidar_n > 0 else 0,
        "cmdVelSubscribers": 1 if ugv > 0 else 0,
        "jointStatesPublishers": 1 if pgrep_count("joint_state_publisher") > 0 else 0,
        "duplicateProcessRisk": bool(dup),
        "mapPreviewMode": str(ctx.get("map_preview_mode") or "scan"),
        "mapPreviewPeriodSec": float(ctx.get("map_period") or 2.0),
        "liveScan": bool(ctx.get("live_scan", False)),
        "scanUplink": bool(ctx.get("scan_uplink", False)),
        "source": str(ctx.get("source") or "health_local"),
        "ts": int(time.time() * 1000),
    }
    # 导航升级包版本（供控制页「导航系统版本」）
    try:
        from upgrade_local import current_version_info

        health.update(current_version_info())
    except Exception:
        pass
    # 机载权威态：任务忙闲/模式/泊位/Nav2/建图启停（平台启任务优先看这里）
    try:
        from onboard_state import (
            snapshot_for_health,
            set_nav2_status,
            get_nav2_status,
            set_mapping_status,
            get_mapping_status,
        )
        snap = snapshot_for_health()
        health.update(snap)
        # 与真实进程对账：仅稳态纠偏；starting/stopping 信任落盘，避免一写「开启中」就被 pgrep 打成失败。
        # 写入仅 Agent 侧（reconcile_status=True）；Debug HTTP 只读不纠偏。
        if ctx.get("reconcile_status"):
            try:
                st, _label, _detail = get_nav2_status()
                nav2_ts = int(health.get("nav2Ts") or 0)
                age_ms = int(time.time() * 1000) - nav2_ts if nav2_ts > 0 else 0
                if nav2 > 0 and st in ("stopped", "failed"):
                    set_nav2_status("running", detail="reconcile:proc_alive")
                    health["nav2Status"] = "running"
                    health["nav2StatusLabel"] = "已开启"
                    health["nav2Running"] = True
                    health["nav2"] = True
                elif nav2 <= 0 and st == "running":
                    set_nav2_status("stopped", detail="reconcile:proc_gone")
                    health["nav2Status"] = "stopped"
                    health["nav2StatusLabel"] = "已关闭"
                    health["nav2Running"] = False
                    health["nav2"] = False
                elif nav2 <= 0 and st == "starting" and age_ms > 90000:
                    # 开启中超过 90s 仍无进程才判失败（冷启雷达/Nav2 常 >10s）
                    set_nav2_status("failed", detail="reconcile:start_timeout")
                    health["nav2Status"] = "failed"
                    health["nav2StatusLabel"] = "失败"
                    health["nav2Running"] = False
                    health["nav2"] = False
                elif nav2 <= 0 and st == "stopping" and age_ms > 60000:
                    set_nav2_status("stopped", detail="reconcile:stop_timeout")
                    health["nav2Status"] = "stopped"
                    health["nav2StatusLabel"] = "已关闭"
                    health["nav2Running"] = False
                    health["nav2"] = False
            except Exception:
                pass
            # 建图会话对账（saving 中勿因瞬时 pgrep 抖）
            try:
                mst, _mlabel, _mdetail = get_mapping_status()
                mapping_ts = int(health.get("mappingTs") or 0)
                mage_ms = int(time.time() * 1000) - mapping_ts if mapping_ts > 0 else 0
                if mapping > 0 and mst in ("stopped", "failed"):
                    set_mapping_status("running", detail="reconcile:proc_alive")
                    health["mappingStatus"] = "running"
                    health["mappingStatusLabel"] = "建图中"
                    health["mappingRunning"] = True
                elif mapping <= 0 and mst == "running":
                    set_mapping_status("stopped", detail="reconcile:proc_gone")
                    health["mappingStatus"] = "stopped"
                    health["mappingStatusLabel"] = "已关闭"
                    health["mappingRunning"] = False
                elif mapping <= 0 and mst == "starting" and mage_ms > 90000:
                    set_mapping_status("failed", detail="reconcile:start_timeout")
                    health["mappingStatus"] = "failed"
                    health["mappingStatusLabel"] = "失败"
                    health["mappingRunning"] = False
                elif mapping <= 0 and mst == "stopping" and mage_ms > 60000:
                    set_mapping_status("stopped", detail="reconcile:stop_timeout")
                    health["mappingStatus"] = "stopped"
                    health["mappingStatusLabel"] = "已关闭"
                    health["mappingRunning"] = False
                # 权威态优先：中间态仍视为 mappingRunning
                elif mst in ("starting", "stopping", "saving", "running"):
                    health["mappingRunning"] = True
            except Exception:
                pass
    except Exception:
        pass
    # 边缘计划快照摘要
    try:
        from plan_snapshot import snapshot_for_health as plan_health
        health.update(plan_health())
    except Exception:
        pass
    # 近距超声（sensor_hub）：补雷达身后盲区；前端按 present 显隐
    try:
        from proximity_local import snapshot_for_health as prox_health

        prox = prox_health()
        health["proximity"] = prox
        health["ultrasonicPresent"] = bool(prox.get("present"))
        health["ultrasonicProximity"] = bool(prox.get("present"))
    except Exception as e:
        health["proximity"] = {
            "present": False,
            "ok": False,
            "error": str(e)[:80],
            "source": "sensor_hub",
        }
        health["ultrasonicPresent"] = False
        health["ultrasonicProximity"] = False
    # 真 IMU：仅近期有 /imu/ig2/data 帧才 present；无设备前端禁用地平仪
    last_imu_mono = float(ctx.get("last_imu_mono") or 0.0)
    imu_fresh_s = float(ctx.get("imu_fresh_s") or 3.0)
    last_imu = ctx.get("last_imu")
    imu_age = (time.time() - last_imu_mono) if last_imu_mono else 1e9
    imu_ok = bool(last_imu) and imu_age <= imu_fresh_s
    health["imuPresent"] = imu_ok
    health["imu"] = {
        "present": imu_ok,
        "topic": "/imu/ig2/data",
        "ageMs": int(imu_age * 1000) if last_imu_mono else None,
        "source": "ig2",
    }
    if imu_ok and isinstance(last_imu, dict):
        health["imu"]["roll"] = last_imu.get("roll")
        health["imu"]["pitch"] = last_imu.get("pitch")
        health["imu"]["yaw"] = last_imu.get("yaw")
    return health
