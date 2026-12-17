# -*- coding: utf-8 -*-
"""机载返航/对接执行器（P0′）：对齐普维 pile——近距直接 cmd_vel，不依赖 Nav2 膨胀规划。

用途：平台一次下发 dockToPose；pile/泊位贴墙时 Nav2 常因 inflation 失败，故默认
``prefer_direct=True``：朝向目标 → 直线控制贴近 → 拧正朝向。

返航默认 ``assist_nav_m=0``（不先试 Nav2），避免目标在膨胀致死区时空转耗时。
近距大航向：身后 clear 时倒退拉开再拧正；后方超声 stop / 贴桩无退空间时走禁退模式
（原地拧头 + 仅前进微贴，事件 ``direct_retreat_blocked``）。
禁止：大航向开环拧头（超过 max_open_loop_yaw 则失败）；把遥控超声闸硬刹套到对接。
"""
from __future__ import print_function

import math
import time


def _norm(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _near(pose, x, y, theta, need_yaw, tol_xy, yaw_tol=0.035):
    """到点判定。yaw_tol 默认约 2°（对齐普维 ang_err）。"""
    if not pose:
        return False
    if math.hypot(pose["x"] - x, pose["y"] - y) > tol_xy:
        return False
    if need_yaw:
        if abs(_norm(pose["theta"] - theta)) > yaw_tol:
            return False
    return True


def _bearing(px, py, x, y):
    return math.atan2(y - py, x - px)


def _rear_blocked(prox, stop_mm_fallback=150):
    """后方是否无倒退空间（超声 stop / 过近）。无 prox 视为未阻塞（保留倒退）。"""
    if not isinstance(prox, dict):
        return False, None
    zone = str(prox.get("zoneRear") or prox.get("zone_rear") or "").lower()
    mm = prox.get("minRearMm")
    if mm is None:
        mm = prox.get("min_rear_mm")
    try:
        mm_f = float(mm) if mm is not None else None
    except Exception:
        mm_f = None
    stop_mm = prox.get("stopMm")
    if stop_mm is None:
        stop_mm = prox.get("stop_mm")
    try:
        stop_f = float(stop_mm) if stop_mm is not None else float(stop_mm_fallback)
    except Exception:
        stop_f = float(stop_mm_fallback)
    if zone == "stop":
        return True, mm_f
    if mm_f is not None and mm_f > 0 and mm_f < stop_f:
        return True, mm_f
    # 贴桩/座椅常见：后方 <18cm 即使 warn 也不宜死磕倒退 38cm
    if mm_f is not None and mm_f > 0 and mm_f < 180.0:
        return True, mm_f
    return False, mm_f


def dock_to_pose(
    get_pose,
    send_goal,
    cancel_goal,
    cmd_vel,
    x,
    y,
    theta,
    dock_tol=0.05,
    coarse_tol=0.30,
    coarse_timeout_s=90.0,
    precise_timeout_s=45.0,
    fine_timeout_s=90.0,
    max_open_loop_yaw=1.20,
    prefer_direct=True,
    assist_nav_m=0.0,
    yaw_tol=0.035,
    progress=None,
    abort_check=None,
    prox_snapshot=None,
):
    """执行对接。回调由 Agent 注入（rosbridge）。

    get_pose() -> dict|None {x,y,theta}
    send_goal(x,y,theta) -> bool
    cancel_goal() -> None
    cmd_vel(lin, ang) -> None
    prefer_direct: True=普维 pile 语义，主路径直控（无视膨胀）；False=旧粗→精→贴靠
    assist_nav_m: 直控前若更远可先试 Nav2；返航默认 0（跳过，贴桩/膨胀原点勿空转）
    prox_snapshot: 可选 () -> dict|None，读后方超声（仅观测/禁退，不硬刹 cmd_vel）
    dock_tol / yaw_tol: 对齐普维 pos_err≈0.05m、ang_err≈2°
    """
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    def aborted():
        return callable(abort_check) and bool(abort_check())

    def stop():
        try:
            cancel_goal()
        except Exception:
            pass
        cmd_vel(0.0, 0.0)

    yaw_tol = float(yaw_tol) if yaw_tol is not None else 0.035
    if yaw_tol <= 0:
        yaw_tol = 0.035
    pose0 = get_pose()
    if _near(pose0, x, y, theta, True, dock_tol, yaw_tol):
        prog("done", "already_docked")
        return True, "已在泊位"

    if prefer_direct:
        return _dock_direct(
            get_pose, send_goal, cancel_goal, cmd_vel,
            x, y, theta,
            dock_tol=dock_tol,
            assist_nav_m=assist_nav_m,
            coarse_timeout_s=coarse_timeout_s,
            fine_timeout_s=fine_timeout_s,
            max_open_loop_yaw=max_open_loop_yaw,
            yaw_tol=yaw_tol,
            progress=progress,
            abort_check=abort_check,
            prox_snapshot=prox_snapshot,
        )

    # ---- 旧路径：粗 Nav2 → 精确 → 贴靠（prefer_direct=False）----
    prog("coarse", "")
    if not send_goal(x, y, theta):
        return False, "粗导航目标下发失败"
    deadline = time.time() + float(coarse_timeout_s)
    coarse_ok = False
    while time.time() < deadline:
        if aborted():
            stop()
            return False, "已中止"
        p = get_pose()
        if _near(p, x, y, theta, True, dock_tol, yaw_tol):
            stop()
            prog("done", "coarse_precise")
            return True, "对接完成"
        if _near(p, x, y, None, False, coarse_tol):
            coarse_ok = True
            break
        time.sleep(0.2)
    cancel_goal()
    time.sleep(0.2)

    if not coarse_ok and not _near(get_pose(), x, y, None, False, coarse_tol):
        cmd_vel(0.0, 0.0)
        return False, "粗导航超时，未到泊位附近"

    prog("precise", "")
    if not send_goal(x, y, theta):
        return False, "精确对接目标下发失败"
    deadline = time.time() + float(precise_timeout_s)
    while time.time() < deadline:
        if aborted():
            stop()
            return False, "已中止"
        p = get_pose()
        if _near(p, x, y, theta, True, dock_tol, yaw_tol):
            stop()
            prog("done", "precise")
            return True, "对接完成"
        time.sleep(0.2)
    cancel_goal()
    time.sleep(0.15)

    return _direct_approach(
        get_pose, cmd_vel, x, y, theta,
        dock_tol=dock_tol,
        fine_timeout_s=fine_timeout_s,
        max_open_loop_yaw=max_open_loop_yaw,
        yaw_tol=yaw_tol,
        progress=progress,
        abort_check=abort_check,
    )


def _dock_direct(
    get_pose, send_goal, cancel_goal, cmd_vel,
    x, y, theta,
    dock_tol=0.05,
    assist_nav_m=0.0,
    coarse_timeout_s=90.0,
    fine_timeout_s=90.0,
    max_open_loop_yaw=1.20,
    yaw_tol=0.035,
    progress=None,
    abort_check=None,
    prox_snapshot=None,
):
    """普维 pile 语义：可选 Nav2 仅拉近，终点直控贴目标（不受膨胀挡住判失败）。"""
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    def aborted():
        return callable(abort_check) and bool(abort_check())

    p = get_pose()
    dist0 = 99.0 if not p else math.hypot(p["x"] - x, p["y"] - y)
    assist_m = float(assist_nav_m) if assist_nav_m is not None else 0.0

    # assist_nav_m<=0：跳过 Nav2（返航/贴桩默认），全程直控
    if assist_m > 0.05 and dist0 > assist_m and callable(send_goal):
        prog("assist_nav", "dist=%.2f" % dist0)
        try:
            if send_goal(x, y, theta):
                deadline = time.time() + min(float(coarse_timeout_s), 60.0)
                while time.time() < deadline:
                    if aborted():
                        try:
                            cancel_goal()
                        except Exception:
                            pass
                        cmd_vel(0.0, 0.0)
                        return False, "已中止"
                    p = get_pose()
                    if _near(p, x, y, theta, True, dock_tol, yaw_tol):
                        try:
                            cancel_goal()
                        except Exception:
                            pass
                        cmd_vel(0.0, 0.0)
                        prog("done", "assist_nav")
                        return True, "对接完成"
                    if p and math.hypot(p["x"] - x, p["y"] - y) <= assist_m:
                        break
                    time.sleep(0.2)
        except Exception as e:
            prog("assist_nav_skip", str(e)[:80])
        try:
            cancel_goal()
        except Exception:
            pass
        cmd_vel(0.0, 0.0)
        time.sleep(0.15)
    else:
        prog("assist_nav_skip", "assist_nav_m=%.2f dist=%.2f" % (assist_m, dist0))

    return _direct_approach(
        get_pose, cmd_vel, x, y, theta,
        dock_tol=dock_tol,
        fine_timeout_s=fine_timeout_s,
        max_open_loop_yaw=max_open_loop_yaw,
        yaw_tol=yaw_tol,
        progress=progress,
        abort_check=abort_check,
        prox_snapshot=prox_snapshot,
    )


def _direct_approach(
    get_pose, cmd_vel, x, y, theta,
    dock_tol=0.05,
    fine_timeout_s=90.0,
    max_open_loop_yaw=1.20,
    yaw_tol=0.035,
    progress=None,
    abort_check=None,
    prox_snapshot=None,
):
    """纯控制贴靠：远距对准前进；近距纠横向；大航向则先退后拉开再拧正。

    现场（平面已到 yawErr≈70°+）：旧逻辑近距 ``yaw_first`` 把 lin 锁 0，只原地拧头。
    现行：身后 clear → 倒退拉开再拧；后方超声 stop/贴桩无退空间 → 禁退模式
    （原地拧 + 仅非负线速微贴）。对接直控不走 costmap，与膨胀半径无关；超声不硬刹。
    """
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    def aborted():
        return callable(abort_check) and bool(abort_check())

    def read_prox():
        if not callable(prox_snapshot):
            return None
        try:
            return prox_snapshot()
        except Exception:
            return None

    p = get_pose()
    if not p:
        return False, "无定位，无法直控对接"
    dist = math.hypot(p["x"] - x, p["y"] - y)
    # 面对目标的航向误差（用于决定是否允许直控）
    bear = _bearing(p["x"], p["y"], x, y)
    face_err = abs(_norm(bear - p["theta"])) if dist > dock_tol else 0.0
    if dist > 0.25 and face_err > max_open_loop_yaw:
        # 先原地转到朝向目标，不要求一次转完目标 theta
        prog("direct_face", "yaw=%.1f" % math.degrees(face_err))

    # 远距对准+前进；近距精贴。下限 0.20m，避免 dock_tol=0.05 时几乎全程走近距分支
    approach_switch = max(0.20, float(dock_tol) * 3.0)
    lat_eps = max(0.015, float(dock_tol) * 0.5)
    # 大航向时先退到该距离再拧头，避免贴在泊位上空转
    retreat_clear_m = max(0.38, float(approach_switch) + 0.12)
    yaw_first = max(0.35, float(yaw_tol) * 3.0)
    dt = 0.08
    spin_stall_s = 0.0
    last_yaw_abs = None
    blocked_logged = False
    last_prox_log = 0.0

    prox0 = read_prox()
    rear0, mm0 = _rear_blocked(prox0)
    prog(
        "direct",
        "dist=%.3f tol=%.3f rear_mm=%s blocked=%s"
        % (dist, float(dock_tol), ("%.0f" % mm0) if mm0 is not None else "?", rear0),
    )
    deadline = time.time() + float(fine_timeout_s)
    while time.time() < deadline:
        if aborted():
            cmd_vel(0.0, 0.0)
            return False, "已中止"
        p = get_pose()
        if not p:
            time.sleep(0.05)
            continue
        if _near(p, x, y, theta, True, dock_tol, yaw_tol):
            cmd_vel(0.0, 0.0)
            prog("done", "direct")
            return True, "对接完成"

        dx = x - p["x"]
        dy = y - p["y"]
        dist = math.hypot(dx, dy)
        heading = p["theta"]
        # 车体系：目标相对位置
        fx = math.cos(heading) * dx + math.sin(heading) * dy
        fy = -math.sin(heading) * dx + math.cos(heading) * dy
        yaw_err = _norm(theta - heading)
        yaw_abs = abs(yaw_err)
        bear = _bearing(p["x"], p["y"], x, y)
        face_err = _norm(bear - heading)

        prox = read_prox()
        rear_blocked, rear_mm = _rear_blocked(prox)
        now_m = time.time()
        if rear_blocked and (not blocked_logged or (now_m - last_prox_log) > 1.5):
            prog(
                "direct_retreat_blocked",
                "rear_mm=%s yaw=%.1f dist=%.3f"
                % (("%.0f" % rear_mm) if rear_mm is not None else "?", math.degrees(yaw_abs), dist),
            )
            blocked_logged = True
            last_prox_log = now_m

        # 拧头无进展累计：用于触发强制退后（AMCL 抖动时避免干转）
        if yaw_abs > yaw_first:
            if last_yaw_abs is not None and yaw_abs > (last_yaw_abs - 0.03):
                spin_stall_s += dt
            else:
                spin_stall_s = 0.0
            last_yaw_abs = yaw_abs
        else:
            spin_stall_s = 0.0
            last_yaw_abs = yaw_abs

        if dist > approach_switch:
            # 先对准目标方位再前进（普维式贴桩，不跑 costmap）
            if abs(face_err) > 0.20 and fx >= 0.0:
                ang = max(-0.45, min(0.45, 0.9 * face_err))
                cmd_vel(0.0, ang)
            else:
                lin = max(-0.15, min(0.15, 0.45 * fx))
                # 禁退：远距过冲也不倒车（身后是桩/椅）
                if rear_blocked and lin < 0.0:
                    lin = 0.0
                ang = max(-0.35, min(0.35, 0.9 * fy))
                cmd_vel(lin, ang)
        else:
            # 近距大航向：身后 clear → 倒退拉开；blocked → 禁退拧头+微进
            need_retreat = yaw_abs > yaw_first and (
                dist < retreat_clear_m
                or spin_stall_s >= 2.0
                or (abs(fy) > 0.10 and yaw_abs > 0.60)
            )
            if need_retreat and dist < retreat_clear_m and not rear_blocked:
                lin = -0.12
                if fx < -0.02:
                    lin = -0.14
                ang = max(-0.50, min(0.50, 1.0 * yaw_err))
                cmd_vel(lin, ang)
                prog(
                    "direct_retreat",
                    "dist=%.3f yaw=%.1f stall=%.1f" % (dist, math.degrees(yaw_abs), spin_stall_s),
                )
            elif yaw_abs > yaw_first:
                # 已拉开或禁退：原地拧到接近目标朝向（禁退时略放宽角速度）
                ang_gain = 1.35 if rear_blocked else 1.25
                ang = max(-0.60, min(0.60, ang_gain * yaw_err))
                cmd_vel(0.0, ang)
            elif dist <= float(dock_tol) and yaw_abs > yaw_tol:
                ang = max(-0.50, min(0.50, 1.2 * yaw_err))
                # 平面已进容差仍偏航：身后 clear 才微退
                lin = 0.0
                if (not rear_blocked) and yaw_abs > (yaw_tol * 4.0):
                    lin = -0.04
                cmd_vel(lin, ang)
            elif abs(fy) > lat_eps:
                ang = max(-0.40, min(0.40, 1.6 * fy))
                lin = 0.0
                if abs(fx) > 0.02 and abs(face_err) < 0.70:
                    lin = max(-0.12, min(0.10, 0.40 * fx))
                    if rear_blocked and lin < 0.0:
                        lin = 0.0
                cmd_vel(lin, ang)
            elif yaw_abs > yaw_tol:
                ang = max(-0.45, min(0.45, 1.1 * yaw_err))
                cmd_vel(0.0, ang)
            elif dist > dock_tol:
                lin = max(-0.12, min(0.10, 0.45 * fx))
                if rear_blocked and lin < 0.0:
                    # 禁退：目标在身后时只能原地拧到前方再微进，勿倒贴
                    lin = 0.0
                    ang = max(-0.50, min(0.50, 1.1 * yaw_err if yaw_abs > yaw_tol else 0.9 * face_err))
                    cmd_vel(lin, ang)
                else:
                    ang = max(-0.25, min(0.25, 1.0 * fy))
                    cmd_vel(lin, ang)
            else:
                cmd_vel(0.0, 0.0)
        time.sleep(dt)

    cmd_vel(0.0, 0.0)
    p = get_pose()
    if _near(p, x, y, theta, True, dock_tol, yaw_tol):
        prog("done", "direct_late")
        return True, "对接完成"
    # 区分「平面已到但朝向未齐」与一般超时，便于台账/事件文案
    if p:
        d = math.hypot(p["x"] - x, p["y"] - y)
        ye = abs(_norm(theta - p["theta"]))
        if d <= float(dock_tol) * 1.5 and ye > yaw_tol:
            return False, "泊位平面已到但朝向未对齐（航向偏差约 %.1f°）" % math.degrees(ye)
        return False, "直控贴靠超时(平面%.3fm/朝向%.1f°)" % (d, math.degrees(ye))
    return False, "直控贴靠超时"
