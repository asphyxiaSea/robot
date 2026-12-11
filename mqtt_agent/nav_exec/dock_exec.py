# -*- coding: utf-8 -*-
"""机载返航/对接执行器（P0′）：对齐普维 pile——近距直接 cmd_vel，不依赖 Nav2 膨胀规划。

用途：平台一次下发 dockToPose；pile/泊位贴墙时 Nav2 常因 inflation 失败，故默认
``prefer_direct=True``：朝向目标 → 直线控制贴近 → 拧正朝向。

远距（> assist_nav_m）可先试一次 Nav2 粗拉近；失败仍继续直控，不因膨胀直接判死。
近距大航向：先倒退拉开再拧正（禁止只原地转、不敢退）。
禁止：大航向开环拧头（超过 max_open_loop_yaw 则失败）；依赖平台 MQTT 高频拧速。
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
    assist_nav_m=2.0,
    yaw_tol=0.035,
    progress=None,
    abort_check=None,
):
    """执行对接。回调由 Agent 注入（rosbridge）。

    get_pose() -> dict|None {x,y,theta}
    send_goal(x,y,theta) -> bool
    cancel_goal() -> None
    cmd_vel(lin, ang) -> None
    prefer_direct: True=普维 pile 语义，主路径直控（无视膨胀）；False=旧粗→精→贴靠
    assist_nav_m: 直控前若更远，可先试一次 Nav2 拉近（失败不阻断直控）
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
    assist_nav_m=2.0,
    coarse_timeout_s=90.0,
    fine_timeout_s=90.0,
    max_open_loop_yaw=1.20,
    yaw_tol=0.035,
    progress=None,
    abort_check=None,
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

    # 过远时试一次 Nav2 拉近；失败不 return，继续直控（贴墙 pile 时规划常因膨胀失败）
    if dist0 > float(assist_nav_m) and callable(send_goal):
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
                    if p and math.hypot(p["x"] - x, p["y"] - y) <= float(assist_nav_m):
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

    return _direct_approach(
        get_pose, cmd_vel, x, y, theta,
        dock_tol=dock_tol,
        fine_timeout_s=fine_timeout_s,
        max_open_loop_yaw=max_open_loop_yaw,
        yaw_tol=yaw_tol,
        progress=progress,
        abort_check=abort_check,
    )


def _direct_approach(
    get_pose, cmd_vel, x, y, theta,
    dock_tol=0.05,
    fine_timeout_s=90.0,
    max_open_loop_yaw=1.20,
    yaw_tol=0.035,
    progress=None,
    abort_check=None,
):
    """纯控制贴靠：远距对准前进；近距纠横向；大航向则先退后拉开再拧正。

    现场（平面已到 yawErr≈70°+）：旧逻辑近距 ``yaw_first`` 把 lin 锁 0，只原地拧头，
    表现为「在泊位旁来回转、不敢退后」直至超时。现行：空间不够时强制车体倒退拉开，
    再对齐航向后重新蠕动贴靠。对接直控不走 costmap，与膨胀半径无关。
    """
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    def aborted():
        return callable(abort_check) and bool(abort_check())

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

    prog("direct", "dist=%.3f tol=%.3f" % (dist, float(dock_tol)))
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
            # 先对准目标方位再前进（普维式贴桩，不跑 costmap）；允许倒车修正过冲
            if abs(face_err) > 0.20 and fx >= 0.0:
                ang = max(-0.45, min(0.45, 0.9 * face_err))
                cmd_vel(0.0, ang)
            else:
                lin = max(-0.15, min(0.15, 0.45 * fx))
                ang = max(-0.35, min(0.35, 0.9 * fy))
                cmd_vel(lin, ang)
        else:
            # 近距大航向：空间不足或干转无进展 → 车体倒退拉开，边退边拧
            # （旧 yaw_first 锁 lin=0 → 现场「只转不退」）
            need_retreat = yaw_abs > yaw_first and (
                dist < retreat_clear_m
                or spin_stall_s >= 2.0
                or (abs(fy) > 0.10 and yaw_abs > 0.60)
            )
            if need_retreat and dist < retreat_clear_m:
                # 优先车体倒退（差速最稳）；同步收敛目标朝向
                lin = -0.12
                # 目标已在车尾侧时略加大退速，尽快离开贴脸区
                if fx < -0.02:
                    lin = -0.14
                ang = max(-0.50, min(0.50, 1.0 * yaw_err))
                cmd_vel(lin, ang)
                prog(
                    "direct_retreat",
                    "dist=%.3f yaw=%.1f stall=%.1f" % (dist, math.degrees(yaw_abs), spin_stall_s),
                )
            elif yaw_abs > yaw_first:
                # 已拉开足够距离：原地拧到接近目标朝向
                ang = max(-0.55, min(0.55, 1.25 * yaw_err))
                cmd_vel(0.0, ang)
            elif dist <= float(dock_tol) and yaw_abs > yaw_tol:
                ang = max(-0.50, min(0.50, 1.2 * yaw_err))
                # 平面已进容差仍偏航：允许微退再拧，避免贴死拧不动感
                lin = -0.04 if yaw_abs > (yaw_tol * 4.0) else 0.0
                cmd_vel(lin, ang)
            elif abs(fy) > lat_eps:
                ang = max(-0.40, min(0.40, 1.6 * fy))
                lin = 0.0
                # 横向纠偏时恢复倒车权限（过冲/斜靠必须能退）
                if abs(fx) > 0.02 and abs(face_err) < 0.70:
                    lin = max(-0.12, min(0.10, 0.40 * fx))
                cmd_vel(lin, ang)
            elif yaw_abs > yaw_tol:
                ang = max(-0.45, min(0.45, 1.1 * yaw_err))
                cmd_vel(0.0, ang)
            elif dist > dock_tol:
                lin = max(-0.12, min(0.10, 0.45 * fx))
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
            return False, "泊位平面已到但朝向未对齐(yawErr=%.1f°)" % math.degrees(ye)
        return False, "直控贴靠超时(平面%.3fm/朝向%.1f°)" % (d, math.degrees(ye))
    return False, "直控贴靠超时"
