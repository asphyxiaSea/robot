# -*- coding: utf-8 -*-
"""机载单点导航闭环（P0）：发 goal → 等到达/失败/超时 → Cancel 收尾。

用途：平台一次下发 navigateToPoseAndWait，闭环在车端完成。
对照平台 NavigationService.NavState.waitForTerminal 的启发式（近邻/进度中止）。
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


def _near(pose, x, y, theta, need_yaw, tol_xy, yaw_tol=0.35):
    if not pose:
        return False
    if math.hypot(pose["x"] - x, pose["y"] - y) > tol_xy:
        return False
    if need_yaw:
        if abs(_norm(pose["theta"] - theta)) > yaw_tol:
            return False
    return True


def navigate_to_pose_and_wait(
    get_pose,
    send_goal,
    cancel_goal,
    x,
    y,
    theta,
    timeout_s=120.0,
    near_tol=0.30,
    allow_near=True,
    require_yaw=False,
    yaw_tol=0.35,
    # 默认关：对齐普维「到点前持续尝试」；仅显式打开才做偏离早停
    progress_abort=False,
    progress_abort_after_s=12.0,
    progress_abort_moved_m=0.35,
    # Nav2 aborted(6) 后重发间隔（秒）；0=不重发直接失败
    resend_on_abort_s=8.0,
    get_nav_status=None,
    progress=None,
    abort_check=None,
):
    """阻塞等到点。回调由 Agent 注入。

    get_pose() -> dict|None {x,y,theta}
    send_goal(x,y,theta) -> bool
    cancel_goal() -> None
    get_nav_status() -> int  (Nav2 GoalStatus；0=未知)
    progress(stage, msg)
    abort_check() -> bool
    """
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    def aborted():
        return callable(abort_check) and bool(abort_check())

    pose0 = get_pose()
    if allow_near and _near(pose0, x, y, theta, require_yaw, near_tol, yaw_tol):
        prog("done", "already_near")
        return True, "已在目标附近"

    prog("send", "")
    if not send_goal(x, y, theta):
        return False, "导航目标下发失败"

    start = time.time()
    deadline = start + float(timeout_s)
    start_pose = pose0
    poll = 0.2
    last_resend = start

    while time.time() < deadline:
        if aborted():
            cancel_goal()
            prog("aborted", "")
            return False, "已中止"

        elapsed = time.time() - start
        p = get_pose()
        code = 0
        try:
            code = int(get_nav_status() if callable(get_nav_status) else 0)
        except Exception:
            code = 0

        # 精确：平面+朝向
        if require_yaw and elapsed >= 0.8 and _near(p, x, y, theta, True, near_tol, yaw_tol):
            cancel_goal()
            prog("done", "yaw_aligned")
            return True, "已到达（含朝向）"

        # Nav2 SUCCEEDED：无朝向要求时直接认；有朝向则须过近邻
        if code == 4:
            if not require_yaw or _near(p, x, y, theta, True, near_tol, yaw_tol):
                cancel_goal()
                prog("done", "nav_status_4")
                return True, "已到达"
            if int(elapsed) % 3 == 0:
                prog("wait", "ignore_stale_succeeded")

        if code == 5:
            # 外部 cancel：若本轮 abort_check 未置位，可能是重发前 Cancel；当 aborted 才真停
            if aborted():
                prog("cancelled", "")
                return False, "已取消"

        if code == 6:
            # 对齐普维：规划/执行失败不立刻结案，超时内重发继续试
            if float(resend_on_abort_s) > 0 and (time.time() - last_resend) >= float(resend_on_abort_s):
                prog("resend", "nav_aborted")
                if send_goal(x, y, theta):
                    last_resend = time.time()
                else:
                    time.sleep(poll)
            # 否则继续等下一轮

        # XY 近邻兜底（航点默认开）
        if allow_near and not require_yaw and _near(p, x, y, None, False, near_tol):
            cancel_goal()
            prog("done", "near_xy")
            return True, "已靠近目标"

        # 明显移动却不靠近 → 疑似丢定位（默认关闭）
        if (
            progress_abort
            and allow_near
            and not require_yaw
            and elapsed >= float(progress_abort_after_s)
            and start_pose
            and p
        ):
            moved = math.hypot(p["x"] - start_pose["x"], p["y"] - start_pose["y"])
            dist0 = math.hypot(start_pose["x"] - x, start_pose["y"] - y)
            dist1 = math.hypot(p["x"] - x, p["y"] - y)
            if moved >= float(progress_abort_moved_m) and dist1 > dist0 - 0.15:
                cancel_goal()
                msg = "progress abort moved=%.2f dist=%.2f->%.2f" % (moved, dist0, dist1)
                prog("failed", msg)
                return False, "定位偏离航点方向，请重设初始位姿"

        time.sleep(poll)

    cancel_goal()
    prog("timeout", "")
    return False, "导航超时"
