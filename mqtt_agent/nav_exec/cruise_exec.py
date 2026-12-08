# -*- coding: utf-8 -*-
"""机载巡航整段 SM：航点序列 + 可选末尾 dock（对齐普维「计划含回充」）。

平台一次下发 startCruise（含 autoReturnHome/home）；到点发 event；
waitAction 时阻塞至 continue/abort/超时跳过；末尾机载对接，不依赖 Java finally。
"""
from __future__ import print_function

import time

try:
    from nav_exec.goal_exec import navigate_to_pose_and_wait
except Exception:
    from goal_exec import navigate_to_pose_and_wait  # type: ignore


def run_cruise(
    waypoints,
    get_pose,
    send_goal,
    cancel_goal,
    get_nav_status,
    on_event,
    wait_continue,
    timeout_s_per_wp=1800.0,
    near_tol=0.30,
    progress=None,
    abort_check=None,
    pause_check=None,
    auto_return=False,
    home=None,
    dock_fn=None,
    start_index=0,
):
    """执行整段巡航（可含返航对接）。

    waypoints: list[dict] keys: x,y,theta?,name?,pauseMs?,waitAction?
    on_event(kind, index, wp, msg) -> None
      kind: arrived|need_action|action_skipped|paused|returning|done|failed
    wait_continue(index) -> bool  True=继续；False=中止
      （超时跳过由 Agent 在 wait_continue 内返回 True 并自行 emit action_skipped）
    auto_return + home + dock_fn: 航点成功后机载对接泊位
    start_index: 边缘快照续跑时从该下标开始（含）；>=len 且 auto_return 则只跑 dock
    """
    if not waypoints:
        return False, "航点为空"

    def aborted():
        return callable(abort_check) and bool(abort_check())

    def paused():
        return callable(pause_check) and bool(pause_check())

    def emit(kind, index, wp, msg=""):
        if callable(on_event):
            try:
                on_event(kind, index, wp, msg)
            except Exception:
                pass

    n = len(waypoints)
    try:
        i = int(start_index or 0)
    except Exception:
        i = 0
    if i < 0:
        i = 0
    # 快照停在 returning：航点已完成，直接对接（index=-1 表示返航段）
    if i >= n:
        if auto_return and isinstance(home, dict) and callable(dock_fn):
            if aborted():
                emit("failed", -1, home, "已中止")
                return False, "已中止"
            emit("returning", -1, home, "dock")
            try:
                dok, dmsg = dock_fn(home)
            except Exception as e:
                emit("failed", -1, home, "对接异常: %s" % e)
                return False, "返航对接失败"
            if aborted():
                emit("failed", -1, home, "已中止")
                return False, "已中止"
            if not dok:
                emit("failed", -1, home, dmsg or "返航对接失败")
                return False, dmsg or "返航对接失败"
            emit("done", n - 1, waypoints[-1] if waypoints else None, "ok")
            return True, "巡航完成"
        emit("done", n - 1, waypoints[-1] if waypoints else None, "resume past end")
        return True, "巡航完成"

    while i < n:
        if aborted():
            cancel_goal()
            emit("failed", i, waypoints[i] if i < n else None, "已中止")
            return False, "已中止"

        # 暂停：挂起，不推进下标；paused 事件只发一次
        if paused() and not aborted():
            emit("paused", i, waypoints[i], "")
            while paused() and not aborted():
                time.sleep(0.2)
        if aborted():
            cancel_goal()
            emit("failed", i, waypoints[i], "已中止")
            return False, "已中止"

        wp = waypoints[i] or {}
        try:
            x = float(wp.get("x") if wp.get("x") is not None else 0.0)
            y = float(wp.get("y") if wp.get("y") is not None else 0.0)
            theta = float(wp.get("theta") if wp.get("theta") is not None else 0.0)
        except Exception:
            emit("failed", i, wp, "航点数据无效")
            return False, "航点%s数据无效" % i

        # 快照游标：开跑本航点即记下标，中途崩溃可从本点续
        emit("navigating", i, wp, "")

        ok, msg = navigate_to_pose_and_wait(
            get_pose,
            send_goal,
            cancel_goal,
            x,
            y,
            theta,
            timeout_s=float(timeout_s_per_wp),
            near_tol=float(near_tol),
            allow_near=True,
            require_yaw=False,
            progress_abort=False,
            get_nav_status=get_nav_status,
            progress=progress,
            abort_check=lambda: aborted() or paused(),
        )

        if aborted():
            emit("failed", i, wp, "已中止")
            return False, "已中止"
        if paused():
            continue
        if not ok:
            emit("failed", i, wp, msg or "导航失败")
            return False, msg or ("航点%s导航失败" % i)

        emit("arrived", i, wp, msg or "已到达")

        wait_action = wp.get("waitAction") in (True, 1, "1", "true", "TRUE", "yes")
        if wait_action:
            emit("need_action", i, wp, "")
            if not callable(wait_continue) or not wait_continue(i):
                emit("failed", i, wp, "航点动作等待已中止")
                return False, "航点动作等待已中止"
            if aborted():
                emit("failed", i, wp, "已中止")
                return False, "已中止"

        pause_ms = 0
        try:
            pause_ms = int(wp.get("pauseMs") if wp.get("pauseMs") is not None else (wp.get("pauseDuration") or 0))
        except Exception:
            pause_ms = 0
        if pause_ms > 0:
            deadline = time.time() + pause_ms / 1000.0
            while time.time() < deadline:
                if aborted():
                    emit("failed", i, wp, "已中止")
                    return False, "已中止"
                while paused() and not aborted():
                    time.sleep(0.2)
                time.sleep(0.05)

        i += 1

    # 末尾返航：写在计划里，不依赖平台 finally。
    # index=-1 表示返航段，避免平台/前端把对接失败误报成「点位1导航失败」
    if auto_return and isinstance(home, dict) and callable(dock_fn):
        if aborted():
            emit("failed", -1, home, "已中止")
            return False, "已中止"
        emit("returning", -1, home, "dock")
        try:
            dok, dmsg = dock_fn(home)
        except Exception as e:
            emit("failed", -1, home, "对接异常: %s" % e)
            return False, "返航对接失败"
        if aborted():
            emit("failed", -1, home, "已中止")
            return False, "已中止"
        if not dok:
            emit("failed", -1, home, dmsg or "返航对接失败")
            return False, dmsg or "返航对接失败"

    emit("done", n - 1, waypoints[-1] if waypoints else None, "ok")
    return True, "巡航完成"
