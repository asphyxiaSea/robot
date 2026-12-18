# -*- coding: utf-8 -*-
"""返航辅助：有来时轨迹则倒序途经点回走近泊位，再交 dock。"""
from __future__ import print_function


def follow_reverse_trace(
    get_pose,
    send_goal,
    cancel_goal,
    get_nav_status,
    home,
    abort_check=None,
    near_tol=0.35,
    timeout_s_per_wp=120.0,
    progress=None,
):
    """若轨迹够用则倒序导航；返回 (attempted, ok, msg)。"""
    try:
        from path_trace import reverse_waypoints, count
    except Exception as e:
        return False, False, "path_trace missing: %s" % e

    if count() < 3:
        return False, False, "trace too short"

    cur = None
    try:
        cur = get_pose()
    except Exception:
        cur = None
    wps = reverse_waypoints(current=cur, home=home, min_points=3)
    if len(wps) < 2:
        return False, False, "reverse wps insufficient"

    navigate_to_pose_and_wait = None
    try:
        from goal_local import navigate_to_pose_and_wait as _nav, available as _avail

        if _avail():
            navigate_to_pose_and_wait = _nav
    except Exception:
        navigate_to_pose_and_wait = None
    if navigate_to_pose_and_wait is None:
        try:
            from nav_exec.goal_exec import navigate_to_pose_and_wait as _nav2

            navigate_to_pose_and_wait = _nav2
        except Exception as e:
            return False, False, "goal_exec missing: %s" % e

    def aborted():
        return callable(abort_check) and bool(abort_check())

    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    prog("trace_return", "wps=%s" % len(wps))
    for i, wp in enumerate(wps):
        if aborted():
            try:
                cancel_goal()
            except Exception:
                pass
            return True, False, "已中止"
        try:
            x = float(wp["x"])
            y = float(wp["y"])
            th = float(wp.get("theta") or 0.0)
        except Exception:
            continue
        prog("trace_wp", "%s/%s" % (i + 1, len(wps)))
        ok, msg = navigate_to_pose_and_wait(
            get_pose,
            send_goal,
            cancel_goal,
            x,
            y,
            th,
            timeout_s=float(timeout_s_per_wp),
            near_tol=float(near_tol),
            allow_near=True,
            require_yaw=False,
            get_nav_status=get_nav_status,
            abort_check=abort_check,
        )
        if aborted():
            return True, False, "已中止"
        if not ok:
            return True, False, msg or ("trace wp %s fail" % i)
    return True, True, "trace ok"
