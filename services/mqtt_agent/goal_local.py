# -*- coding: utf-8 -*-
"""Agent 侧单点导航入口：优先 import 仓内 nav_exec.goal_exec。"""
from __future__ import print_function

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_CANDIDATES = [
    os.path.join(_HERE, "nav_exec"),
    os.path.join(os.path.dirname(_HERE), "nav_exec"),
    "/home/ws/xdzs_onboard/current/nav_exec",
    "/home/ws/xdzs_onboard/nav_exec",
]
for p in _CANDIDATES:
    if os.path.isdir(p):
        parent = os.path.dirname(p) if os.path.basename(p) == "nav_exec" else p
        if parent not in sys.path:
            sys.path.insert(0, parent)

try:
    from nav_exec.goal_exec import navigate_to_pose_and_wait  # noqa: F401
except Exception:
    try:
        sys.path.insert(0, _HERE)
        from goal_exec import navigate_to_pose_and_wait  # type: ignore  # noqa: F401
    except Exception:
        navigate_to_pose_and_wait = None


def available():
    return callable(navigate_to_pose_and_wait)
