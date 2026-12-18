# -*- coding: utf-8 -*-
"""Agent 侧对接入口：优先 import 仓内 nav_exec.dock_exec。"""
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
    if os.path.isdir(p) and p not in sys.path:
        sys.path.insert(0, os.path.dirname(p) if os.path.basename(p) == "nav_exec" else p)
        # nav_exec 作为包：父目录进 path
        parent = os.path.dirname(p) if os.path.basename(p) == "nav_exec" else p
        if parent not in sys.path:
            sys.path.insert(0, parent)

try:
    from nav_exec.dock_exec import dock_to_pose  # noqa: F401
except Exception:
    # 兜底：同目录扁平
    try:
        sys.path.insert(0, _HERE)
        from dock_exec import dock_to_pose  # type: ignore  # noqa: F401
    except Exception:
        dock_to_pose = None


def available():
    return callable(dock_to_pose)
