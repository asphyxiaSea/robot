import os

_AGENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

NAV_STATUS_TEXT = {
    1: "已接受",
    2: "导航中",
    3: "取消中",
    4: "到达目标",
    5: "已取消",
    6: "导航失败",
}

