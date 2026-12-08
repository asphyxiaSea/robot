"""Validated tool schemas for robot control."""

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field


class Tool(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class get_status(Tool):
    """查询机器人、电池电压、里程计和定位的最新状态。"""


class drive(Tool):
    """向前或向后移动，必须由用户明确给出距离。"""

    direction: Literal["forward", "backward"]
    meters: float = Field(ge=0.05, le=0.5, allow_inf_nan=False)


class rotate(Tool):
    """原地左转或右转，必须由用户明确给出角度。"""

    direction: Literal["left", "right"]
    degrees: float = Field(ge=5, le=90, allow_inf_nan=False)


class set_lights(Tool):
    """打开或关闭车身灯光。"""

    enabled: bool
    side: Literal["both", "left", "right"] = "both"


TOOLS = {tool.__name__: tool for tool in (get_status, drive, rotate, set_lights)}
