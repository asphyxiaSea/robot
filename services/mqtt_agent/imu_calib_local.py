# -*- coding: utf-8 -*-
"""LPMS-IG2 校正封装（调试台 / 与 stack 同源 shell）。

服务（真机已验）：
- /imu/ig2/calibrate_gyroscope  std_srvs/Trigger  静止≥约4s 陀螺零偏
- /imu/ig2/reset_heading        std_srvs/Trigger  航向置零（影响喂给 base_node 的 yaw）
- /imu/ig2/enable_gyro_autocalibration  std_srvs/SetBool

硬约束：不隐式启 IMU；服务不在则明确失败。磁力软/硬铁不在此（需 LpmsControl）。
"""
from __future__ import print_function

import os
import re

GYRO_SRV = os.environ.get(
    "XDZS_IMU_GYRO_CALIB_SRV", "/imu/ig2/calibrate_gyroscope"
)
HEADING_SRV = os.environ.get(
    "XDZS_IMU_RESET_HEADING_SRV", "/imu/ig2/reset_heading"
)
AUTOCAL_SRV = os.environ.get(
    "XDZS_IMU_GYRO_AUTOCAL_SRV", "/imu/ig2/enable_gyro_autocalibration"
)


def _run(script, timeout):
    from stack_local import ENV_PREFIX, _run_shell

    return _run_shell(ENV_PREFIX + script, timeout)


def _parse_trigger(out):
    text = str(out or "")
    # ros2 service call 典型：success=True  / success=False
    m = re.search(r"success[=:\s]+(True|False|true|false)", text)
    if m:
        ok = m.group(1).lower() == "true"
        msg_m = re.search(r"message[=:\s]+['\"]?([^'\"\n]+)", text)
        return ok, (msg_m.group(1).strip() if msg_m else text[-200:])
    if "Service not found" in text or "does not exist" in text:
        return False, "service_not_found"
    if "timeout" in text.lower():
        return False, "timeout"
    # 无明确 success 时保守：看 exit 痕迹
    if "True" in text and "success" in text.lower():
        return True, text[-200:]
    return False, text[-240:] or "no_output"


def calibrate_gyroscope():
    """静止陀螺零偏校正（约 4s+）。返回 (ok, msg)。"""
    script = (
        "timeout 25 ros2 service call %s std_srvs/srv/Trigger '{}' "
        "2>&1 | tee /tmp/imu_gyro_calib.log; echo EXIT:$?\n"
        % GYRO_SRV
    )
    ok_sh, out = _run(script, 35)
    ok, msg = _parse_trigger(out)
    if not ok_sh and not ok:
        return False, msg or str(out)[:200]
    return ok, msg


def reset_heading():
    """航向置零。会影响 /imu/data → base_node 航向；调用方须提示用户。"""
    script = (
        "timeout 12 ros2 service call %s std_srvs/srv/Trigger '{}' "
        "2>&1 | tee /tmp/imu_reset_heading.log; echo EXIT:$?\n"
        % HEADING_SRV
    )
    ok_sh, out = _run(script, 20)
    ok, msg = _parse_trigger(out)
    if not ok_sh and not ok:
        return False, msg or str(out)[:200]
    return ok, msg


def set_gyro_autocalibration(enabled):
    """开关驱动内陀螺自动零偏。"""
    flag = "true" if enabled in (True, 1, "1", "true", "TRUE", "yes", "on") else "false"
    script = (
        "timeout 12 ros2 service call %s std_srvs/srv/SetBool "
        "\"{data: %s}\" 2>&1 | tee /tmp/imu_gyro_autocal.log; echo EXIT:$?\n"
        % (AUTOCAL_SRV, flag)
    )
    ok_sh, out = _run(script, 20)
    ok, msg = _parse_trigger(out)
    # SetBool 也有 success 字段
    if not ok_sh and not ok:
        return False, msg or str(out)[:200]
    return ok, msg


def status_hint():
    """只读提示：服务名（供 UI）。"""
    return {
        "gyroCalibService": GYRO_SRV,
        "resetHeadingService": HEADING_SRV,
        "gyroAutocalService": AUTOCAL_SRV,
        "gyroCalibHint": "车辆静止约 4 秒以上再点；校正中勿晃车",
        "resetHeadingHint": "将当前航向视为 0°，会影响里程计航向；导航中慎用",
    }
