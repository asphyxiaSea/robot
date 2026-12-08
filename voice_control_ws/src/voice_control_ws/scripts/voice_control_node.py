#!/usr/bin/env python3
"""Run the voice workflow and dispatch validated requests to ROS 2."""

from concurrent.futures import ThreadPoolExecutor
from functools import partial
from math import isfinite, radians
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import BackUp, DriveOnHeading, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from std_msgs.msg import Float32, Float32MultiArray, String

from voice_workflow.graph import build_workflow
from voice_workflow.nodes.tools.basic_control import drive, get_status, rotate, set_lights


class VoiceControl(Node):
    def __init__(self):
        super().__init__("voice_control")
        self.declare_parameter("ollama_url", "http://127.0.0.1:11434")
        self.declare_parameter("model", "qwen3:4b")
        self.declare_parameter("enable_motion", False)
        self.graph = build_workflow(
            self.get_parameter("ollama_url").value, self.get_parameter("model").value,
        )
        self.executor_worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.discard_pending = False
        self.confirmation = None
        self.goal_future = None
        self.goal_handle = None
        self.cancel_requested = False
        self.telemetry = {}
        self.light_state = None
        self.busy_actions = {}

        self.speech = self.create_publisher(String, "/tts/text", 5)
        self.lights = self.create_publisher(Float32MultiArray, "/ugv/led_ctrl", 5)
        self.create_subscription(String, "/asr/text", self.on_text, 1)
        self.create_subscription(Float32, "/voltage", self.on_voltage, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, "/odom", partial(self.mark_recent, "odom"), qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", partial(self.mark_recent, "amcl"),
            qos_profile_sensor_data,
        )
        self.forward = ActionClient(self, DriveOnHeading, "/drive_on_heading")
        self.backward = ActionClient(self, BackUp, "/backup")
        self.spin_action = ActionClient(self, Spin, "/spin")
        for action_name in (
            "navigate_to_pose", "navigate_through_poses", "follow_waypoints",
            "follow_path", "drive_on_heading", "backup", "spin",
        ):
            self.create_subscription(
                GoalStatusArray, f"/{action_name}/_action/status",
                partial(self.on_action_status, action_name), qos_profile_action_status_default,
            )
        self.create_timer(0.1, self.tick)
        self.get_logger().info("Voice workflow ready")

    def say(self, text):
        self.speech.publish(String(data=text))

    def on_action_status(self, name, message):
        active = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        self.busy_actions[name] = any(goal.status in active for goal in message.status_list)

    def on_voltage(self, message):
        if isfinite(message.data) and message.data > 0:
            self.telemetry["voltage"] = (monotonic(), message.data)
        else:
            self.telemetry.pop("voltage", None)

    def mark_recent(self, name, _message):
        self.telemetry[name] = (monotonic(), True)

    def recent(self, name):
        sample = self.telemetry.get(name)
        return sample[1] if sample and monotonic() - sample[0] <= 5 else None

    def on_text(self, message):
        text = " ".join(message.data.split()).rstrip("。！!?？")
        if not 0 < len(text) <= 300:
            return
        if text in {"停止", "停下", "取消动作", "取消执行"}:
            self.stop()
        elif text == "确认执行":
            self.confirm()
        elif self.pending is None:
            self.confirmation = None
            self.discard_pending = False
            self.pending = self.executor_worker.submit(self.graph.invoke, {"text": text})
        else:
            self.get_logger().info("Ignored overlapping speech input")

    def tick(self):
        if self.confirmation and monotonic() >= self.confirmation[1]:
            self.confirmation = None
        if self.pending is None or not self.pending.done():
            return
        pending, self.pending = self.pending, None
        if self.discard_pending:
            return
        try:
            result = pending.result()
            command = result.get("command")
            if command is None:
                self.say(result["reply"])
            else:
                self.dispatch(command)
        except Exception as exc:
            self.get_logger().error(f"Voice workflow failed: {exc}")
            self.say("语音指令处理暂时不可用。")

    def dispatch(self, command):
        if isinstance(command, get_status):
            voltage = self.recent("voltage")
            battery = f"电池电压 {voltage:.1f} 伏" if voltage is not None else "暂无近期电压数据"
            odom = "有" if self.recent("odom") else "没有"
            pose = "有" if self.recent("amcl") else "没有"
            self.say(f"{battery}。里程计{odom}近期数据，定位{pose}近期数据。")
        elif isinstance(command, set_lights):
            self.set_lights(command)
        elif not self.get_parameter("enable_motion").value:
            self.say(f"动作预演：{self.describe(command)}。")
        elif self.goal_future is not None or self.goal_handle is not None:
            self.say("语音动作正在执行，请先等待或取消。")
        else:
            self.confirmation = (command, monotonic() + 15)
            self.say(f"准备{self.describe(command)}，请口头确认。")

    def set_lights(self, command):
        if not self.lights.get_subscription_count():
            self.say("灯光控制接口未连接。")
            return
        level = float(command.enabled)
        if command.side == "both":
            levels = [level, level]
        elif self.light_state is None:
            self.say("请先统一开灯或关灯，再单独设置一侧。")
            return
        else:
            levels = self.light_state.copy()
            levels[int(command.side == "right")] = level
        self.lights.publish(Float32MultiArray(data=levels))
        self.light_state = levels
        self.say("已发送灯光指令。")

    @staticmethod
    def describe(command):
        if isinstance(command, drive):
            direction = "前进" if command.direction == "forward" else "后退"
            return f"{direction}{command.meters * 100:g}厘米"
        direction = "左转" if command.direction == "left" else "右转"
        return f"{direction}{command.degrees:g}度"

    def confirm(self):
        confirmation, self.confirmation = self.confirmation, None
        if confirmation is None or monotonic() >= confirmation[1]:
            self.say("当前没有待确认的动作。")
            return
        if not self.get_parameter("enable_motion").value:
            self.say("语音移动功能未启用。")
            return
        if any(self.busy_actions.values()):
            self.say("Nav2 正在执行其他动作，语音动作未发送。")
            return
        if not self.recent("odom"):
            self.say("里程计没有近期数据，动作未发送。")
            return

        command = confirmation[0]
        if isinstance(command, drive):
            if command.direction == "forward":
                client, goal = self.forward, DriveOnHeading.Goal()
            else:
                client, goal = self.backward, BackUp.Goal()
            goal.target.x = command.meters
            goal.speed = 0.1
        else:
            client, goal = self.spin_action, Spin.Goal()
            goal.target_yaw = radians(command.degrees) * (1 if command.direction == "left" else -1)
        if not client.server_is_ready():
            self.say("Nav2 动作接口未就绪。")
            return

        goal.time_allowance.sec = 10
        self.cancel_requested = False
        self.goal_future = client.send_goal_async(goal)
        self.goal_future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.goal_future = None
        try:
            handle = future.result()
            if not handle.accepted:
                self.say("Nav2 拒绝了动作。")
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.on_goal_result)
            if self.cancel_requested:
                self.cancel_active()
            else:
                self.say("Nav2 已接受动作。")
        except Exception as exc:
            self.get_logger().error(f"Could not get Nav2 goal response: {exc}")
            self.say("未能确认 Nav2 是否收到目标。")

    def on_goal_result(self, future):
        self.goal_handle = None
        try:
            status = future.result().status
            reply = {
                GoalStatus.STATUS_SUCCEEDED: "动作已完成。",
                GoalStatus.STATUS_CANCELED: "动作已取消。",
            }.get(status, "Nav2 未能完成动作。")
        except Exception as exc:
            self.get_logger().error(f"Could not get Nav2 result: {exc}")
            reply = "未收到 Nav2 动作结果。"
        self.say(reply)

    def stop(self):
        had_pending = self.confirmation is not None or self.pending is not None
        self.confirmation = None
        self.discard_pending = True
        if self.goal_handle is not None:
            self.cancel_active()
        elif self.goal_future is not None:
            self.cancel_requested = True
            self.say("正在等待 Nav2 回应，收到后会立即请求取消。")
        elif had_pending:
            self.say("已撤销待执行的语音指令。")
        else:
            self.say("当前没有语音发起的动作。")

    def cancel_active(self):
        self.goal_handle.cancel_goal_async().add_done_callback(self.on_cancel_response)

    def on_cancel_response(self, future):
        try:
            if not future.result().goals_canceling:
                self.say("Nav2 未接受取消请求。")
        except Exception as exc:
            self.get_logger().error(f"Nav2 cancellation failed: {exc}")
            self.say("Nav2 取消请求失败。")


def main():
    rclpy.init()
    node = None
    try:
        node = VoiceControl()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.executor_worker.shutdown(wait=True, cancel_futures=True)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
