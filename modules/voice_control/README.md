# ROS 2 语音控制

`voice_control_node` 订阅 `/asr/text`。LangGraph 用本机 Ollama 选择工具并校验参数，ROS 2 执行器调用现场接口，将实际结果发布到 `/tts/text`。可以用文字直接测试，也可以接现有 ASR 和 TTS 节点。

| 口令示例 | ROS 2 行为 |
| --- | --- |
| 现在电压多少 | 读取 `/voltage`、`/odom` 和 `/amcl_pose` 的近期状态 |
| 打开车灯 | 向 `/ugv/led_ctrl` 发布灯光设置 |
| 前进二十厘米 | 使用 Nav2 `/drive_on_heading` |
| 后退十厘米 | 使用 Nav2 `/backup` |
| 向左转三十度 | 使用 Nav2 `/spin` |
| 停止 | 撤销待确认的指令，或取消语音节点自己的 Nav2 目标 |

移动默认预演。启用移动后，明确距离或角度，听到待确认提示后在 15 秒内说「确认执行」。移动限 5–50 厘米、0.1 米/秒，转向限 5–90 度。执行前需收到近期里程计，且 Nav2 动作接口可用并没有正在执行的已知目标。

## 代码结构

功能包的入口和工作流位于 `../../robot_ws/src/voice_control/src/voice_control_ws/scripts/`。

```text
voice_control_node.py              # ROS 2 话题、确认流程和 Nav2 action
voice_workflow/
├── graph.py                       # 编排识别意图和校验两个步骤
├── state.py                       # 单次请求的状态定义
└── nodes/
    ├── llm_node.py                # 提示词和 Ollama 工具选择
    ├── tool_node.py               # 校验工具名和参数
    └── tools/
        └── basic_control.py       # 状态、灯光、移动和转向的工具定义
```

## 构建和启动

在项目挂载到 `/home/ws` 的 `robot_ros_humble` 容器执行，沿用已安装依赖的虚拟环境。

```bash
docker exec -it robot_ros_humble bash
source /opt/ros/humble/setup.bash
cd /home/ws/modules/voice_control
bash /home/ws/scripts/build_overlay.sh
source /home/ws/scripts/overlay.bash
source /home/ws/modules/voice_control/.venv/bin/activate
export ROS_DOMAIN_ID=20
ros2 run voice_control_ws voice_control_node
```

首轮用 `ros2 topic echo /tts/text` 查看回复，再在同一 ROS 域发布测试文本。

```bash
ros2 topic pub --once /asr/text std_msgs/msg/String "{data: '现在电压多少？'}"
```

确认现场条件后，可在启动命令末尾加 `--ros-args -p enable_motion:=true` 启用移动。模型和服务地址可用 `model`、`ollama_url` 指定。默认连接宿主机 `http://127.0.0.1:11434` 上的 `qwen3:4b`。
