# ROS 2 中文语音合成

`tts_node` 在进程启动时加载 AISHELL3，并在之后的请求间复用模型。文字输入为 `/tts/text`（`std_msgs/msg/String`），每条消息最多 300 个字符。音频输出为 `/tts/audio`（`std_msgs/msg/UInt8MultiArray`），每条消息包含完整的 PCM 16 位单声道 WAV。播放程序可以订阅该话题。

## 构建与启动

在 `robot_ros_humble` 容器中执行。如果 ASR 已按其运行说明安装了 `/opt/asr-venv`，可直接复用。如果尚未创建这个环境，先执行以下命令。

```bash
cd /home/ws/modules/tts
python3 -m venv --without-pip --system-site-packages /opt/asr-venv
python3 -m pip install --target /opt/asr-venv/lib/python3.10/site-packages -r requirements.txt
```

```bash
cd /home/ws/modules/tts
source /opt/ros/humble/setup.bash
bash /home/ws/scripts/build_overlay.sh
source /home/ws/scripts/overlay.bash
source /opt/asr-venv/bin/activate
export ROS_DOMAIN_ID=20
ros2 run tts_node tts_node
```

支持启动参数 `model_dir`、`speaker`（默认 10）和 `num_threads`（默认 2）。模型默认从 `/home/ws/data/models/tts/vits-icefall-zh-aishell3` 加载。

在同一 ROS 域发布测试文本。

```bash
ros2 topic pub --once /tts/text std_msgs/msg/String "{data: '已到达充电点。'}"
```

如果只想在宿主机试听，可以直接合成 WAV 后播放。

```bash
cd /home/jetson/robot
modules/asr/.venv/bin/python modules/tts/scripts/synthesize.py '已到达充电点。'
pw-play modules/tts/demo.wav
```
