# Jetson 机器人 ROS 2 节点使用手册

## 运行环境和节点清单

本文命令以项目位于 Jetson 的 `/home/jetson/robot` 为例。现有 `robot_ros_humble` 容器使用 host 网络，项目目录在容器内挂载为 `/home/ws`。接入现场机器人使用 `ROS_DOMAIN_ID=20`。各节点以前台命令启动，每个节点使用一个终端。

| 功能 | 包名 / 可执行名 | 运行位置 | 输入 → 输出 |
| --- | --- | --- | --- |
| 中文语音识别 | `asr_node / asr_node` | Humble 容器 | `/asr/audio` → `/asr/text` |
| 语音控制 | `voice_control_ws / voice_control_node` | Humble 容器 | `/asr/text` → ROS 2 工具调用、`/tts/text` |
| 中文语音合成 | `tts_node / tts_node` | Humble 容器 | `/tts/text` → `/tts/audio` |
| 海康相机 | `hik_camera / hik_camera_node` | Jetson 宿主机 Jazzy | JPEG 预览文件 → `/camera/hik_front/image_raw/compressed` |
| 单目深度估计 | `depth_estimation / depth_node` | Jetson 宿主机 Jazzy | 相机压缩图 → `/camera/hik_front/depth/image_raw` |

## 语音链路

```text
录音程序 → /asr/audio → ASR → /asr/text → 语音控制
                                          ├─ ROS 2 状态、灯光、Nav2
                                          └─ /tts/text → TTS → /tts/audio → 播放程序
```

### 准备模型与依赖

容器需有 ROS 2 Humble、Python 3.10 和 `colcon`。Ollama 在宿主机运行，提前准备 `qwen3:4b`；容器内的语音控制节点默认访问 `http://127.0.0.1:11434`。

模型和虚拟环境由部署机单独准备。下表路径相对于项目根目录，在容器中以 `/home/ws/` 为前缀。

| 模型 | 预期位置 |
| --- | --- |
| SenseVoice INT8 | `asr_ws/models/sensevoice/`，至少包含 `model.int8.onnx` 和 `tokens.txt` |
| AISHELL3 中文语音合成 | `tts_ws/models/vits-icefall-zh-aishell3/`，保留解压后的 ONNX、词典、tokens 和发音规则 |

从 Jetson 进入容器。以下依赖安装和构建在首次使用时执行，修改代码后重新构建对应工作区。

```bash
docker exec -it robot_ros_humble bash
source /opt/ros/humble/setup.bash

python3 -m venv --without-pip --system-site-packages /opt/asr-venv
python3 -m pip install --target /opt/asr-venv/lib/python3.10/site-packages \
  -r /home/ws/asr_ws/requirements.txt -r /home/ws/tts_ws/requirements.txt

python3 -m venv --without-pip --system-site-packages /home/ws/voice_control_ws/.venv
python3 -m pip install --target /home/ws/voice_control_ws/.venv/lib/python3.10/site-packages \
  -r /home/ws/voice_control_ws/requirements.txt

for ws in asr_ws tts_ws voice_control_ws; do
  (cd "/home/ws/$ws" && colcon build) || break
done
```

### 启动节点

每个终端先进入容器并加载 Humble。

```bash
docker exec -it robot_ros_humble bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
```

ASR 终端执行以下命令。看到 `SenseVoice ready` 后可发送音频。

```bash
source /home/ws/asr_ws/install/setup.bash
source /opt/asr-venv/bin/activate
ros2 run asr_node asr_node
```

语音控制终端执行以下命令。默认预演移动，状态查询和灯光指令可以直接执行。

```bash
source /home/ws/voice_control_ws/install/setup.bash
source /home/ws/voice_control_ws/.venv/bin/activate
ros2 run voice_control_ws voice_control_node
```

TTS 终端执行以下命令。看到 `AISHELL3 ready` 后可发送文字。

```bash
source /home/ws/tts_ws/install/setup.bash
source /opt/asr-venv/bin/activate
ros2 run tts_node tts_node
```

| 话题 | 消息类型 | 内容 |
| --- | --- | --- |
| `/asr/audio` | `std_msgs/msg/UInt8MultiArray` | 完整 WAV 的原始字节，单条最多 4 MiB、30 秒，推荐 16 kHz 单声道 |
| `/asr/text` | `std_msgs/msg/String` | ASR 转写结果 |
| `/tts/text` | `std_msgs/msg/String` | 待播报的文字，单条最多 300 字符 |
| `/tts/audio` | `std_msgs/msg/UInt8MultiArray` | 完整的 PCM 16 位单声道 WAV |

ASR 可用 `model_dir`、`language`、`num_threads` 设置模型目录、识别语言和推理线程。TTS 可用 `model_dir`、`speaker`、`num_threads` 设置模型目录、音色和推理线程。语音控制可用 `ollama_url`、`model`、`enable_motion` 配置。启动时以 `--ros-args -p 参数名:=值` 传入。

### 快速验证

在同一 ROS 域，一个终端观察语音反馈，另一个终端模拟 ASR 的转写结果。

```bash
ros2 topic echo /tts/text
```

```bash
ros2 topic pub --once /asr/text std_msgs/msg/String "{data: '现在电池电压是多少？'}"
```

语音节点读取 `/voltage`、`/odom` 和 `/amcl_pose` 的近期数据。测试时可参考实际电压，驱动未运行时会回复暂无数据。说「前进二十厘米」可测试预演。如需实车动作，启动时加 `--ros-args -p enable_motion:=true`。节点会先复述动作，收到「确认执行」后才向 Nav2 发送目标。「停止」会撤销待确认指令或取消语音节点自己的目标。

独立测试 TTS 时，先运行 `ros2 topic echo --once --field layout /tts/audio std_msgs/msg/UInt8MultiArray` 等待一条 WAV 消息，再发布一句话。

```bash
ros2 topic pub --once /tts/text std_msgs/msg/String "{data: '这是中文语音合成测试。'}"
```

现有 ASR 和 TTS 节点处理的是 ROS 消息。现场收音需由录音程序向 `/asr/audio` 发送 WAV，扬声器播报需由播放程序订阅 `/tts/audio`。可先用 [ASR 样例脚本](../asr_ws/scripts/test_asr.py) 和 [TTS 独立试听命令](../tts_ws/README.md) 分别排查模型和音频设备。

### 用 WAV 验证 ASR 话题

在容器的同一 ROS 域运行 `ros2 topic echo /asr/text`。在另一个已加载 Humble 环境的容器终端，把下面的文件路径替换成容器内实际可读的 WAV 路径后执行。

```bash
python3 - /home/ws/asr_ws/models/sensevoice/test_wavs/zh.wav <<'PY_WAV'
from array import array
from pathlib import Path
import sys
from time import monotonic

import rclpy
from std_msgs.msg import UInt8MultiArray

audio = Path(sys.argv[1]).read_bytes()
rclpy.init()
node = rclpy.create_node("asr_wav_check")
publisher = node.create_publisher(UInt8MultiArray, "/asr/audio", 1)
try:
    deadline = monotonic() + 10
    while not publisher.get_subscription_count():
        if monotonic() >= deadline:
            raise SystemExit("未发现 ASR 节点，请检查启动日志和 ROS_DOMAIN_ID")
        rclpy.spin_once(node, timeout_sec=0.1)
    publisher.publish(UInt8MultiArray(data=array("B", audio)))
    rclpy.spin_once(node, timeout_sec=1)
finally:
    node.destroy_node()
    rclpy.shutdown()
PY_WAV
```

## 相机和深度链路

建议把相机与深度节点一起运行在 Jetson 宿主机的 Jazzy 环境中。跨宿主机 Jazzy 和容器 Humble 的 UDP 数据测试曾收到深度图，复测出现过 DDS 反序列化错误，同版本链路更适合现场使用。

相机节点读取已有海康 MVS 采集生成的 `/tmp/xdzs_hik_stream/hik_front.preview.jpg`。先通过现有平台启动 `hik_front` 推流，使文件持续更新。节点会跳过超过两秒的预览，使用 `preview_path` 参数可指定其他预览路径。深度节点使用 Python 3.12 的 `depth_ws/.venv`，环境需有可用的 PyTorch、TorchVision、OpenCV、NumPy 和 ROS Python 依赖。若在新 Jetson 上重建环境，PyTorch 应与该机 JetPack/CUDA 匹配；已有环境使用 `--system-site-packages` 访问 ROS 所需的系统 Python 依赖。

深度模型默认读取 `depth_ws/metric_depth/checkpoints/depth_anything_v2_metric_hypersim_vits.pth`，使用 **Hypersim ViT-S 米制模型**。上游模型下载信息见 [Depth Anything V2 米制模型说明](https://github.com/DepthAnything/Depth-Anything-V2/tree/main/metric_depth#pre-trained-models)。

### 构建与启动

相机终端在宿主机执行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=20
cd /home/jetson/robot/camera_ws
colcon build --packages-select hik_camera
source install/setup.bash
ros2 run hik_camera hik_camera_node
```

深度终端同样在宿主机执行。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=20
cd /home/jetson/robot/depth_ws
colcon build --packages-select depth_estimation
source install/setup.bash
source .venv/bin/activate
ros2 run depth_estimation depth_node
```

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/camera/hik_front/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | JPEG 彩色图像 |
| `/camera/hik_front/depth/image_raw` | `sensor_msgs/msg/Image` | 单通道 `32FC1` 深度估计，单位米，沿用输入图像的时间戳和坐标系 |

深度节点默认推理输入尺寸为 `392`，发布上限为 `5 Hz`。可调参数为 `input_topic`、`output_topic`、`model_root`、`checkpoint`、`input_size` 和 `max_rate_hz`。模型输出是单目估计值，应用前应根据实际场景验证精度。

在同一 Jazzy 环境检查相机和深度图是否有输出。

```bash
ros2 topic echo --once --qos-reliability best_effort \
  /camera/hik_front/image_raw/compressed sensor_msgs/msg/CompressedImage --field format
ros2 topic echo --once --qos-reliability best_effort \
  /camera/hik_front/depth/image_raw sensor_msgs/msg/Image --field encoding
```

相机输出应显示 `jpeg`，深度输出应显示 `32FC1`。如果只有节点名字没有图像，先检查海康预览文件是否持续更新，再检查深度终端是否显示模型已加载。

## 基础 ROS 2 栈

底盘、IMU、雷达和建图沿用原有整车入口，可从宿主机运行 `bash scripts/status_robot.sh` 查看状态。需要启动整车时使用 [启动脚本](../scripts/start_robot.sh)，由它在容器内加载基础工作区并调用 [整车 launch](../robot_ws/robot_bringup.launch.py)。常用观测包括底盘 `/odom`、电压 `/voltage`、IG2 `/imu/ig2/data`、雷达 `/scan`，以及导航模式下的 `/amcl_pose`。节点和话题实际在线情况以 `ros2 node list` 和 `ros2 topic list -t` 为准。
