# Jetson 机器人 ROS 2 节点使用手册

## 运行环境和节点清单

本文命令以项目位于 Jetson 的 `/home/jetson/robot` 为例。现有 `robot_ros_humble` 容器使用 host 网络，项目目录在容器内挂载为 `/home/ws`。接入现场机器人使用 `ROS_DOMAIN_ID=20`。

| 功能 | 用户服务或 ROS 包 / 可执行名 | 运行位置 | 输入 → 输出 |
| --- | --- | --- | --- |
| 海康相机 | `hik_camera / hik_camera_node` | Jetson 宿主机 Jazzy | JPEG 预览文件 → `/camera/hik_front/image_raw/compressed` |
| 单目深度估计 | `depth_estimation / depth_node` | Jetson 宿主机 Jazzy | 相机压缩图 → `/camera/hik_front/depth/image_raw` |

[YOLO、ASR、TTS](../modules/README.md) 和[语音意图解析](../services/voice_control/README.md)通过宿主机 HTTP 调用。

## 相机和深度链路

建议把相机与深度节点一起运行在 Jetson 宿主机的 Jazzy 环境中。跨宿主机 Jazzy 和容器 Humble 的 UDP 数据测试曾收到深度图，复测出现过 DDS 反序列化错误，同版本链路更适合现场使用。

相机节点读取已有海康 MVS 采集生成的 `/tmp/xdzs_hik_stream/hik_front.preview.jpg`。先通过现有平台启动 `hik_front` 推流，使文件持续更新。节点会跳过超过两秒的预览，使用 `preview_path` 参数可指定其他预览路径。深度节点使用 Python 3.12 的 `robot_ws/src/depth/src/depth_estimation/.venv`，环境需有可用的 PyTorch、TorchVision、OpenCV、NumPy 和 ROS Python 依赖。若在新 Jetson 上重建环境，PyTorch 应与该机 JetPack/CUDA 匹配；已有环境使用 `--system-site-packages` 访问 ROS 所需的系统 Python 依赖。

深度模型默认读取 `data/models/depth/depth_anything_v2_metric_hypersim_vits.pth`，使用 **Hypersim ViT-S 米制模型**。上游模型下载信息见 [Depth Anything V2 米制模型说明](https://github.com/DepthAnything/Depth-Anything-V2/tree/main/metric_depth#pre-trained-models)。

### 构建与启动

相机终端在宿主机执行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=20
cd /home/jetson/robot
bash scripts/build_host_vision.sh
source host_ws/install/setup.bash
ros2 run hik_camera hik_camera_node
```

深度终端同样在宿主机执行。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=20
cd /home/jetson/robot
bash scripts/build_host_vision.sh
source host_ws/install/setup.bash
source robot_ws/src/depth/src/depth_estimation/.venv/bin/activate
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
