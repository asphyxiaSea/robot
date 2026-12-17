# ROS 2 离线语音识别

`asr_node` 用 SenseVoice 在本机转写一段完整的 WAV 音频，每次识别出非空文本就发布一条消息。

| 方向 | 话题 | 类型 | 内容 |
| --- | --- | --- | --- |
| 输入 | `/asr/audio` | `std_msgs/msg/UInt8MultiArray` | WAV 文件的原始字节，每条消息最多 4 MiB、30 秒，立体声取第一声道 |
| 输出 | `/asr/text` | `std_msgs/msg/String` | 转写文本 |

输入端建议使用 16 kHz 单声道 WAV。模型默认从 `/home/ws/data/models/asr/sensevoice` 加载，目录需要包含 `model.int8.onnx` 和 `tokens.txt`。可通过 ROS 参数设置 `model_dir`、`language`（默认 `zh`）和 `num_threads`（默认 2）。

## 在 Humble 容器中构建和运行

在 `robot_ros_humble` 容器里执行。识别依赖装在容器的 Python 3.10 虚拟环境中，复用系统提供的 `rclpy`。

```bash
source /opt/ros/humble/setup.bash
cd /home/ws/modules/asr
python3 -m venv --without-pip --system-site-packages /opt/asr-venv
python3 -m pip install --target /opt/asr-venv/lib/python3.10/site-packages -r requirements.txt
bash /home/ws/scripts/build_overlay.sh
source /home/ws/scripts/overlay.bash
source /opt/asr-venv/bin/activate
export ROS_DOMAIN_ID=20
ros2 run asr_node asr_node
```

录音程序可以把每段 WAV 作为一条消息发布，语音控制节点订阅 `/asr/text`。单独调试模型时，可以用原有的 `scripts/test_asr.py` 运行随模型提供的中文样例。
