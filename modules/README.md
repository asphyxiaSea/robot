# Jetson 算法服务

在宿主机 ~/robot 下执行。服务直接通过 HTTP 收发数据，无需启动容器。语音和测距接口只监听 127.0.0.1。使用 host 网络的容器可直接访问该地址。YOLO 19463 保留原局域网监听设置，仅限可信网络。

| 模块 | 用户服务 | POST 接口 | 输入 → 输出 |
| --- | --- | --- | --- |
| [YOLO](yolo/README.md) | yolo-service | 19463 /detect | JPEG 或 PNG → 检测框 |
| [ASR](asr/README.md) | robot-module@asr | 19464 /asr | WAV → 文字 |
| [TTS](tts/README.md) | robot-module@tts | 19465 /tts | 文字 → WAV |
| [语音控制](voice_control/README.md) | robot-module@voice_control | 19466 /intent | 文字 → 意图和参数 |
| [YOLO 测距](yolo/README.md) | vision@oak | 19467 /rgbd | 已对齐的彩色图、深度图和投影参数 → 含 XYZ 的检测结果 |

各端口提供 GET /health 和 /docs。语音控制的健康检查仅表示接口启动，实际解析还需要本机 Ollama 加载 qwen3:4b。录音、音频播放、相机送帧、指令确认与设备控制由调用方负责。

## 启停与调用

    systemctl --user start yolo-service robot-module@{asr,tts,voice_control}
    systemctl --user start vision@oak
    systemctl --user status robot-module@asr
    journalctl --user -u robot-module@asr -n 30
    curl -fsS --data-binary @modules/yolo/bus.jpg -H 'Content-Type: image/jpeg' http://127.0.0.1:19463/detect
    curl -fsS --json '{"text":"你好"}' http://127.0.0.1:19465/tts -o /tmp/speech.wav
    curl -fsS --data-binary @/tmp/speech.wav -H 'Content-Type: audio/wav' http://127.0.0.1:19464/asr
    curl -fsS --json '{"text":"现在电池电压是多少？"}' http://127.0.0.1:19466/intent

停止时将 start 换为 stop。业务侧 services/tts_http 仍使用独立接口。

## 部署

宿主机 Python 3.12。ASR 和 TTS 共用 modules/asr/.venv，另两个模块各用自身 .venv。模型、GPU 运行库及本机虚拟环境单独部署。更新服务模板后执行以下命令并重启对应服务。

    mkdir -p ~/.config/systemd/user
    cp modules/robot-module@.service modules/yolo/*.service ~/.config/systemd/user/
    systemctl --user daemon-reload
