# 机器人业务服务

各目录独立维护源码、配置和部署文件。只为需要的服务创建数据、日志和测试目录。

| 项目 | 运行位置 | 入口 | 管理方式 |
| --- | --- | --- | --- |
| [mqtt_agent](mqtt_agent/README.md) | Humble 容器 | agent.py | xdzs-mqtt-agent |
| [debug_console](debug_console/README.md) | Humble 容器 | server.py，8088 | xdzs-debug-console |
| [sensor_hub](sensor_hub/README.md) | 宿主机 | server.py，18765 | xdzs-sensor-hub |
| [tts_http](tts_http/README.md) | 宿主机 | tts_http_bridge.py，8020 | xdzs-tts-http |
| [voice_control](voice_control/README.md) | 宿主机 | scripts/api.py，19466 | systemctl --user start xdzs-voice-control |
| [p4_tts_bridge](p4_tts_bridge/README.md) | 宿主机 | jetson_sink.py | 按需调用 |

voice_control 使用独立的用户级单元，仅解析意图。其余常驻服务的 deploy/ 包含 systemd 模板、设备参数样例和私有 device.json。部署核对见[部署说明](../deploy/README.md)。从宿主机查看状态和日志，确认机器人空闲后再单独重启。

    systemctl status xdzs-mqtt-agent
    journalctl -u xdzs-mqtt-agent -n 50
    sudo systemctl restart xdzs-mqtt-agent

调试台和 tts_http 内的设备控制逻辑通过 mqtt_agent/mqtt_api.py 使用本地能力，需同机部署 MQTT 代码。调试台的 MQTT 设置保存到 mqtt_agent/config/mqtt.json，重启 Agent 后加载。mqtt_agent 通过 HTTP 访问 sensor_hub 和 tts_http。语音业务选择 P4 输出时用命令行传递 WAV 文件和音量。
