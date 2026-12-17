# Jetson → ESP32-P4 TTS 播报桥

**拍板**：喇叭在 P4（板载 ES8311 / 40PIN 音频扩展），Jetson 只做 AISHELL3 合成，PCM 经串口下发。

| 端 | 路径 |
|----|------|
| Jetson | `host_tts` `XDZS_TTS_SINK=p4` → `jetson_sink.py` |
| 线 | USB 串口或 TTL，`XDZS_P4_TTS_PORT` + 921600 |
| P4 | `esp32_p4/` 固件收 `play_pcm` → I2S/ES8311 → 喇叭 |

协议：`PROTOCOL.md`。

## 落地顺序

1. PC 烧录 `esp32_p4` 到 P4（见该目录 README）
2. P4 串口接到 Jetson（数据线）；`ls /dev/serial/by-id/`
3. Jetson：`sudo bash onboard/host_tts/install_tts_http.sh`（已含 `SINK=p4`）
4. 设口：`Environment=XDZS_P4_TTS_PORT=...` 后 `systemctl restart xdzs-tts-http`
5. `python3 .../jetson_sink.py ping` → 调试台「语音·试听」

未烧 P4 固件前，`sink=p4` 会超时；可临时 `XDZS_TTS_SINK=alsa` 回退。
