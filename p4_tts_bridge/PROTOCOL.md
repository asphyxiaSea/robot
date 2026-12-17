# Jetson → ESP32-P4 TTS 播报桥协议

## 背景

喇叭/MIC 在 **ESP32-P4-Module**（板载 ES8311 或 40PIN 音频扩展）域内；  
Jetson 上 AISHELL3 合成后不能再走 Orin APE。本桥：Jetson 合成 PCM → 串口下发 → P4 I2S 播放。

## 传输

| 项 | 约定 |
|----|------|
| 口 | `XDZS_P4_TTS_PORT`（如 `/dev/ttyACM0`）；未设则按白名单自动选 |
| 波特率 | `XDZS_P4_TTS_BAUD` 默认 **921600**（16 kHz 单声道约可实时） |
| 帧 | 一行 JSON 头 + 可选原始 PCM 体；应答一行 JSON |

勿占用雷达/IMU 的 CP2102（by-id 含 `IG2` / `ydlidar`）。

## 命令

### ping

```json
{"v":1,"cmd":"ping"}
```

应答：

```json
{"v":1,"ok":true,"cmd":"pong","hw":"esp32-p4"}
```

### play_pcm

头（末尾 `\n`）：

```json
{"v":1,"cmd":"play_pcm","id":"uuid","sr":16000,"ch":1,"bits":16,"n":32000,"vol":0.8}
```

紧接 **恰好 `n` 字节** little-endian PCM（无 WAV 头）。`bits` 仅支持 16；`ch` 建议 1。

应答：

```json
{"v":1,"ok":true,"id":"uuid","ms":2000}
```

失败：

```json
{"v":1,"ok":false,"id":"uuid","err":"overflow"}
```

## Jetson 环境变量

| 变量 | 含义 |
|------|------|
| `XDZS_TTS_SINK` | `alsa`（默认）/ `p4` / `both` |
| `XDZS_P4_TTS_PORT` | 串口设备路径 |
| `XDZS_P4_TTS_BAUD` | 波特率，默认 921600 |
| `XDZS_P4_TTS_TIMEOUT_S` | 等应答超时，默认 30 |

## P4 固件

见 `esp32_p4/README.md`（ESP-IDF + ES8311）。未烧录前 Jetson 侧 `sink=p4` 会超时失败。
