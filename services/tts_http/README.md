# 宿主机 TTS HTTP 桥（:8020）

兼容 MQTT Agent / 平台试听契约：

- `GET /healthz`（含 `asrReady` / `asrHint`）
- `POST /robot_platform/tts/play` → `{"played":true/false}`
- `POST /robot_platform/tts/mic-echo` → 录 N 秒再播
- `POST /robot_platform/tts/asr` → MIC→SenseVoice 转写 V0（可选 `speakBack` TTS 复述；**不上控车**）
- `POST /robot_platform/tts/stop`

引擎用机上已有 **AISHELL3**（`tts_ws` + `asr_ws/.venv`），经 HTTP 暴露，**不**改 Agent 主路径、**不**用 ROS `/tts/*` 话题替换 `:8020`。

ASR（V0）：`asr_infer.py` + **sherpa-onnx SenseVoice**（机载 `asr_ws/models/sensevoice`，与样例 `asr_node` 同模型）。调试台「开始识别」→ `micAsr` → `:8020/tts/asr`。

ASR 前端（与机载同源，勿再分叉）：`asr_frontend.py` + `filters/silero_vad.onnx` + `filters/librnnoise.so`。  
常听优先 Silero 切句，整句 RNNoise 只在 `asr_infer` 走一次；缺模型时回退能量 VAD + `mic_denoise`。  

常听：`live_asr.py`（Silero / 能量回退 + 转写）。  
- `POST /robot_platform/tts/live-asr` `{"enabled":true|false}`  
- `GET /robot_platform/tts/live-asr/recent?sinceMs=`（条目可含 `wake`/`intent`）  
- `POST /robot_platform/tts/voice-intent` `{"text":"小智开灯","bypassWake":true}`（调试注入）  
V1 意图：`voice_intent.py` + `voice_control.py`（唤醒词默认「小智」、灯/急停/电量/状态；禁直发 Nav2）。  
调试台「开启/关闭常听」+「注入意图」。TTS/回声时自动暂停采音。

## 播报出口（`XDZS_TTS_SINK`）

| 值 | 含义 |
|----|------|
| `alsa` | Orin ALSA/APE（旧默认；喇叭未接 APE 时无耳感） |
| `p4` | 串口 PCM → ESP32-P4 ES8311（现行：扩展卡叠在 P4 时） |
| `both` | 先 P4，失败再 alsa |

P4 桥协议与固件：`onboard/p4_tts_bridge/`。

## 安装

```bash
sudo bash onboard/host_tts/install_tts_http.sh
# 或开发机：
python scripts/deploy/_deploy_tts_http_bridge_now.py
python scripts/deploy/_deploy_p4_tts_bridge_115.py
```

验：

```bash
curl -s http://127.0.0.1:8020/healthz
curl -s -X POST http://127.0.0.1:8020/robot_platform/tts/play \
  -H 'Content-Type: application/json' \
  -d '{"text":"喇叭试听","volume":0.5}'
```
