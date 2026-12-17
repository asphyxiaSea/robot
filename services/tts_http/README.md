# 宿主机 TTS HTTP 桥（:8020）

兼容 MQTT Agent / 平台试听契约：

- `GET /healthz`
- `POST /robot_platform/tts/play` → `{"played":true/false}`

引擎用机上已有 **AISHELL3**（`modules/tts` + `modules/asr/.venv`），经 HTTP 暴露，**不**改 Agent 主路径、**不**用 ROS `/tts/*` 话题替换 `:8020`。

## 安装

```bash
sudo bash onboard/host_tts/install_tts_http.sh
# 或开发机：
python scripts/deploy/_deploy_tts_http_bridge_now.py
```

验：

```bash
curl -s http://127.0.0.1:8020/healthz
curl -s -X POST http://127.0.0.1:8020/robot_platform/tts/play \
  -H 'Content-Type: application/json' \
  -d '{"text":"喇叭试听","volume":0.5}'
```
