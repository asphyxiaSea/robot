#!/usr/bin/env bash
# 安装宿主机 TTS HTTP 桥到 /home/jetson/robot/services/tts_http + systemd
set -euo pipefail
SRC_DIR="$(cd "$(dirname "$0")" && pwd)"
DEST=/home/jetson/robot/services/tts_http
UNIT=/etc/systemd/system/xdzs-tts-http.service

mkdir -p "$DEST"
install -m 0644 "$SRC_DIR/tts_http_bridge.py" "$DEST/tts_http_bridge.py"
install -m 0644 "$SRC_DIR/xdzs-tts-http.service" "$UNIT"
# 旁路安装 P4 播报桥（Jetson→ESP32-P4）
P4_SRC="$(cd "$SRC_DIR/../p4_tts_bridge" && pwd)"
P4_DEST=/home/jetson/robot/services/p4_tts_bridge
if [ -d "$P4_SRC" ]; then
  mkdir -p "$P4_DEST"
  install -m 0644 "$P4_SRC/jetson_sink.py" "$P4_DEST/jetson_sink.py"
  install -m 0644 "$P4_SRC/PROTOCOL.md" "$P4_DEST/PROTOCOL.md" 2>/dev/null || true
  chown -R jetson:jetson "$P4_DEST" 2>/dev/null || true
fi
chown -R jetson:jetson "$DEST" 2>/dev/null || true
# 串口权限
usermod -aG dialout jetson 2>/dev/null || true

systemctl daemon-reload
systemctl enable xdzs-tts-http.service
systemctl restart xdzs-tts-http.service
sleep 2
systemctl --no-pager -l status xdzs-tts-http.service || true
ss -lntp 2>/dev/null | grep 8020 || netstat -lntp 2>/dev/null | grep 8020 || true
curl -sf -m 5 http://127.0.0.1:8020/healthz || true
echo
echo "install done"
