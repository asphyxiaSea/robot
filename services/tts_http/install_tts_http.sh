#!/usr/bin/env bash
# 安装宿主机 TTS HTTP 桥到 /home/jetson/robot/services/tts_http + systemd
set -euo pipefail
SRC_DIR="$(cd "$(dirname "$0")" && pwd)"
DEST=/home/jetson/robot/services/tts_http
UNIT=/etc/systemd/system/xdzs-tts-http.service

mkdir -p "$DEST"
install -m 0644 "$SRC_DIR/tts_http_bridge.py" "$DEST/tts_http_bridge.py"
install -m 0644 "$SRC_DIR/xdzs-tts-http.service" "$UNIT"
chown -R jetson:jetson "$DEST" 2>/dev/null || true

systemctl daemon-reload
systemctl enable xdzs-tts-http.service
systemctl restart xdzs-tts-http.service
sleep 2
systemctl --no-pager -l status xdzs-tts-http.service || true
ss -lntp 2>/dev/null | grep 8020 || netstat -lntp 2>/dev/null | grep 8020 || true
curl -sf -m 5 http://127.0.0.1:8020/healthz || true
echo
echo "install done"
