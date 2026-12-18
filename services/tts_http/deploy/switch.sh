#!/bin/bash
set -euo pipefail
cd /home/jetson/robot
unit=/etc/systemd/system/xdzs-tts-http.service
new=/home/jetson/robot/services/tts_http/.venv/bin/python
test -x "$new"
"$new" -B -c 'import soundfile,sherpa_onnx,serial,websocket'
for port in 19464 19465; do curl -fsS --max-time 5 "http://127.0.0.1:$port/health" >/dev/null; done
if ! grep -Fqx "ExecStart=$new /home/jetson/robot/services/tts_http/tts_http_bridge.py" <(tr -d '\r' <"$unit"); then
    grep -q '/home/jetson/robot/modules/asr/.venv/bin/python' "$unit"
    sudo sed -i".before-tts-$(date +%s)" 's|/home/jetson/robot/modules/asr/.venv/bin/python|/home/jetson/robot/services/tts_http/.venv/bin/python|g' "$unit"
    sudo systemctl daemon-reload
fi
sudo systemctl restart xdzs-tts-http
for i in {1..20}; do
    sleep 1
    if curl -fsS --max-time 4 http://127.0.0.1:8020/healthz 2>/dev/null | python3 -c 'import json,sys; h=json.load(sys.stdin);sys.exit(not(h.get("ready") and h.get("asrReady")))' 2>/dev/null; then
        echo 'TTS and ASR ready'
        exit 0
    fi
done
echo 'Check xdzs-tts-http logs' >&2
exit 1
