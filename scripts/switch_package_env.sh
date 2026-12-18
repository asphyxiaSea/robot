#!/bin/bash
set -euo pipefail
cd /home/jetson/robot
unit=xdzs-tts-http.service
file=/etc/systemd/system/$unit
new=/home/jetson/robot/modules/asr/.venv/bin/python
test -x "$new"
"$new" -B -c 'import soundfile,sherpa_onnx'
cmp <(sed 's|/home/jetson/robot/venvs/asr/|/home/jetson/robot/modules/asr/.venv/|g' "$file") backups/package-env/stage/etc/systemd/system/$unit
if [[ ${1:-} == --check ]]; then echo 'Preflight OK'; exit 0; fi
healthy() {
    systemctl is-active --quiet "$unit" || return 1
    local pid
    pid=$(systemctl show "$unit" -p MainPID --value)
    test "$(tr '\0' '\n' < /proc/"$pid"/cmdline |head -1)" = "$new" || return 1
    python3 -c 'import json,urllib.request; d=json.load(urllib.request.urlopen("http://127.0.0.1:8020/healthz",timeout=4)); assert d.get("ready") and d.get("asrReady")' 2>/dev/null
}
if ! healthy; then
    sudo -v
    suffix=".before-package-env-$(date +%s)"
    sudo sed -i"$suffix" 's|/home/jetson/robot/venvs/asr/|/home/jetson/robot/modules/asr/.venv/|g' "$file"
    if sudo systemctl daemon-reload && sudo systemctl restart "$unit"; then
        for i in {1..20}; do sleep 2; if healthy; then break; fi; done
    fi
    if ! healthy; then
        echo "Speech not ready. Restoring prior unit." >&2
        sudo cp -p "$file$suffix" "$file"
        sudo systemctl daemon-reload
        sudo systemctl restart "$unit"
        exit 1
    fi
fi
python3 deploy/manage.py
python3 - <<'PY'
from pathlib import Path
p=Path('venvs')
if not p.exists():quit()
assert p.is_dir() and not p.is_symlink()
for key,d in [('asr','modules/asr'),('depth','robot_ws/src/depth/src/depth_estimation'),('voice_control','services/voice_control')]:
    q=p/key
    if q.is_symlink() and q.samefile(Path(d)/'.venv'):
        q.unlink()
marker=p/'COLCON_IGNORE'
if marker.is_file() and marker.stat().st_size==0:marker.unlink()
p.rmdir()
PY
echo 'Speech ready. Package environments active.'
