#!/bin/bash
# Run as jetson. Only edit installed path prefixes, never execute project code as root.
set -euo pipefail
cd /home/jetson/robot
units=(/etc/systemd/system/xdzs-{sensor-hub,tts-http,mqtt-agent,debug-console}.service)
files=("${units[@]}" /usr/local/bin/xdzs-{mqtt-agent,debug-console,sensor-hub}-run.sh /usr/local/bin/xdzs-frpc-ctl /etc/systemd/system/frpc.service)
for file in "${files[@]}"; do
    test -f "$file" && test ! -L "$file" || exit 1
done
if [[ ${1:-} == --check ]]; then
    python3 scripts/robot_layout.py --strict
    docker exec -w /home/ws robot_ros_humble python3 -B services/tests/check_mqtt_dispatch.py
    bash services/scripts/refresh_service_processes.sh --check
    exit
fi
sudo -v
bash services/scripts/refresh_service_processes.sh --check
suffix=".before-services-$(date +%s)"
sudo sed -E -i"$suffix" 's@(/home/ws/|/home/jetson/robot/)(mqtt_agent|debug_console|sensor_hub|tts_http)(/|$|[^a-zA-Z0-9_])@\1services/\2\3@g' "${files[@]}"
sudo systemctl daemon-reload
sudo systemctl restart xdzs-sensor-hub xdzs-tts-http
sleep 3
systemctl is-active xdzs-sensor-hub xdzs-tts-http
python3 deploy/manage.py

bash services/scripts/refresh_service_processes.sh --apply
for i in {1..12}; do
    sleep 5
    if python3 scripts/check_service_paths.py > /dev/null 2>&1; then
        python3 scripts/check_service_paths.py --apply
        exit 0
    fi
done
echo "Health checks timed out. Keeping compatibility links." >&2
python3 scripts/check_service_paths.py
exit 1
