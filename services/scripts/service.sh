#!/bin/bash
set -euo pipefail
case "${1:-status}" in
  status) action=is-active ;;
  start|stop|restart) action=$1 ;;
  *) echo 'Usage: service.sh status|start|stop|restart [mqtt_agent|sensor_hub|debug_console|tts_http]' >&2; exit 2 ;;
esac
case "${2:-}" in
  mqtt_agent|sensor_hub|debug_console|tts_http) units=("xdzs-${2//_/-}.service") ;;
  "") [[ $action == is-active ]] || { echo 'Select one service.' >&2; exit 2; }
      units=(xdzs-{mqtt-agent,sensor-hub,debug-console,tts-http}.service) ;;
  *) echo 'Unknown service' >&2; exit 2 ;;
esac
if [[ $action == is-active ]]; then
  result=0
  for unit in "${units[@]}"; do
    printf '%s ' "$unit"
    systemctl is-active "$unit" || result=1
  done
  exit "$result"
fi
exec systemctl "$action" "${units[0]}"
