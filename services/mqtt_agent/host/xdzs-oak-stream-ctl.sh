#!/usr/bin/env bash
# 宿主机 OAK 推流控制（供容器内 Agent SSH 调用）
# 彩色/黑白共用一块 DepthAI，同时只能开一路。
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)"
# 宿主机系统 python 常无 depthai；优先本目录/.venv（115 已装）、oak_python.env、third_party/depth_anything/modules/asr
if [[ -z "${XDZS_OAK_PYTHON:-}" && -f "${DIR}/oak_python.env" ]]; then
  # shellcheck disable=SC1090
  source "${DIR}/oak_python.env" || true
fi
if [[ -z "${XDZS_OAK_PYTHON:-}" ]]; then
  for _p in \
    "${DIR}/.venv/bin/python" \
    /home/jetson/xdzs_oak_stream/.venv/bin/python \
    /home/jetson/robot/robot_ws/src/depth/src/depth_estimation/.venv/bin/python \
    /home/jetson/robot/modules/asr/.venv/bin/python \
    /usr/bin/python3; do
    if [[ -x "$_p" ]] && "$_p" -c "import depthai" >/dev/null 2>&1; then
      XDZS_OAK_PYTHON="$_p"
      break
    fi
  done
fi
XDZS_OAK_PYTHON="${XDZS_OAK_PYTHON:-python3}"
PY="${DIR}/oak_stream_local.py"
LOG=/tmp/xdzs_oak_stream_ctl.log
PID_DIR=/tmp/xdzs_oak_stream
mkdir -p "$PID_DIR"

cmd="${1:-}"
shift || true

case "$cmd" in
  start)
    CAM="oak_rgb"
    RTMP=""
    W=1280
    H=720
    FPS=15
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --camera-id) CAM="$2"; shift 2 ;;
        --rtmp-url) RTMP="$2"; shift 2 ;;
        --width) W="$2"; shift 2 ;;
        --height) H="$2"; shift 2 ;;
        --fps) FPS="$2"; shift 2 ;;
        *) shift ;;
      esac
    done
    if [[ -z "$RTMP" ]]; then
      echo '{"ok":false,"message":"rtmp_url_required"}'
      exit 1
    fi
    # 启新路前停全部 OAK（互斥）
    "$0" stop >/dev/null 2>&1 || true
    SAFE="$(echo "$CAM" | tr -c 'A-Za-z0-9_-' '_')"
    : >"$LOG"
    nohup "$XDZS_OAK_PYTHON" -u "$PY" start --camera-id "$CAM" --rtmp-url "$RTMP" --width "$W" --height "$H" --fps "$FPS" \
      >>"$LOG" 2>&1 &
    echo $! >"${PID_DIR}/${SAFE}.ctl.pid"
    # 等到 opened 或进程退出（约 15s）
    for _i in $(seq 1 50); do
      sleep 0.3
      if ! kill -0 "$(cat "${PID_DIR}/${SAFE}.ctl.pid")" 2>/dev/null; then
        echo "{\"ok\":false,\"message\":\"oak_ctl_exited_see_${LOG}\"}"
        exit 1
      fi
      if grep -q "opened mxid" "$LOG" 2>/dev/null; then
        echo "{\"ok\":true,\"message\":\"started:${CAM}\",\"pid\":$(cat "${PID_DIR}/${SAFE}.ctl.pid")}"
        exit 0
      fi
      if grep -qE "DEVICE_ALREADY_IN_USE|worker fatal|oak_worker_exited" "$LOG" 2>/dev/null; then
        kill "$(cat "${PID_DIR}/${SAFE}.ctl.pid")" 2>/dev/null || true
        echo "{\"ok\":false,\"message\":\"oak_device_busy_or_fatal_see_${LOG}\"}"
        exit 1
      fi
    done
    kill "$(cat "${PID_DIR}/${SAFE}.ctl.pid")" 2>/dev/null || true
    echo "{\"ok\":false,\"message\":\"oak_open_timeout_see_${LOG}\"}"
    exit 1
    ;;
  stop)
    CAM=""
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --camera-id) CAM="$2"; shift 2 ;;
        *) shift ;;
      esac
    done
    "$XDZS_OAK_PYTHON" -u "$PY" stop ${CAM:+--camera-id "$CAM"} || true
    if [[ -n "$CAM" ]]; then
      SAFE="$(echo "$CAM" | tr -c 'A-Za-z0-9_-' '_')"
      if [[ -f "${PID_DIR}/${SAFE}.ctl.pid" ]]; then
        kill "$(cat "${PID_DIR}/${SAFE}.ctl.pid")" 2>/dev/null || true
        rm -f "${PID_DIR}/${SAFE}.ctl.pid"
      fi
    else
      for f in "${PID_DIR}"/*.ctl.pid; do
        [[ -f "$f" ]] || continue
        kill "$(cat "$f")" 2>/dev/null || true
        rm -f "$f"
      done
    fi
    echo '{"ok":true,"message":"stopped"}'
    ;;
  still)
    # 高清静帧 / 深度伪彩：与直播互斥，先停推流再拍
    OUT="/tmp/oak_still/oak_hd.jpg"
    MONO=""
    DEPTH=""
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --out) OUT="$2"; shift 2 ;;
        --mono) MONO="--mono"; shift ;;
        --depth) DEPTH="--depth"; shift ;;
        --camera-id)
          if [[ "$2" == "oak_mono" ]]; then MONO="--mono"; fi
          shift 2
          ;;
        *) shift ;;
      esac
    done
    "$0" stop >/dev/null 2>&1 || true
    STILL_PY="${DIR}/oak_still_local.py"
    if [[ ! -f "$STILL_PY" ]]; then
      echo '{"ok":false,"message":"oak_still_local.py_missing"}'
      exit 1
    fi
    mkdir -p "$(dirname "$OUT")"
    "$XDZS_OAK_PYTHON" -u "$STILL_PY" --out "$OUT" $MONO $DEPTH
    ;;
  status)
    ST="$("$XDZS_OAK_PYTHON" -u "$PY" status 2>/dev/null || echo '{}')"
    "$XDZS_OAK_PYTHON" -c "import json,sys; d=json.loads(sys.argv[1] or '{}'); d['ok']=True; print(json.dumps(d,ensure_ascii=False))" "$ST"
    ;;
  *)
    echo '{"ok":false,"message":"usage: start|stop|status|still"}'
    exit 2
    ;;
esac
