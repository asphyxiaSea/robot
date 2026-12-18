#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
case "$1" in
  asr) python=asr/.venv/bin/python; port=19464 ;;
  tts) python=asr/.venv/bin/python; port=19465 ;;
  voice_control) python=voice_control/.venv/bin/python; port=19466 ;;
  *) exit 2 ;;
esac
unset PYTHONPATH
exec "$python" -B -m uvicorn api:app --app-dir "$1/scripts" --host 127.0.0.1 --port "$port" --limit-concurrency 12 --no-access-log
