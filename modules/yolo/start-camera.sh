#!/bin/bash
set -eu
cd "$(dirname "$0")"
unset PYTHONPATH
case "$1" in
  hik|usb) exec .venv/bin/python camera.py "$1" ;;
  oak) exec .venv/bin/python -m uvicorn rgbd:app --host 127.0.0.1 --port 19467 --limit-concurrency 4 --no-access-log ;;
  *) exit 2 ;;
esac
