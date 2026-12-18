#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机载 sensor_hub HTTP 入口。

常驻占串口，对外只暴露 JSON API；debug_web / 日后调试台做客户端。
默认监听 0.0.0.0:18765。
"""
from __future__ import annotations

import json
import os
import sys
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

# 保证同目录 import（systemd WorkingDirectory 或脚本旁启动）
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from hub import SensorHub  # noqa: E402


HOST = os.environ.get("SENSOR_HUB_BIND", "0.0.0.0")
PORT = int(os.environ.get("SENSOR_HUB_PORT", "18765"))


def _load_config():
    path = os.environ.get(
        "SENSOR_HUB_CONFIG",
        os.path.join(_HERE, "config", "config.json"),
    )
    if os.path.isfile(path):
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    return {}


HUB = SensorHub(_load_config())


class Handler(BaseHTTPRequestHandler):
    """极简 JSON API。"""

    def log_message(self, fmt, *args):
        sys.stderr.write("[sensor_hub] %s - %s\n" % (self.address_string(), fmt % args))

    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _json(self, code: int, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        try:
            u = urlparse(self.path)
            path = u.path.rstrip("/") or "/"
            qs = parse_qs(u.query)

            if path in ("/", "/health", "/api/health"):
                return self._json(200, HUB.health())
            if path == "/api/ports":
                rescan = qs.get("rescan", ["0"])[0] in ("1", "true", "yes")
                if rescan:
                    HUB.maybe_reresolve_e09("api_rescan")
                return self._json(200, HUB.ports())
            if path in ("/api/ultrasonic", "/api/e09", "/api/e09/read"):
                force = qs.get("force", ["0"])[0] in ("1", "true", "yes")
                # 始终 200：通断看 body.ok，避免客户端把「无应答」当 HTTP 故障
                return self._json(200, HUB.ultrasonic(force=force))
            return self._json(404, {"ok": False, "error": "not_found", "path": path})
        except Exception as exc:  # noqa: BLE001
            return self._json(
                500,
                {
                    "ok": False,
                    "error": str(exc),
                    "trace": traceback.format_exc()[-800:],
                },
            )

    def do_POST(self):
        try:
            u = urlparse(self.path)
            path = u.path.rstrip("/") or "/"
            # 调试台经 MQTT→Agent→HTTP 触发；systemd 会拉起进程，无需 SSH
            if path in ("/api/admin/restart", "/api/restart"):
                self._json(
                    200,
                    {
                        "ok": True,
                        "restarting": True,
                        "hint": "进程即将退出，由 systemd 拉起",
                    },
                )

                def _die():
                    import time as _t

                    _t.sleep(0.4)
                    try:
                        HUB.stop()
                    except Exception:
                        pass
                    os._exit(0)

                import threading

                threading.Thread(target=_die, name="hub-restart", daemon=True).start()
                return
            return self._json(
                501,
                {
                    "ok": False,
                    "error": "not_implemented",
                    "hint": "支持 POST /api/admin/restart；raw TX 后续加",
                },
            )
        except Exception as exc:  # noqa: BLE001
            return self._json(
                500,
                {
                    "ok": False,
                    "error": str(exc),
                    "trace": traceback.format_exc()[-800:],
                },
            )


def main():
    HUB.start()
    httpd = ThreadingHTTPServer((HOST, PORT), Handler)
    e09_path = "?"
    try:
        e09_path = HUB.registry.get("e09").cfg.path
    except Exception:  # noqa: BLE001
        pass
    print(
        "[sensor_hub] listen http://%s:%s  e09=%s" % (HOST, PORT, e09_path),
        flush=True,
    )
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        HUB.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()
