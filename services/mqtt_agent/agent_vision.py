import json
import threading
import time


class VisionMixin:
    def _handle_stream(self, payload, request_id, root):
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("stream.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["stream"] += 1

        def _run():
            try:
                from stream_local import execute as stream_execute

                with self._stream_lock:
                    ok, msg = stream_execute(action, payload, sim=self.sim)
                if self.sim:
                    print(
                        "[agent][sim] stream action=%s payload=%s"
                        % (action, json.dumps(payload, ensure_ascii=False)[:200])
                    )
                else:
                    print(
                        "[agent] stream action=%s ok=%s msg=%s"
                        % (action, ok, (msg or "")[:160])
                    )
                extra = None
                # grabFrame / captureStill：JPEG 进 ack（平台上传 OSS）
                if ok and action in ("grabFrame", "captureStill"):
                    extra = self._grab_ack_extra(msg, payload)
                self.publish_ack(
                    request_id,
                    ok,
                    action,
                    "" if ok else (msg or "stream failed"),
                    extra=extra,
                )
                # 启停后刷新目录（含 available）；grab 不改目录
                if action in ("startPush", "stopPush", "captureStill"):
                    self._publish_cameras(retain=True)
            except Exception as e:
                self.publish_ack(request_id, False, action or "stream", str(e))

        threading.Thread(target=_run, name="stream-" + action, daemon=True).start()

    def _grab_ack_extra(self, msg, payload):
        """从 grab 成功 msg 解析 JPEG：优先 ctl JSON 内 jpegBase64（宿主机经 SSH）。"""
        import base64
        import re

        text = (msg or "").strip()
        # hik ctl 整行 JSON
        if text.startswith("{"):
            try:
                obj = json.loads(text)
                if isinstance(obj, dict):
                    extra = {"path": obj.get("path") or obj.get("out_path") or "/tmp/hik_web.jpg"}
                    # 透出实际输出宽，便于核对是否仍被 ctl/snap 缩到 960
                    for k_src, k_dst in (
                        ("outW", "outW"),
                        ("out_w", "outW"),
                        ("outH", "outH"),
                        ("out_h", "outH"),
                        ("maxW", "maxW"),
                        ("width", "sensorW"),
                        ("height", "sensorH"),
                    ):
                        if obj.get(k_src) is not None and k_dst not in extra:
                            extra[k_dst] = obj.get(k_src)
                    if obj.get("jpegBase64"):
                        extra["jpegBase64"] = obj["jpegBase64"]
                        extra["jpegBytes"] = int(obj.get("jpegBytes") or obj.get("jpg_bytes") or 0)
                        return extra
                    if obj.get("jpegSkip"):
                        extra["jpegSkip"] = obj["jpegSkip"]
            except Exception:
                pass
        path = None
        m = re.search(r"path=([^;\s]+)", text)
        if m:
            path = m.group(1).strip()
        if not path and isinstance(payload, dict):
            path = str(payload.get("outPath") or "").strip() or None
        if not path:
            path = "/tmp/hik_web.jpg"
        extra = {"path": path}
        # 容器可读共享路径时兜底读盘
        try:
            with open(path, "rb") as f:
                raw = f.read()
            if not raw:
                extra["jpegSkip"] = "empty"
                return extra
            if len(raw) > 450 * 1024:
                extra["jpegSkip"] = "too_large:%d" % len(raw)
                return extra
            extra["jpegBase64"] = base64.b64encode(raw).decode("ascii")
            extra["jpegBytes"] = len(raw)
        except Exception as e:
            extra["jpegSkip"] = "read_fail:%s" % e
        return extra

    def _publish_cameras(self, retain=False):
        try:
            from stream_local import discover_cameras

            if self.sim:
                catalog = {
                    "cameras": [
                        {
                            "id": "usb_front",
                            "name": "前视 USB(sim)",
                            "sourceType": "v4l2",
                            "device": "/dev/video0",
                            "roles": ["preview", "capture"],
                            "available": True,
                        }
                    ],
                    "defaultCameraId": "usb_front",
                    "ts": int(time.time() * 1000),
                }
            else:
                catalog = discover_cameras(camera_topic=self._camera_topic)
            self.publish(
                "telemetry/cameras",
                self.envelope("telemetry", "cameras.updated", catalog),
                qos=1,
                retain=retain,
            )
        except Exception as e:
            print("[agent] publish cameras failed:", e)
