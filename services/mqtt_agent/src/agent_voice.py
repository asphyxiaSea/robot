import os
import threading


class VoiceMixin:
    def _handle_tts(self, payload, request_id, root):
        """TTS：平台 cmd/tts → 宿主机 :8020（容器经 172.17.0.1 访问）。"""
        self._cmd_stats["tts"] = self._cmd_stats.get("tts", 0) + 1
        text = str(payload.get("text") or "").strip()
        try:
            volume = float(payload.get("volume") if payload.get("volume") is not None else 0.8)
        except Exception:
            volume = 0.8
        if volume < 0:
            volume = 0.0
        # 与调试台/:8020 一致：允许至 2.0（200% 软件放大）
        if volume > 2:
            volume = 2.0
        spk = payload.get("ttsSpeaker")
        if spk is None:
            spk = payload.get("speaker")
        try:
            spk = int(spk) if spk is not None else None
        except Exception:
            spk = None
        if spk is not None and (spk < 0 or spk > 173):
            spk = None
        if not text:
            self.publish_ack(request_id, False, "tts.play", "text required")
            return
        if len(text) > 200:
            text = text[:200]

        def _run():
            try:
                if self.sim:
                    print("[agent][sim] tts text=%s volume=%.2f spk=%s" % (text, volume, spk))
                    self.publish_ack(request_id, True, "tts.play", "")
                    return
                import json as _json
                import urllib.request

                body_obj = {"text": text, "volume": volume}
                if spk is not None:
                    body_obj["ttsSpeaker"] = spk
                    body_obj["speaker"] = spk
                body = _json.dumps(body_obj, ensure_ascii=False).encode("utf-8")
                # 优先本机 :8020（本机容器多为 host 网络）；再试 Docker 网桥网关。
                # 超时必须用标量秒数：机载 Python urllib 不接受 (connect, read) 元组。
                preferred = (os.environ.get("XDZS_TTS_HOST") or "").strip()
                hosts = []
                for h in (preferred, "127.0.0.1", "172.17.0.1"):
                    if h and h not in hosts:
                        hosts.append(h)

                def _health(host, timeout=1.5):
                    try:
                        urllib.request.urlopen(
                            "http://%s:8020/healthz" % host, timeout=float(timeout)
                        )
                        return True
                    except Exception:
                        return False

                last_err = ""
                for host in hosts:
                    if not _health(host):
                        print("[agent] tts health fail %s" % host)
                        last_err = "healthz unreachable"
                        continue
                    url = "http://%s:8020/robot_platform/tts/play" % host
                    try:
                        req = urllib.request.Request(
                            url,
                            data=body,
                            headers={"Content-Type": "application/json; charset=utf-8"},
                            method="POST",
                        )
                        # play 可能等播完才返回；给足时间，勿用 2s 掐断
                        with urllib.request.urlopen(req, timeout=20.0) as resp:
                            raw = resp.read().decode("utf-8", errors="replace")
                        ok = "\"played\":true" in raw or '"played": true' in raw or "played" in raw
                        print("[agent] tts via %s ok=%s %s" % (host, ok, raw[:120]))
                        if ok:
                            self.publish_ack(request_id, True, "tts.play", "")
                            return
                        last_err = raw[:160] or "tts not played"
                    except Exception as e:
                        last_err = str(e)
                        print("[agent] tts try %s failed: %s" % (host, last_err[:120]))
                self.publish_ack(request_id, False, "tts.play", last_err or "tts unreachable")
            except Exception as e:
                self.publish_ack(request_id, False, "tts.play", str(e))

        threading.Thread(target=_run, name="tts-play", daemon=True).start()
