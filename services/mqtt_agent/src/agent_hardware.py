import json


class HardwareMixin:
    def _handle_gimbal(self, payload, request_id, root):
        """云台：与 Debug HTTP 同一 gimbal_local（期望态权威 + 尽力实控）。"""
        self._cmd_stats["gimbal"] += 1
        try:
            from gimbal_local import execute as gimbal_execute

            body = dict(payload or {})
            # MQTT 默认 setGimbal；可带 action
            action = str(body.get("action") or "setGimbal").strip()
            ok, msg = gimbal_execute(action, body, sim=bool(self.sim))
            text = ""
            if isinstance(msg, dict):
                if msg.get("hwApplied"):
                    text = "ok"
                elif msg.get("hwError"):
                    text = "desired_ok;hw=" + str(msg.get("hwError"))[:80]
                else:
                    text = str(msg.get("detail") or "ok")
            else:
                text = str(msg or "")
            self.publish_ack(request_id, bool(ok), "gimbal.setAngle", text if ok else (text or "gimbal failed"))
        except Exception as e:
            self.publish_ack(request_id, False, "gimbal.setAngle", str(e))

    def _handle_lift(self, payload, request_id, root):
        """升降：与 Debug HTTP 同一 lift_local.execute。"""
        self._cmd_stats["lift"] = int(self._cmd_stats.get("lift") or 0) + 1
        try:
            from lift_local import execute as lift_execute

            action = str((payload or {}).get("action") or "getLiftStatus").strip()
            ok, msg = lift_execute(action, payload or {})
            detail = ""
            if isinstance(msg, dict):
                detail = json.dumps(msg, ensure_ascii=False)[:400]
            else:
                detail = str(msg or "")[:240]
            self.publish_ack(request_id, bool(ok), "lift." + action, detail)
        except Exception as e:
            self.publish_ack(request_id, False, "lift.error", str(e))

    def _normalize_led_level(self, value, default=0.0):
        """灯亮度 0–255。兼容 on/true/1 开关语义（固件 IO 几乎看不见 1）。"""
        if value is None:
            return float(default)
        if isinstance(value, bool):
            return 255.0 if value else 0.0
        if isinstance(value, str):
            s = value.strip().lower()
            if s in ("1", "true", "on", "yes"):
                return 255.0
            if s in ("0", "false", "off", "no", ""):
                return 0.0
            try:
                value = float(s)
            except Exception:
                return float(default)
        try:
            v = float(value)
        except Exception:
            return float(default)
        # 0~1 开关量（含 1）拉满；>1 按亮度钳制
        if 0.0 < v <= 1.0:
            return 255.0
        if v < 0.0:
            return 0.0
        if v > 255.0:
            return 255.0
        return v

    def _handle_led(self, payload, request_id, root):
        """补光灯：平台 cmd/led → led_local（发 /ugv/led_ctrl + 落盘最后态）。"""
        self._cmd_stats["led"] += 1
        try:
            from led_local import set_led, get_led_state

            src = payload if isinstance(payload, dict) else {}
            if src.get("chassis") is None and src.get("head") is None and root.get("on") is not None:
                src = dict(src)
                src["on"] = root.get("on")
            # getLed：只读落盘态
            act = str(src.get("action") or "").strip()
            if act in ("getLed", "led.get", "get"):
                st = get_led_state()
                self.publish_ack(request_id, True, "led.get", json.dumps(st, ensure_ascii=False))
                return
            ok, data = set_led(src, sim=bool(self.sim))
            if ok and isinstance(data, dict):
                print(
                    "[agent] led set chassis=%.0f head=%.0f"
                    % (float(data.get("chassis") or 0), float(data.get("head") or 0))
                )
                self.publish_ack(request_id, True, "led.set", "")
            else:
                self.publish_ack(request_id, False, "led.set", str(data or "led failed")[:160])
        except Exception as e:
            self.publish_ack(request_id, False, "led.set", str(e))
