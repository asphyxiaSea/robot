import time


class MotionMixin:
    def _handle_motion(self, payload, request_id):
        try:
            linear = float(payload.get("linear") or 0.0)
            angular = float(payload.get("angular") or 0.0)
            seq = payload.get("seq")
            if seq is not None:
                try:
                    seq_i = int(seq)
                    if seq_i <= self._motion_seq:
                        return
                    self._motion_seq = seq_i
                except Exception:
                    pass
            ttl = payload.get("ttlMs")
            if ttl is not None:
                try:
                    self.motion_ttl_ms = max(100, int(ttl))
                except Exception:
                    pass
            self._last_motion_mono = time.time()
            self._cmd_stats["motion"] += 1
            # 近距超声闸（阶段 B）：倒车看身后 stop/warn；无传感器放行
            gate_info = None
            try:
                from proximity_local import gate_teleop_cmd

                linear, angular, gate_info = gate_teleop_cmd(linear, angular)
                if gate_info and gate_info.get("gated"):
                    self._cmd_stats["prox_gate"] = int(self._cmd_stats.get("prox_gate") or 0) + 1
                    # 节流：日志 + 事件上行，避免摇杆 10Hz 刷屏
                    act = str(gate_info.get("action") or "")
                    side = str(gate_info.get("side") or "")
                    key = "%s:%s" % (act, side)
                    last = getattr(self, "_last_prox_gate_log", None)
                    now_m = time.time()
                    if last != key or (now_m - float(getattr(self, "_last_prox_gate_mono", 0))) > 1.0:
                        tip = str(gate_info.get("tip") or "")
                        print(
                            "[agent] prox_gate %s side=%s zone=%s mm=%s lin=%.3f tip=%s"
                            % (
                                act,
                                side,
                                gate_info.get("zone"),
                                gate_info.get("mm"),
                                linear,
                                tip[:60],
                            )
                        )
                        try:
                            body = {
                                "action": act,
                                "side": side,
                                "zone": gate_info.get("zone"),
                                "mm": gate_info.get("mm"),
                                "scale": gate_info.get("scale"),
                                "tip": tip,
                                "level": "error" if act == "stop" else "warn",
                                "ts": int(time.time() * 1000),
                            }
                            self.publish(
                                "event/proximity",
                                self.envelope(
                                    "event",
                                    "proximity.alert",
                                    body,
                                    request_id=request_id,
                                ),
                                qos=0,
                            )
                        except Exception as pe:
                            print("[agent] prox event err:", pe)
                        self._last_prox_gate_log = key
                        self._last_prox_gate_mono = now_m
            except Exception as e:
                print("[agent] prox_gate err:", e)
            # Nav2 保持开启（与建图互斥，不因遥控关栈）。smoother/behavior 常直写
            # /cmd_vel，只发 /cmd_vel 会被刷零；非零摇杆时取消进行中 goal，并双写
            # /cmd_vel + /cmd_vel_nav（入口+出口）抢速。
            moving = abs(linear) > 1e-4 or abs(angular) > 1e-4
            if moving:
                try:
                    self._preempt_nav_for_teleop()
                except Exception as e:
                    print("[agent] teleop preempt err:", e)
            ok_out = self._apply_cmd_vel(linear, angular)
            ok_in = self._apply_cmd_vel_nav(linear, angular)
            ok = bool(ok_out or ok_in)
            if self.sim:
                print("[agent][sim] motion linear=%.3f angular=%.3f" % (linear, angular))
            ack_msg = ""
            if not ok:
                ack_msg = "cmd_vel failed"
            elif gate_info and gate_info.get("gated"):
                ack_msg = "prox_%s_%s" % (
                    gate_info.get("action") or "gate",
                    gate_info.get("side") or "?",
                )
            self.publish_ack(request_id, ok, "motion.cmd_vel", ack_msg)
        except Exception as e:
            self.publish_ack(request_id, False, "motion.cmd_vel", str(e))

    def _apply_cmd_vel(self, linear, angular):
        if self.sim:
            return True
        return self._ros_publish(
            "/cmd_vel",
            "geometry_msgs/Twist",
            {
                "linear": {"x": float(linear), "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": float(angular)},
            },
            adv_key="cmd_vel",
        )

    def _apply_cmd_vel_nav(self, linear, angular):
        """给 velocity_smoother 入口清零，避免只压 /cmd_vel 时 smoothed 仍吐角速度。"""
        if self.sim:
            return True
        return self._ros_publish(
            "/cmd_vel_nav",
            "geometry_msgs/Twist",
            {
                "linear": {"x": float(linear), "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": float(angular)},
            },
            adv_key="cmd_vel_nav",
        )

    def _apply_dock_cmd_vel(self, linear, angular):
        """对接直控速度：双写 /cmd_vel + /cmd_vel_nav，并节流抢占 Nav2。

        仅写 /cmd_vel 时 velocity_smoother/behavior 会持续刷零，表现为贴靠平面卡在
        十余厘米、朝向已齐却超时（现场：直控贴靠超时 平面0.16m/朝向0.0°）。
        """
        moving = abs(float(linear)) > 1e-4 or abs(float(angular)) > 1e-4
        if moving:
            try:
                self._preempt_nav_for_teleop()
            except Exception:
                pass
        ok_out = self._apply_cmd_vel(float(linear), float(angular))
        ok_in = self._apply_cmd_vel_nav(float(linear), float(angular))
        return bool(ok_out or ok_in)

    def _hold_zero_cmd(self, seconds):
        """短时连发零速（内核 ros_prim_local.hold_zero，与 Debug HTTP 同一实现）。"""
        import ros_prim_local
        ros_prim_local.hold_zero(self._zero_both, seconds)

    def _zero_both(self):
        """双路零速：/cmd_vel + /cmd_vel_nav（急停/取消共用注入）。"""
        self._apply_cmd_vel(0.0, 0.0)
        self._apply_cmd_vel_nav(0.0, 0.0)

    def _motion_watchdog(self):
        """断流零速：超过 motion_ttl_ms 无新 motion 则发 0。"""
        while not self._stop.is_set():
            ttl = max(0.1, self.motion_ttl_ms / 1000.0)
            self._stop.wait(min(0.2, ttl / 2.0))
            if self._last_motion_mono <= 0:
                continue
            if (time.time() - self._last_motion_mono) * 1000.0 >= self.motion_ttl_ms:
                self._last_motion_mono = 0.0
                self._apply_cmd_vel(0.0, 0.0)
                if self.sim:
                    print("[agent][sim] motion TTL zero")
