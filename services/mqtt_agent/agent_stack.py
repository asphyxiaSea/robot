import json
import os
import threading
import time
from agent_shared import _AGENT_DIR


class StackMixin:
    def _handle_stack(self, payload, request_id, root):
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("stack.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["stack"] += 1

        # 建图预览模式：须改 Agent 订阅态，不经 stack_local
        if action in ("getMapPreviewMode", "setMapPreviewMode"):
            def _run_preview():
                try:
                    if action == "getMapPreviewMode":
                        body = self._map_preview_mode_snapshot()
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            json.dumps(body, ensure_ascii=False),
                        )
                        return
                    mode = payload.get("mode")
                    period = payload.get("periodSec")
                    if period is not None:
                        try:
                            self._map_period = max(1.0, min(10.0, float(period)))
                        except Exception:
                            pass
                    max_side = payload.get("maxSide")
                    if max_side is not None:
                        try:
                            self._map_max_side = max(64, min(256, int(max_side)))
                        except Exception:
                            pass
                    ok, msg = self._set_map_preview_mode(mode)
                    self.publish_ack(request_id, bool(ok), action, msg or "")
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_preview, name="stack-" + action, daemon=True
            ).start()
            return

        # 实时雷达上行（与建图 scan 预览共用管道；仅门禁/开关）
        if action in ("getLiveScan", "setLiveScan"):
            def _run_live_scan():
                try:
                    if action == "getLiveScan":
                        body = self._live_scan_snapshot()
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            json.dumps(body, ensure_ascii=False),
                        )
                        return
                    enabled = payload.get("enabled")
                    if enabled is None:
                        enabled = payload.get("live")
                    if enabled is None:
                        enabled = payload.get("liveScan")
                    ok, msg = self._set_live_scan(enabled)
                    self.publish_ack(request_id, bool(ok), action, msg or "")
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_live_scan, name="stack-" + action, daemon=True
            ).start()
            return

        # 近距超声闸参数：热改运行时 + 落盘；不经 stack_local
        if action in ("getProximityParams", "setProximityParams"):
            def _run_prox():
                try:
                    from proximity_local import apply_params, params_snapshot

                    if action == "getProximityParams":
                        body = params_snapshot()
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            json.dumps(body, ensure_ascii=False),
                        )
                        return
                    ok, msg, snap = apply_params(payload or {}, persist=True)
                    self.publish_ack(
                        request_id,
                        bool(ok),
                        action,
                        json.dumps(snap, ensure_ascii=False) if ok else (msg or "set failed"),
                    )
                    if ok:
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_prox, name="stack-" + action, daemon=True
            ).start()
            return

        # 语音/音频偏好：经宿主机 :8020（机载权威）
        if action in ("getVoiceAudioParams", "setVoiceAudioParams"):
            def _run_voice_audio():
                try:
                    from tts_play_local import get_voice_audio_params, set_voice_audio_params

                    if action == "getVoiceAudioParams":
                        ok, body = get_voice_audio_params(payload or {})
                        self.publish_ack(
                            request_id,
                            bool(ok),
                            action,
                            json.dumps(body, ensure_ascii=False)
                            if isinstance(body, dict)
                            else str(body or ""),
                        )
                        return
                    ok, body = set_voice_audio_params(payload or {})
                    self.publish_ack(
                        request_id,
                        bool(ok),
                        action,
                        json.dumps(body, ensure_ascii=False)
                        if isinstance(body, dict)
                        else str(body or "set failed"),
                    )
                    if ok:
                        try:
                            # 双向同步：机载已生效 → 上行平台落库
                            self._publish_voice_audio_event(
                                body if isinstance(body, dict) else {}
                            )
                        except Exception:
                            pass
                        try:
                            self._publish_health()
                        except Exception:
                            pass
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_voice_audio, name="stack-" + action, daemon=True
            ).start()
            return

        # 3D 车模：只收 URL 自拉落盘；不经 stack_local
        if action in (
            "pushVisualModel",
            "listVisualModels",
            "setActiveVisualModel",
            "removeVisualModel",
        ):
            def _run_visual():
                try:
                    from visual_local import execute as visual_execute

                    ok, msg = visual_execute(action, payload or {}, sim=self.sim)
                    self.publish_ack(
                        request_id, bool(ok), action, (msg or "") if ok else (msg or "visual failed")
                    )
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_visual, name="stack-" + action, daemon=True
            ).start()
            return

        # 运维日志列表：机载权威；不经 stack_local
        if action == "listOpsLog":
            def _run_ops_list():
                try:
                    import ops_log_local

                    limit = 100
                    module = None
                    level = None
                    since_ms = None
                    if isinstance(payload, dict):
                        if payload.get("limit") is not None:
                            try:
                                limit = int(payload.get("limit"))
                            except Exception:
                                pass
                        module = payload.get("module")
                        level = payload.get("level")
                        if payload.get("sinceMs") is not None:
                            try:
                                since_ms = int(payload.get("sinceMs"))
                            except Exception:
                                since_ms = None
                    rows = ops_log_local.list_entries(
                        limit=limit, module=module, level=level, since_ms=since_ms
                    )
                    body = {"items": rows, "count": len(rows)}
                    self.publish_ack(
                        request_id, True, action, json.dumps(body, ensure_ascii=False)
                    )
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))

            threading.Thread(
                target=_run_ops_list, name="stack-listOpsLog", daemon=True
            ).start()
            return

        # 调试台无 SSH：经 MQTT 重启 Agent / sensor_hub（不依赖调试参数里的 SSH）
        if action in ("restartAgent", "restartSensorHub"):
            with self._upgrade_lock:
                upgrading = bool(self._upgrade_inflight)
            with self._restart_lock:
                if upgrading:
                    self.publish_ack(request_id, False, action, "升级进行中，请稍后再重启")
                    return
                if action in self._restart_pending:
                    # 重复下发：幂等成功（Agent 已在退出 / hub 已在重启）
                    self.publish_ack(
                        request_id,
                        True,
                        action,
                        "重启已在进行中，请勿重复点击",
                    )
                    return
                if self._restart_pending:
                    self.publish_ack(
                        request_id,
                        False,
                        action,
                        "另一重启进行中，请稍后再试",
                    )
                    return
                self._restart_pending.add(action)

            def _run_restart():
                try:
                    if action == "restartAgent":
                        self.publish_ack(
                            request_id,
                            True,
                            action,
                            "Agent 将在约 1.5s 后退出并由 systemd 拉起",
                        )
                        try:
                            self._publish_health()
                        except Exception:
                            pass

                        def _die():
                            time.sleep(1.5)
                            print("[agent] restartAgent → exit for systemd relaunch")
                            os._exit(0)

                        threading.Thread(
                            target=_die, name="restart-agent", daemon=True
                        ).start()
                        return

                    # restartSensorHub：HTTP POST 宿主机 hub，让其自退并由 systemd 拉起
                    ok, msg = self._restart_sensor_hub_http()
                    self.publish_ack(request_id, bool(ok), action, msg or "")
                except Exception as e:
                    self.publish_ack(request_id, False, action, str(e))
                finally:
                    if action == "restartSensorHub":
                        with self._restart_lock:
                            self._restart_pending.discard(action)

            threading.Thread(
                target=_run_restart, name="stack-" + action, daemon=True
            ).start()
            return

        def _run():
            try:
                from stack_local import execute as stack_execute

                with self._stack_lock:
                    ok, msg = stack_execute(action, payload, sim=self.sim)
                if self.sim:
                    print(
                        "[agent][sim] stack action=%s payload=%s"
                        % (action, json.dumps(payload, ensure_ascii=False)[:200])
                    )
                else:
                    print(
                        "[agent] stack action=%s ok=%s msg=%s"
                        % (action, ok, (msg or "")[:120])
                    )
                # 运维日志：栈写操作带 context（业务端可订 event/ops）
                try:
                    import ops_log_local

                    ops_log_local.note_action(
                        action,
                        ok,
                        msg or "",
                        context={"via": "mqtt", "requestId": request_id or ""},
                        source="mqtt_stack",
                    )
                except Exception:
                    pass
                # 成功也带回 msg（saveMapping 需 JSON dir；start/stop 可带状态串）
                self.publish_ack(
                    request_id, ok, action, (msg or "") if ok else (msg or "stack failed")
                )
                if ok and action == "startMapping":
                    self._begin_mapping_pose_origin()
                elif ok and action in ("stopMapping", "startNav2"):
                    self._end_mapping_pose_origin()
                # 启停结束立刻再发一包 health（starting/stopping 已在落盘时即时上行）
                if action in (
                    "startMapping", "stopMapping", "saveMapping", "startNav2", "stopNav2"
                ):
                    try:
                        self._publish_health()
                    except Exception:
                        pass
                # 启栈后话题才出现：强制重订，避免早期空订导致无 pose/map 上行
                if ok and action in (
                    "ensureChassis",
                    "lidarStart",
                    "lidarRestart",
                    "startNav2",
                    "startMapping",
                    "reviveOdom",
                ):
                    time.sleep(2.0)
                    self._resubscribe_ros_topics(force=True)
                    try:
                        self._publish_health()
                    except Exception:
                        pass
            except Exception as e:
                self.publish_ack(request_id, False, action or "stack", str(e))

        threading.Thread(target=_run, name="stack-" + action, daemon=True).start()

    def _restart_sensor_hub_http(self):
        """经 HTTP 让宿主机 sensor_hub 自退并由 systemd 拉起；不依赖 SSH。"""
        try:
            from proximity_local import _hub_base_candidates
            bases = list(_hub_base_candidates() or [])
        except Exception:
            bases = []
        if not bases:
            bases = ["http://127.0.0.1:18765", "http://172.17.0.1:18765"]
        last = ""
        for base in bases:
            url = str(base).rstrip("/") + "/api/admin/restart"
            try:
                import urllib.request as _ur

                req = _ur.Request(url, data=b"{}")
                req.add_header("Content-Type", "application/json")
                resp = _ur.urlopen(req, timeout=3.0)
                try:
                    body = resp.read().decode("utf-8", "replace")
                finally:
                    try:
                        resp.close()
                    except Exception:
                        pass
                if resp.getcode() and int(resp.getcode()) < 300:
                    return True, "已请求重启 sensor_hub (%s) %s" % (url, (body or "")[:80])
                last = "http %s" % resp.getcode()
            except Exception as e:
                last = str(e)[:100]
                continue
        return False, "无法触达 sensor_hub 重启接口（需 :18765 可达且已支持 /api/admin/restart）：" + (
            last or "unknown"
        )

    def _hw_profile_name(self):
        """当前硬件档案名；缺省 weixue_ugv。委托 health_local（与 Debug HTTP 同源）。"""
        from health_local import hw_profile_name
        return hw_profile_name(agent_dir=_AGENT_DIR)
