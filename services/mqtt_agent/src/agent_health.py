import math
import subprocess
import time


class HealthMixin:
    @staticmethod
    def _pgrep_count(pattern):
        """pgrep -af 命中行数；实现委托 health_local（与 Debug HTTP 共用）。"""
        from health_local import pgrep_count
        return pgrep_count(pattern)

    def _mapping_proc_count(self):
        """建图进程数；实现委托 health_local（与 Debug HTTP 共用）。"""
        from health_local import mapping_proc_count
        return mapping_proc_count()

    def _halt_after_explore_stop(self):
        """探索自停后取消 Nav2 目标并零速；15s 内最多一次，避免 health 环刷 Cancel。"""
        now = time.time()
        last = float(getattr(self, "_last_explore_halt_ts", 0) or 0)
        if now - last < 15.0:
            return
        self._last_explore_halt_ts = now
        try:
            self._apply_cancel()
            self._apply_cmd_vel(0.0, 0.0)
            self.log.info("explore stopped → cancel Nav2 + zero cmd_vel")
        except Exception as e:
            self.log.warning("explore halt failed: %s", e)

    def _note_odom_msg(self, msg_data, x, y, theta, now):
        """记录 /odom 新鲜度；检测 header stamp 冻住（进程活着但积分假死）。"""
        self._last_odom_mono = float(now)
        self._last_odom_pose = (float(x), float(y), float(theta))
        hdr = (msg_data.get("header") or {}).get("stamp") or {}
        try:
            sec = int(hdr.get("sec") or 0)
            nsec = int(hdr.get("nanosec") or hdr.get("nsec") or 0)
        except Exception:
            sec, nsec = 0, 0
        cur = (sec, nsec)
        if self._last_odom_hdr == cur and cur != (0, 0):
            if self._odom_same_hdr_since <= 0:
                self._odom_same_hdr_since = float(now)
        else:
            self._last_odom_hdr = cur
            self._odom_same_hdr_since = 0.0

    def _odom_age_ms(self):
        last = float(self._last_odom_mono or 0.0)
        if last <= 0:
            return -1
        return int(max(0.0, (time.time() - last) * 1000.0))

    def _odom_is_live(self, max_age_sec=3.0, max_same_hdr_sec=4.0):
        """有近期消息且 header stamp 未长时间冻住。"""
        age = self._odom_age_ms()
        if age < 0 or age > int(max_age_sec * 1000):
            return False
        same_since = float(self._odom_same_hdr_since or 0.0)
        if same_since > 0 and (time.time() - same_since) >= float(max_same_hdr_sec):
            return False
        return True

    def _base_node_alive(self):
        """机载 base_node 进程是否在（不依赖 rosbridge 是否收到 /odom）。"""
        return self._pgrep_count("/ugv_base_node/lib/ugv_base_node/base_node") > 0 or (
            self._pgrep_count("ugv_base_node/base_node") > 0
        )

    def _revive_odom_local(self, reason):
        """本地热启 base_node；60s 冷却，避免抖振。

        rosbridge 间歇退订会造成「假 stale」；若 base_node 仍在，先只重订话题，
        禁止无脑 kill（否则平台 ensureOdomHealthy 采样 stamp2 空 → 导航起不来）。
        """
        now = time.time()
        if now - float(self._last_odom_revive_mono or 0.0) < 60.0:
            return False
        self._last_odom_revive_mono = now
        base_alive = self._base_node_alive()
        # 进程活着：优先重订 rosbridge，避免误杀
        if base_alive and str(reason).startswith(("stale", "never")):
            try:
                self._resubscribe_ros_topics(force=True)
                print("[agent] odom soft-resub reason=%s (base_node alive)" % reason)
            except Exception as e:
                print("[agent] odom soft-resub err:", e)
            self._stop.wait(2.5)
            if self._odom_is_live():
                try:
                    import ops_log_local

                    ops_log_local.note_action(
                        "reviveOdomSoftResub",
                        True,
                        "base_node alive → resub only",
                        context={
                            "reason": str(reason)[:120],
                            "baseNodeAlive": True,
                            "mode": "soft_resub",
                            "odomAgeMs": self._odom_age_ms(),
                        },
                        source="odom_watchdog",
                    )
                except Exception:
                    pass
                return True
            # 仍无消息才硬热启（本轮已占冷却，不会 5s 连环）
        try:
            from stack_local import revive_odom

            ok, msg = revive_odom()
            self._odom_revive_count = int(self._odom_revive_count) + 1
            print("[agent] odom revive reason=%s ok=%s msg=%s" % (reason, ok, msg))
            try:
                import ops_log_local

                ops_log_local.note_action(
                    "reviveOdom",
                    bool(ok),
                    msg or "",
                    context={
                        "reason": str(reason)[:120],
                        "baseNodeAlive": bool(base_alive),
                        "mode": "hard_revive",
                        "odomAgeMs": self._odom_age_ms(),
                        "odomReviveCount": int(self._odom_revive_count),
                    },
                    source="odom_watchdog",
                )
            except Exception:
                pass
            # 给新进程 + rosbridge 发现时间；勿清成 0 以免 reason=never 每分钟连环杀
            self._last_odom_mono = time.time()
            self._last_odom_hdr = None
            self._odom_same_hdr_since = 0.0
            self._odom_boot_revive_done = True
            return bool(ok)
        except Exception as e:
            print("[agent] odom revive err:", e)
            try:
                import ops_log_local

                ops_log_local.note_action(
                    "reviveOdom",
                    False,
                    str(e),
                    context={"reason": str(reason)[:120], "mode": "hard_revive"},
                    source="odom_watchdog",
                )
            except Exception:
                pass
            return False

    def _odom_watchdog_loop(self):
        """/odom 停更、stamp 冻住、或启动后从未收到 → 自动 reviveOdom；并尽量保证 madgwick。

        旧逻辑要求先收到过一帧才 revive；Publisher=0 时 _last_odom_mono 恒 0，永远不自愈，
        探索会卡在 Waiting for costmap、车不动。
        「never」只在开机后尝试一次；之后仅按 stale/冻 stamp 处理，避免 rosbridge
        周期性退订把 never 条件反复点燃。
        """
        # 启动后稍等 rosbridge 订阅
        self._stop.wait(12.0)
        madgwick_tick = 0
        boot_mono = time.time()
        self._odom_boot_revive_done = False
        while not self._stop.is_set():
            try:
                # 每轮都裁双开；0 个时补启。双 madgwick 会让 /imu/data 姿态静止疯转 → AMCL 飘
                madgwick_tick += 1
                if madgwick_tick == 1 or madgwick_tick % 3 == 0:
                    try:
                        from stack_local import ensure_madgwick

                        ok, msg = ensure_madgwick()
                        if madgwick_tick == 1 or (msg and "culled" in str(msg)):
                            print("[agent] ensureMadgwick ok=%s msg=%s" % (ok, msg))
                    except Exception as e:
                        print("[agent] ensureMadgwick err:", e)
                live = self._odom_is_live()
                never = (
                    (not self._odom_boot_revive_done)
                    and self._last_odom_mono <= 0
                    and (time.time() - boot_mono) >= 20.0
                )
                if never:
                    self._odom_boot_revive_done = True
                    self._revive_odom_local("never")
                elif not live:
                    age = self._odom_age_ms()
                    self._revive_odom_local("stale ageMs=%s" % age)
            except Exception as e:
                print("[agent] odom watchdog err:", e)
            self._stop.wait(5.0)

    def build_health_snapshot(self):
        """机载轻量健康快照（仅 ps/pgrep/文件，禁止 ros2 topic info）。

        合成逻辑在 health_local（与 Debug HTTP 同一实现）；本方法只负责：
        ① explore 自停对账副作用（pkill 僵死进程 + 零速，需 ROS 执行器）
        ② 组装 Agent 运行时 ctx 传入共享内核。
        """
        from health_local import build_health, explore_state, nav2_proc_count

        nav2_n = nav2_proc_count()
        explore, explore_stale = explore_state(nav2_count=nav2_n)
        # 探索自停对账：僵死 explore 由 Agent 本地清掉 + 取消目标零速（15s 冷却在 halt 内）
        if explore_stale:
            if explore > 0:
                try:
                    subprocess.call(
                        ["bash", "-lc",
                         "pkill -9 -f 'explore_lite/explore' 2>/dev/null || true; "
                         "pkill -9 -f explore_node 2>/dev/null || true"],
                        timeout=5,
                    )
                except Exception:
                    pass
                explore = 0
            # 保留临时 Nav2，但必须取消目标+零速，否则车会继续开到撞墙
            self._halt_after_explore_stop()
        with self._ros_lock:
            session_local = self._ros_ws is not None
        ctx = {
            "sim": bool(self.sim),
            "session_local": bool(session_local),
            # 仅 Agent 侧允许对账写 onboard_state；Debug HTTP 只读
            "reconcile_status": True,
            "source": "agent-pgrep",
            "nav2_count": int(nav2_n),
            "explore_count": int(explore),
            "explore_stale": bool(explore_stale),
            "last_battery": self._last_battery,
            "last_imu": self._last_imu,
            "last_imu_mono": self._last_imu_mono,
            "imu_fresh_s": self._imu_fresh_s,
            "map_preview_mode": self._map_preview_mode,
            "map_period": self._map_period,
            "live_scan": self._live_scan,
            "scan_uplink": self._want_scan_uplink(),
            "odom_revive_count": self._odom_revive_count,
            "odom_age_ms": self._odom_age_ms(),
            "odom_is_live": self._odom_is_live(),
            "amcl_quality": self._amcl_quality_level(),
            "amcl_cov_x": self._amcl_cov_x,
            "amcl_cov_y": self._amcl_cov_y,
        }
        health = build_health(ctx)
        try:
            if self._control_lease:
                health.update(self._control_lease.snapshot_for_health())
        except Exception:
            pass
        try:
            import lan_host_local

            lan_host_local.enrich_payload(health)
        except Exception:
            pass
        try:
            from peer_acl_local import get_peer_acl

            snap = get_peer_acl().snapshot(include_tokens=False)
            health["peerAclMode"] = snap.get("mode") or "open"
            health["peerCount"] = int(snap.get("peerCount") or 0)
        except Exception:
            pass
        return health

    def _on_mapping_status_changed(self, status, label, detail):
        """建图权威态落盘后立即上行。"""
        try:
            print("[agent] mappingStatus -> %s (%s) %s" % (status, label, (detail or "")[:80]))
            body = {
                "mappingStatus": status,
                "mappingStatusLabel": label,
                "mappingDetail": (detail or "")[:160],
                "mappingRunning": status in ("running", "starting", "stopping", "saving"),
                "ts": int(time.time() * 1000),
            }
            self.publish(
                "telemetry/mapping",
                self.envelope("telemetry", "mapping.status", body),
                qos=1,
            )
            health = self.build_health_snapshot()
            health["mappingStatus"] = status
            health["mappingStatusLabel"] = label
            health["mappingDetail"] = (detail or "")[:160]
            health["mappingRunning"] = status in ("running", "starting", "stopping", "saving")
            self.publish(
                "telemetry/health",
                self.envelope("telemetry", "health.updated", health),
                qos=1,
            )
        except Exception as e:
            print("[agent] mapping status publish err:", e)

    def _on_nav2_status_changed(self, status, label, detail):
        """onboard_state.set_nav2_status 落盘后立即上行，平台/前端不必等周期 health。"""
        try:
            print("[agent] nav2Status -> %s (%s) %s" % (status, label, (detail or "")[:80]))
            body = {
                "nav2Status": status,
                "nav2StatusLabel": label,
                "nav2Detail": (detail or "")[:160],
                "nav2Running": status in ("running", "starting", "stopping"),
                "ts": int(time.time() * 1000),
            }
            # 先发轻量包：不经 build_health 对账，保证 starting/stopping 原样到达平台
            self.publish(
                "telemetry/nav2",
                self.envelope("telemetry", "nav2.status", body),
                qos=1,
            )
            # 再发完整 health，但用刚写入的权威态覆盖（防对账抖一下）
            health = self.build_health_snapshot()
            health["nav2Status"] = status
            health["nav2StatusLabel"] = label
            health["nav2Detail"] = (detail or "")[:160]
            health["nav2Running"] = status in ("running", "starting", "stopping")
            health["nav2"] = health["nav2Running"]
            self.publish(
                "telemetry/health",
                self.envelope("telemetry", "health.updated", health),
                qos=1,
            )
        except Exception as e:
            print("[agent] nav2 status uplink err:", e)

    @staticmethod
    def _quat_to_rpy_deg(ori):
        """sensor_msgs/Imu orientation → roll/pitch/yaw 度。"""
        if not isinstance(ori, dict):
            return None
        try:
            x = float(ori.get("x") or 0.0)
            y = float(ori.get("y") or 0.0)
            z = float(ori.get("z") or 0.0)
            w = float(ori.get("w") if ori.get("w") is not None else 1.0)
        except Exception:
            return None
        sinr = 2.0 * (w * x + y * z)
        cosr = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)
        siny = 2.0 * (w * z + x * y)
        cosy = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny, cosy)
        return {
            "roll": round(roll * 180.0 / math.pi, 2),
            "pitch": round(pitch * 180.0 / math.pi, 2),
            "yaw": round(yaw * 180.0 / math.pi, 2),
        }

    def _on_imu_msg(self, msg_data, now=None):
        """真 IMU 帧 → telemetry/imu（有设备才发；限频）。"""
        now = now if now is not None else time.time()
        ori = None
        if isinstance(msg_data, dict):
            ori = msg_data.get("orientation")
            # 偶发带 header 的嵌套
            if ori is None and isinstance(msg_data.get("imu"), dict):
                ori = msg_data["imu"].get("orientation")
        rpy = self._quat_to_rpy_deg(ori)
        if not rpy:
            return
        self._last_imu_mono = now
        payload = {
            "present": True,
            "source": "ig2",
            "topic": "/imu/ig2/data",
            "roll": rpy["roll"],
            "pitch": rpy["pitch"],
            "yaw": rpy["yaw"],
            "orientation": {
                "x": float(ori.get("x") or 0.0),
                "y": float(ori.get("y") or 0.0),
                "z": float(ori.get("z") or 0.0),
                "w": float(ori.get("w") if ori.get("w") is not None else 1.0),
            },
            "ts": int(now * 1000),
        }
        gyr = msg_data.get("angular_velocity") if isinstance(msg_data, dict) else None
        acc = msg_data.get("linear_acceleration") if isinstance(msg_data, dict) else None
        if isinstance(gyr, dict):
            payload["gyro"] = {
                "x": float(gyr.get("x") or 0.0),
                "y": float(gyr.get("y") or 0.0),
                "z": float(gyr.get("z") or 0.0),
            }
        if isinstance(acc, dict):
            payload["accel"] = {
                "x": float(acc.get("x") or 0.0),
                "y": float(acc.get("y") or 0.0),
                "z": float(acc.get("z") or 0.0),
            }
        self._last_imu = payload
        period = 1.0 / max(self._imu_hz, 0.1)
        if (now - self._last_imu_pub_mono) < period:
            return
        self._last_imu_pub_mono = now
        try:
            self.publish(
                "telemetry/imu",
                self.envelope("telemetry", "imu.updated", payload),
                qos=0,
            )
        except Exception as e:
            print("[agent] imu publish err:", e)

    def _publish_ops_event(self, entry):
        """机载运维日志单条上行 → event/ops（平台转 WS ops.appended）。"""
        try:
            body = entry if isinstance(entry, dict) else {"raw": str(entry)}
            self.publish(
                "event/ops",
                self.envelope("event", "ops.appended", body),
                qos=1,
            )
        except Exception as e:
            print("[agent] ops publish err:", e)

    def _publish_voice_audio_event(self, params):
        """机载语音偏好变更 → event/voiceAudio（平台落库，双向同步）。"""
        try:
            import time as _time

            src = params if isinstance(params, dict) else {}
            body = src.get("params") if isinstance(src.get("params"), dict) else src
            keys = (
                "captureSource",
                "digitalGain",
                "micCapturePct",
                "ttsVolume",
                "ttsSpeaker",
                "liveAsrEnabled",
                "voiceControlEnabled",
                "wakeWord",
                "wakeAliases",
                "wakeSessionSec",
                "micDenoiseEnabled",
                "micDenoiseStrength",
                "intentBackend",
                "ollamaModel",
                "ollamaUrl",
                "ollamaTimeoutSec",
            )
            payload = {k: body.get(k) for k in keys if k in body}
            if not payload:
                return
            payload["tsMs"] = int(_time.time() * 1000)
            self.publish(
                "event/voiceAudio",
                self.envelope("event", "voiceAudio.updated", payload),
                qos=1,
            )
        except Exception as e:
            print("[agent] voiceAudio event err:", e)

    def _poll_voice_audio_changed(self):
        """轮询 :8020 待同步快照（调试台直写 :8020 不经 MQTT set 时）。"""
        try:
            import json as _json
            import os
            import urllib.request

            hosts = []
            env_h = (os.environ.get("XDZS_TTS_HOST") or "").strip()
            if env_h:
                hosts.append(env_h)
            hosts.extend(["127.0.0.1", "172.17.0.1"])
            last_seq = int(getattr(self, "_voice_audio_notify_seq", 0) or 0)
            for host in hosts:
                try:
                    url = (
                        "http://%s:8020/robot_platform/tts/voice-audio/changed?since=%s"
                        % (host, last_seq)
                    )
                    with urllib.request.urlopen(url, timeout=2.5) as resp:
                        raw = resp.read(4096) or b"{}"
                    data = _json.loads(raw.decode("utf-8", "replace") or "{}")
                    if not isinstance(data, dict):
                        return
                    if not data.get("changed"):
                        if data.get("seq") is not None:
                            self._voice_audio_notify_seq = int(data.get("seq") or last_seq)
                        return
                    self._voice_audio_notify_seq = int(data.get("seq") or last_seq)
                    self._publish_voice_audio_event(data.get("params") or {})
                    return
                except Exception:
                    continue
        except Exception as e:
            print("[agent] voiceAudio poll err:", e)

    def _publish_health(self):
        try:
            health = self.build_health_snapshot()
            try:
                import ops_log_local

                ops_log_local.observe_health(health)
            except Exception:
                pass
            self.publish(
                "telemetry/health",
                self.envelope("telemetry", "health.updated", health),
                qos=1,
            )
        except Exception as e:
            print("[agent] health publish err:", e)

    def _sync_mapping_live_from_process(self):
        """平台常走 SSH 启建图，未必发 MQTT startMapping。

        以 gmapping / async_slam_toolbox 进程为准武装雷达预览，否则会一直「等待雷达数据」。
        """
        mapping_proc = self._mapping_proc_count()
        want = mapping_proc > 0
        # rosbridge 未连上时不武装：否则 /scan 订失败且 health 线程空转刷日志
        if want and not self._mapping_active:
            if self._ros_ws is None:
                return
            print("[agent] detect mapping proc → arm scan live preview")
            self._begin_mapping_pose_origin()
        elif (not want) and self._mapping_active:
            # 仅当非 MQTT stack 路径武装时，随进程消失收口；
            # 若刚 MQTT stop 已 _end，这里 want=False 且 active=False，无操作。
            print("[agent] mapping proc gone → disarm scan live preview")
            self._end_mapping_pose_origin()
        elif want and self._mapping_active:
            # 已武装但订阅丢了（rosbridge 重连）→ 按模式补订
            need_scan = self._map_preview_mode == "scan" and not self._scan_sub_active
            need_map = self._map_preview_mode == "grid" and not self._map_sub_active
            if need_scan or need_map:
                self._apply_mapping_preview_subs()
        elif (not want) and self._want_scan_uplink() and not self._scan_sub_active:
            # 非建图 liveScan：rosbridge 重连后补订 /scan
            if self._ros_ws is not None:
                self._refresh_scan_subscription()

    def _health_loop(self):
        """周期上报 health；首包尽快发出，避免平台仍走 SSH。"""
        self._stop.wait(1.0)
        while not self._stop.is_set():
            try:
                self._sync_mapping_live_from_process()
            except Exception as e:
                print("[agent] mapping live sync err:", e)
            try:
                self._poll_voice_audio_changed()
            except Exception as e:
                print("[agent] voiceAudio poll loop err:", e)
            self._publish_health()
            self._stop.wait(max(2.0, float(self.health_period or 10.0)))
