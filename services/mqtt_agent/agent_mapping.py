import json
import math
import queue
import threading
import time


class MappingMixin:
    def _handle_map(self, payload, request_id, root):
        """地图运维：只收 URL，本机拉取落盘（对齐无人机航线取址）。"""
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("map.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["map"] = int(self._cmd_stats.get("map") or 0) + 1

        def _run():
            try:
                from map_local import execute as map_execute

                # 仅串行写盘；网络拉/传不要长时间占锁，否则 push/delete 会被同步拖死
                if action in ("listMaps", "deleteMap"):
                    with self._map_lock:
                        ok, msg = map_execute(action, payload, sim=self.sim)
                else:
                    ok, msg = map_execute(action, payload, sim=self.sim)
                if self.sim:
                    print(
                        "[agent][sim] map action=%s payload=%s"
                        % (action, json.dumps(payload, ensure_ascii=False)[:200])
                    )
                else:
                    print(
                        "[agent] map action=%s ok=%s msg=%s"
                        % (action, ok, (msg or "")[:160])
                    )
                # listMaps 成功时 msg 为 JSON 目录列表，原样回传
                self.publish_ack(request_id, ok, action, msg or "")
            except Exception as e:
                print("[agent] map action=%s EXC %s" % (action, e))
                self.publish_ack(request_id, False, action or "map", "操作失败，请稍后重试")

        threading.Thread(target=_run, name="map-" + (action or "noop"), daemon=True).start()

    def _map_preview_mode_snapshot(self):
        """建图预览模式快照（供 ack / health）。"""
        return {
            "mode": self._map_preview_mode,
            "periodSec": float(self._map_period or 2.0),
            "maxSide": int(self._map_max_side or 160),
            "scanSub": bool(self._scan_sub_active),
            "mapSub": bool(self._map_sub_active),
            "mappingActive": bool(self._mapping_active),
            "liveScan": bool(self._live_scan),
            "scanUplink": bool(self._want_scan_uplink()),
        }

    def _live_scan_snapshot(self):
        """实时雷达上行快照（与建图 scan 预览共用管道）。"""
        return {
            "liveScan": bool(self._live_scan),
            "scanSub": bool(self._scan_sub_active),
            "scanUplink": bool(self._want_scan_uplink()),
            "mappingActive": bool(self._mapping_active),
            "mapPreviewMode": self._map_preview_mode,
            "periodSec": float(self._scan_period or 0.5),
            "maxBeams": int(self._scan_max_beams or 120),
        }

    def _want_scan_uplink(self):
        """是否应订 /scan 并抽稀上行（建图雷达预览 或 非 grid 时的 liveScan）。"""
        if self._mapping_active and self._map_preview_mode == "scan":
            return True
        if self._live_scan:
            # 建图 grid 预览互斥占用 /map，此时不上行 scan
            if self._mapping_active and self._map_preview_mode == "grid":
                return False
            return True
        return False

    def _set_live_scan(self, enabled):
        """开关非建图时的实时雷达上行；管道仍是 _publish_scan_preview。"""
        if isinstance(enabled, str):
            v = enabled.strip().lower() in ("1", "true", "yes", "on")
        else:
            v = bool(enabled)
        prev = bool(self._live_scan)
        self._live_scan = v
        self._refresh_scan_subscription()
        print("[agent] liveScan %s -> %s uplink=%s" % (prev, v, self._want_scan_uplink()))
        return True, json.dumps(self._live_scan_snapshot(), ensure_ascii=False)

    def _refresh_scan_subscription(self):
        """按 _want_scan_uplink 武装或退订 /scan。"""
        self._set_scan_subscription(self._want_scan_uplink())

    def _set_map_preview_mode(self, mode):
        """运行时切换建图预览：scan|grid；仅影响上行，不改 map_saver 成图。"""
        m = str(mode or "").strip().lower()
        if m in ("radar", "lidar"):
            m = "scan"
        if m in ("map", "occupancy", "occupancygrid"):
            m = "grid"
        if m not in ("scan", "grid"):
            return False, "mode 须为 scan 或 grid"
        prev = self._map_preview_mode
        self._map_preview_mode = m
        self._map_live_preview = m == "grid"
        if self._mapping_active:
            self._apply_mapping_preview_subs()
        else:
            self._refresh_scan_subscription()
        print(
            "[agent] mapPreviewMode %s -> %s period=%.1fs"
            % (prev, m, float(self._map_period or 2.0))
        )
        return True, json.dumps(self._map_preview_mode_snapshot(), ensure_ascii=False)

    def _apply_mapping_preview_subs(self):
        """按当前预览模式武装/退订 /scan 与 /map（互斥，避免 telemetry/map 抢道）。"""
        if not self._mapping_active:
            self._set_map_subscription(False)
            self._refresh_scan_subscription()
            return
        if self._map_preview_mode == "grid":
            self._set_scan_subscription(False)
            self._set_map_subscription(True)
        else:
            self._set_map_subscription(False)
            self._set_scan_subscription(True)

    def _set_map_subscription(self, enabled):
        """建图 OccupancyGrid 预览。仅 mode=grid 且建图会话时订 /map。"""
        want = bool(enabled) and self._map_preview_mode == "grid"
        if not want:
            if self._map_sub_active:
                self._unsubscribe_topic("/map")
                self._map_sub_active = False
                try:
                    while True:
                        self._map_job_q.get_nowait()
                except Exception:
                    pass
                print("[agent] /map unsubscribed (mode=%s)" % self._map_preview_mode)
            return
        # 低频率：period 默认 2s → throttle 约 1Hz；rosbridge 侧再靠队列丢旧
        hz = 1.0 / max(float(self._map_period or 2.0), 1.0)
        thr = max(1, min(2, int(round(hz))))
        self._unsubscribe_topic("/map")
        ok = self._subscribe_topic(
            "/map",
            typ="",
            throttle_rate=thr,
            queue_length=1,
        )
        self._map_sub_active = bool(ok)
        print("[agent] /map subscribe ok=%s throttle=%sHz period=%.1fs" % (
            ok, thr, float(self._map_period or 2.0)
        ))

    def _scan_frame_to_base_yaw(self, frame_id):
        """雷达消息坐标系 → base_link 的 yaw（弧度）。

        预览上行必须先转到车体系：angle=0 表示车头前方。
        禁止把机型安装角丢给前端按档案 if/else。
        """
        fid = str(frame_id or "").strip().lstrip("/")
        if fid in ("base_link", "base_footprint"):
            return 0.0
        hp = str(self._hw_profile_name() or "").strip().lower()
        # 原型机：static TF base_link→laser yaw=0
        if hp == "xdzs_ugv" or hp.startswith("xdzs_"):
            return 0.0
        # 微雪：URDF base_lidar_link yaw=π/2（与 stack_local 静态 TF 一致）
        return math.pi / 2.0

    def _publish_scan_preview(self, msg_data):
        """LaserScan 抽稀后上行 telemetry/scan（建图雷达预览与 liveScan 共用）。

        角度统一旋到 base_link（车头=0），前端只按车体系画，不再按 hwProfile 补角。
        """
        if not self._want_scan_uplink():
            return
        now = time.time()
        if (now - float(self._last_scan_mono or 0.0)) < max(0.2, float(self._scan_period or 0.5)):
            return
        ranges = msg_data.get("ranges")
        if not isinstance(ranges, list) or not ranges:
            return
        try:
            angle_min = float(msg_data.get("angle_min") or 0.0)
            angle_inc = float(msg_data.get("angle_increment") or 0.0)
            range_max = float(msg_data.get("range_max") or 12.0)
        except Exception:
            return
        header = msg_data.get("header") if isinstance(msg_data.get("header"), dict) else {}
        frame_id = header.get("frame_id") or msg_data.get("frame_id") or ""
        yaw_to_base = float(self._scan_frame_to_base_yaw(frame_id))
        # 输出端对齐：angleMin 已是车体系（前方=0，CCW 为正，ROS 惯例）
        angle_min_base = angle_min + yaw_to_base
        n = len(ranges)
        max_beams = max(36, int(self._scan_max_beams or 120))
        step = max(1, int(math.ceil(float(n) / float(max_beams))))
        out = []
        hits = 0
        for i in range(0, n, step):
            try:
                v = float(ranges[i])
            except Exception:
                out.append(0.0)
                continue
            # NaN / inf / 顶格量程（常为无回波）视为无效
            if v != v or v < 0.05 or v >= (range_max * 0.995):
                out.append(0.0)
            else:
                out.append(round(v, 3))
                hits += 1
        payload = {
            "kind": "scan",
            "frame": "base_link",
            "anglesInBase": True,
            "srcFrame": str(frame_id or ""),
            "yawToBase": round(yaw_to_base, 6),
            "angleMin": angle_min_base,
            "angleIncrement": angle_inc * step,
            "rangeMax": range_max,
            "ranges": out,
            "beamCount": len(out),
            "hitCount": hits,
            "srcBeamCount": n,
            "downsampleStep": step,
            "ts": int(now * 1000),
        }
        self._last_scan_mono = now
        # 走 telemetry/map：旧 jar 只转发 map，前端 normalize 认 kind=scan。
        # 同时发 telemetry/scan，供已热更 jar 的 scan.updated 路径。
        env_map = self.envelope("telemetry", "map.updated", payload)
        self.publish("telemetry/map", env_map, qos=0)
        self.publish(
            "telemetry/scan",
            self.envelope("telemetry", "scan.updated", payload),
            qos=0,
        )
        if not self._scan_logged:
            self._scan_logged = True
            print(
                "[agent] scan preview uplink beams=%s hits=%s (src=%s step=%s "
                "frame=%s yawToBase=%.3f anglesInBase=1)"
                % (len(out), hits, n, step, frame_id or "?", yaw_to_base)
            )

    def _enqueue_map_preview(self, msg_data):
        """把 /map 丢给后台线程；队列满则丢旧保新，recv 线程尽快回到遥控。"""
        if not self._mapping_active:
            return
        now = time.time()
        if (now - self._last_map_mono) < max(0.5, self._map_period):
            return
        try:
            self._map_job_q.put_nowait(msg_data)
        except queue.Full:
            try:
                self._map_job_q.get_nowait()
            except Exception:
                pass
            try:
                self._map_job_q.put_nowait(msg_data)
            except Exception:
                pass
            self._map_drop_count = int(self._map_drop_count) + 1
            if self._map_drop_count in (1, 5, 20) or self._map_drop_count % 50 == 0:
                print("[agent] map preview drop old jobs count=%s" % self._map_drop_count)

    def _map_preview_worker(self):
        """后台下采样 OccupancyGrid，避免堵 rosbridge recv/cmd_vel。"""
        while not self._stop.is_set():
            try:
                msg_data = self._map_job_q.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._publish_map_preview(msg_data)
            except Exception as e:
                print("[agent] map preview worker err:", e)

    def _publish_map_preview(self, msg_data):
        """OccupancyGrid 下采样后上行 telemetry/map（建图预览）。"""
        now = time.time()
        if (now - self._last_map_mono) < max(0.5, self._map_period):
            return
        info = msg_data.get("info") or {}
        data = msg_data.get("data")
        header = msg_data.get("header") or {}
        stamp = header.get("stamp") or {}
        try:
            stamp_sec = int(stamp.get("sec") or 0)
            stamp_nsec = int(stamp.get("nanosec") or stamp.get("nsec") or 0)
        except Exception:
            stamp_sec, stamp_nsec = 0, 0
        map_stamp = (stamp_sec, stamp_nsec)
        # 机载 /map 卡在首扫时 stamp 不变：勿反复上行，否则页面「更新时间」一直跳、图却不动
        if self._last_map_stamp is not None and map_stamp == self._last_map_stamp and map_stamp != (0, 0):
            return
        try:
            src_w = int(info.get("width") or 0)
            src_h = int(info.get("height") or 0)
            resolution = float(info.get("resolution") or 0.05)
        except Exception:
            return
        if src_w <= 0 or src_h <= 0 or not isinstance(data, list) or not data:
            return
        max_side = max(64, int(self._map_max_side or 256))
        step = 1
        if src_w > max_side or src_h > max_side:
            step = int(math.ceil(max(float(src_w) / max_side, float(src_h) / max_side)))
            step = max(1, step)
        out_w = max(1, src_w // step)
        out_h = max(1, src_h // step)
        out_res = resolution * step
        out = []
        # 按行抽样，控制 MQTT 体积
        for y in range(out_h):
            src_y = min(src_h - 1, y * step)
            row_base = src_y * src_w
            for x in range(out_w):
                src_x = min(src_w - 1, x * step)
                idx = row_base + src_x
                if 0 <= idx < len(data):
                    try:
                        out.append(int(data[idx]))
                    except Exception:
                        out.append(-1)
                else:
                    out.append(-1)
        origin = ((info.get("origin") or {}).get("position")) or {}
        try:
            ox = float(origin.get("x") or 0.0)
            oy = float(origin.get("y") or 0.0)
        except Exception:
            ox, oy = 0.0, 0.0
        # 优先用 OccupancyGrid 时间戳，避免「位姿在动、图未变」时本地 now 假装在更新
        if stamp_sec > 0:
            ts_ms = int(stamp_sec * 1000 + stamp_nsec / 1e6)
        else:
            ts_ms = int(now * 1000)
        payload = {
            "kind": "grid",
            "width": out_w,
            "height": out_h,
            # 预览图分辨率（已含下采样 step）；机载真分辨率见 fullResolution
            "resolution": out_res,
            "data": out,
            "fullWidth": src_w,
            "fullHeight": src_h,
            "fullResolution": resolution,
            "downsampleStep": step,
            "downsampled": step > 1,
            "origin": {"x": ox, "y": oy},
            "mapStamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
            "ts": ts_ms,
        }
        self._last_map_mono = now
        self._last_map_stamp = map_stamp
        self.publish(
            "telemetry/map",
            self.envelope("telemetry", "map.updated", payload),
            qos=0,
        )
        if not self._map_logged:
            self._map_logged = True
            print(
                "[agent] map preview uplink %sx%s (src %sx%s step=%s)"
                % (out_w, out_h, src_w, src_h, step)
            )

    def _begin_mapping_pose_origin(self):
        """建图启动：下一帧 odom 锁存为相对显示原点。

        不推假 (0,0,0)。落图优先 /robot_pose（map）；无则短时回退绝对 odom。
        相对量走 relX/relY（状态栏从 0 起）。
        """
        self._mapping_active = True
        self._mapping_pose_origin = None
        self._mapping_rel = (0.0, 0.0, 0.0)
        self._last_mapping_map_pose_mono = 0.0
        self._scan_logged = False
        self._map_logged = False
        self._apply_mapping_preview_subs()
        print(
            "[agent] mapping armed previewMode=%s (scan|grid toggle; full map on save)"
            % self._map_preview_mode
        )

    def _end_mapping_pose_origin(self):
        self._mapping_active = False
        self._mapping_pose_origin = None
        self._mapping_rel = (0.0, 0.0, 0.0)
        self._last_mapping_map_pose_mono = 0.0
        self._set_map_subscription(False)
        # 停建图后若 liveScan 开着，继续共用同一 /scan 上行
        self._refresh_scan_subscription()

    def _relative_mapping_odom(self, x, y, theta):
        """建图位姿相对启动原点；首帧锁存后返回 (0,0,Δθ≈0)。

        Δθ 用 atan2 归一到 (-π,π]，避免跨 ±π 跳变。
        近似静止（位移<2cm 且 |Δθ|<8°）时强制显示 0，避免开局轮式/IMU 噪声像「没动却有偏角」。
        """
        if self._mapping_pose_origin is None:
            self._mapping_pose_origin = (float(x), float(y), float(theta))
            print(
                "[agent] mapping pose origin locked x=%.3f y=%.3f th=%.3f"
                % (x, y, theta)
            )
            return 0.0, 0.0, 0.0
        ox, oy, ot = self._mapping_pose_origin
        dx = float(x) - ox
        dy = float(y) - oy
        # 航向差归一化，勿直接相减
        dth = math.atan2(math.sin(float(theta) - ot), math.cos(float(theta) - ot))
        # 死区过大时指针几乎不转；3° 够压开局噪声
        if (dx * dx + dy * dy) < (0.02 * 0.02) and abs(dth) < math.radians(3.0):
            return 0.0, 0.0, 0.0
        return dx, dy, dth
