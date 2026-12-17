import json
import os
import threading
import time
from agent_shared import NAV_STATUS_TEXT


class NavigationMixin:
    def _handle_mission(self, payload, request_id, root):
        """任务占位/模式/泊位/速度链：机载权威态，减少平台 Redis 空窗干扰。"""
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("mission.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["mission"] = int(self._cmd_stats.get("mission") or 0) + 1
        try:
            from onboard_state import (
                claim_mission,
                update_mission_phase,
                release_mission,
                try_set_mode,
                set_home,
                set_vel_chain,
                snapshot_for_health,
                load_state,
                MODE_NAV,
                MODE_IDLE,
            )

            ok = True
            msg = ""
            force = bool(payload.get("force"))
            if action in ("start", "claim"):
                ok, res = claim_mission(payload, force=force)
                msg = "" if ok else str(res)
            elif action in ("phase", "updatePhase"):
                ok, res = update_mission_phase(payload.get("phase"), payload)
                msg = "" if ok else str(res)
            elif action in ("finish", "clear", "release"):
                keep = payload.get("keepMode")
                if keep is None:
                    # 正式 Nav2 仍在则保留 NAV，否则 IDLE
                    nav2 = self._pgrep_count("navigation_launch.py") > 0 or \
                           self._pgrep_count("/opt/ros/humble/lib/nav2_") > 0
                    keep = MODE_NAV if nav2 else MODE_IDLE
                ok, res = release_mission(keep_mode=str(keep))
                msg = "" if ok else str(res)
            elif action in ("abort", "stop"):
                ok, res = release_mission(keep_mode=MODE_NAV)
                msg = "" if ok else str(res)
                # 同步零速+取消导航，避免占位清了车还在跑
                try:
                    self._apply_cmd_vel(0.0, 0.0)
                    self._apply_cmd_vel_nav(0.0, 0.0)
                    self._apply_cancel()
                except Exception:
                    pass
            elif action in ("setMode", "mode"):
                ok, res = try_set_mode(payload.get("mode"), allow_from_mission=force)
                msg = "" if ok else str(res)
            elif action in ("setHome", "home"):
                home = payload.get("home") if isinstance(payload.get("home"), dict) else payload
                ok, res = set_home(home)
                msg = "" if ok else str(res)
            elif action in ("setVelChain", "velChain"):
                vel = payload.get("velChain") if isinstance(payload.get("velChain"), dict) else payload
                ok, res = set_vel_chain(vel)
                msg = "" if ok else str(res)
            elif action in ("query", "get", "status"):
                ok, res = True, load_state()
                msg = ""
            else:
                ok, msg = False, "unknown mission action: " + action

            snap = snapshot_for_health()
            # 立刻上行 health，平台启任务可马上看到 busy
            try:
                self._publish_health()
            except Exception:
                pass
            # event/mission 便于台账观测
            try:
                self.publish(
                    "event/mission",
                    self.envelope(
                        "event",
                        "mission." + (action or "noop"),
                        {
                            "ok": bool(ok),
                            "action": action,
                            "msg": msg or "",
                            "mode": snap.get("mode"),
                            "missionBusy": snap.get("missionBusy"),
                            "missionPhase": snap.get("missionPhase"),
                            "runId": snap.get("runId"),
                            "missionId": snap.get("missionId"),
                            "ts": int(time.time() * 1000),
                        },
                    ),
                    qos=1,
                )
            except Exception:
                pass
            ack_msg = msg
            if ok and action in ("query", "get", "status"):
                ack_msg = json.dumps(snap, ensure_ascii=False)
            self.publish_ack(request_id, ok, action or "mission", ack_msg)
            print("[agent] mission action=%s ok=%s busy=%s phase=%s"
                  % (action, ok, snap.get("missionBusy"), snap.get("missionPhase")))
        except Exception as e:
            self.publish_ack(request_id, False, action or "mission", str(e))
            print("[agent] mission err:", e)

    def _handle_nav(self, payload, request_id, root):
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("nav.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["nav"] += 1
        try:
            if action == "navigateToPoseAndWait":
                # 机载闭环：ack 在线程结束后再发
                self._start_navigate_and_wait(payload, request_id)
                return
            if action == "startCruise":
                self._start_cruise(payload, request_id)
                return
            if action == "pauseCruise":
                self._cruise_pause.set()
                self._nav_wait_abort.set()
                try:
                    self._apply_cancel()
                    self._apply_cmd_vel(0.0, 0.0)
                except Exception:
                    pass
                self.publish_ack(request_id, True, "pauseCruise", "paused")
                return
            if action == "resumeCruise":
                self._nav_wait_abort.clear()
                self._cruise_pause.clear()
                self.publish_ack(request_id, True, "resumeCruise", "resumed")
                return
            if action == "continueCruise":
                self._cruise_continue.set()
                self.publish_ack(request_id, True, "continueCruise", "continued")
                return
            if action == "abortCruise":
                self._cruise_abort.set()
                self._cruise_pause.clear()
                self._cruise_continue.set()  # 解除 need_action 等待
                self._nav_wait_abort.set()
                try:
                    self._apply_cancel()
                    self._apply_cmd_vel(0.0, 0.0)
                except Exception:
                    pass
                try:
                    from plan_snapshot import mark_terminal
                    mark_terminal("aborted", "abortCruise")
                except Exception:
                    pass
                self.publish_ack(request_id, True, "abortCruise", "aborted")
                return
            if action == "navigateToPose":
                # 兼容：wait=true 走闭环；默认仍火发（控制页点目标）
                wait_flag = payload.get("wait")
                if wait_flag in (True, 1, "1", "true", "TRUE", "yes"):
                    self._start_navigate_and_wait(payload, request_id)
                    return
                ok = self._apply_goal(
                    float(payload.get("x") or 0.0),
                    float(payload.get("y") or 0.0),
                    float(payload.get("theta") or 0.0),
                )
            elif action == "returnHome":
                # 平台手动返航常发 returnHome（仅带 map/home）。贴墙泊位 Nav2 火发易被
                # inflation 挡死；与 dockToPose 同一套直控贴靠（含双写 cmd_vel）。
                self._start_dock_to_pose(payload, request_id)
                return
            elif action == "dockToPose":
                # 机载对接 SM：ack 在线程结束后再发
                self._start_dock_to_pose(payload, request_id)
                return
            elif action == "initialPose":
                ok = self._apply_initial_pose(
                    float(payload.get("x") or 0.0),
                    float(payload.get("y") or 0.0),
                    float(payload.get("theta") or 0.0),
                )
            elif action in ("cancel", "emergencyStop"):
                self._nav_wait_abort.set()
                self._cruise_abort.set()
                self._cruise_continue.set()
                # 内核 ros_prim_local.emergency_stop（与 Debug HTTP 同一实现）：
                # 双路零速 → 取消全目标 → 急停再短时压制（后台线程，不阻塞 MQTT 回调）
                import ros_prim_local

                hold_sched = None
                if action == "emergencyStop":
                    # Spin/backup 常直写 /cmd_vel，须连消并短时压制，否则急停后仍转
                    def hold_sched(sec):
                        threading.Thread(
                            target=self._hold_zero_cmd,
                            args=(sec,),
                            name="estop-zero-hold",
                            daemon=True,
                        ).start()

                if self.sim:
                    ok = True
                else:
                    ok = ros_prim_local.emergency_stop(
                        call_service=self._ros_call_service,
                        zero=self._zero_both,
                        hold=hold_sched,
                        hold_sec=2.5,
                    )
            else:
                ok = False
                self.publish_ack(request_id, False, action or "nav", "unknown action")
                return
            if self.sim:
                print("[agent][sim] nav action=%s payload=%s" % (action, json.dumps(payload, ensure_ascii=False)[:200]))
            fail_msg = ""
            if not ok and action in ("navigateToPose", "returnHome"):
                if self._amcl_quality_level() == "hard":
                    fail_msg = "定位不确定，请重设初始位姿后再导航"
                else:
                    fail_msg = "nav apply failed"
            self.publish_ack(request_id, ok, action, fail_msg)
        except Exception as e:
            self.publish_ack(request_id, False, action or "nav", str(e))

    def _pose_dict(self):
        p = self._last_pose or {}
        try:
            return {
                "x": float(p.get("x") or 0.0),
                "y": float(p.get("y") or 0.0),
                "theta": float(p.get("theta") or 0.0),
            }
        except Exception:
            return None

    def _start_navigate_and_wait(self, payload, request_id):
        """机载单点导航闭环；完成后 ack（平台可长等）。"""
        def _run():
            try:
                from goal_local import navigate_to_pose_and_wait, available
                if not available() or navigate_to_pose_and_wait is None:
                    self.publish_ack(request_id, False, "navigateToPoseAndWait", "goal_exec 未部署")
                    return
                x = float(payload.get("x") if payload.get("x") is not None else 0.0)
                y = float(payload.get("y") if payload.get("y") is not None else 0.0)
                theta = float(payload.get("theta") if payload.get("theta") is not None else 0.0)
                timeout_s = float(
                    payload.get("timeoutSec")
                    if payload.get("timeoutSec") is not None
                    else (float(payload.get("timeoutMs") or 120000) / 1000.0)
                )
                near_tol = float(payload.get("nearTol") if payload.get("nearTol") is not None else 0.30)
                allow_near = payload.get("allowNear")
                if allow_near is None:
                    allow_near = True
                else:
                    allow_near = allow_near not in (False, 0, "0", "false", "FALSE", "no")
                require_yaw = payload.get("requireYaw") in (True, 1, "1", "true", "TRUE", "yes")
                yaw_tol = float(payload.get("yawTol") if payload.get("yawTol") is not None else 0.35)
                # 默认关：到点前持续尝试；仅 payload 显式 true 才早停
                progress_abort = payload.get("progressAbort") in (True, 1, "1", "true", "TRUE", "yes")

                self._nav_wait_abort.clear()

                def get_pose():
                    return self._pose_dict()

                def send_goal(gx, gy, gth):
                    return self._apply_goal(gx, gy, gth)

                def cancel_goal():
                    try:
                        self._apply_cancel()
                    except Exception:
                        pass

                def get_nav_status():
                    return self._last_nav_status

                def progress(stage, msg=""):
                    try:
                        body = {
                            "stage": stage,
                            "msg": (msg or "")[:120],
                            "x": x,
                            "y": y,
                            "theta": theta,
                            "ts": int(time.time() * 1000),
                        }
                        self.publish(
                            "event/nav",
                            self.envelope("event", "nav.goal." + str(stage), body, request_id=request_id),
                            qos=1,
                        )
                    except Exception:
                        pass

                if self.sim:
                    self.publish_ack(request_id, True, "navigateToPoseAndWait", "sim goal ok")
                    return

                ok, msg = navigate_to_pose_and_wait(
                    get_pose,
                    send_goal,
                    cancel_goal,
                    x,
                    y,
                    theta,
                    timeout_s=timeout_s,
                    near_tol=near_tol,
                    allow_near=allow_near,
                    require_yaw=require_yaw,
                    yaw_tol=yaw_tol,
                    progress_abort=progress_abort,
                    get_nav_status=get_nav_status,
                    progress=progress,
                    abort_check=lambda: self._nav_wait_abort.is_set(),
                )
                print("[agent] navigateToPoseAndWait ok=%s msg=%s" % (ok, (msg or "")[:160]))
                self.publish_ack(request_id, ok, "navigateToPoseAndWait", msg or "")
            except Exception as e:
                print("[agent] navigateToPoseAndWait EXC", e)
                self.publish_ack(request_id, False, "navigateToPoseAndWait", "导航失败，请稍后重试")
            finally:
                try:
                    if self._control_lease:
                        self._control_lease.set_pinned(False)
                except Exception:
                    pass

        threading.Thread(target=_run, name="nav-goal-wait", daemon=True).start()

    def _boot_plan_snapshot(self):
        """Agent 重启后处理未完成计划：默认续跑；XDZS_PLAN_AUTO_RESUME=0 则标中断。"""
        try:
            time.sleep(8.0)  # 等 MQTT/rosbridge 就绪
            from plan_snapshot import (
                load_plan,
                is_active,
                to_resume_payload,
                mark_terminal,
                update_progress,
            )
            plan = load_plan()
            if not is_active(plan):
                return
            auto = str(os.environ.get("XDZS_PLAN_AUTO_RESUME", "1") or "1").strip().lower() in (
                "1", "true", "yes", "on"
            )
            idx = int(plan.get("index") if plan.get("index") is not None else 0)
            run_id = str(plan.get("runId") or "")
            print("[agent] plan snapshot active status=%s index=%s runId=%s autoResume=%s" % (
                plan.get("status"), idx, run_id, auto))
            if not auto:
                mark_terminal("interrupted", "agent restart; auto-resume off")
                body = {
                    "kind": "interrupted",
                    "index": idx,
                    "msg": "计划中断：Agent 重启且未开启自动续跑",
                    "runId": run_id,
                    "missionId": str(plan.get("missionId") or ""),
                    "ts": int(time.time() * 1000),
                }
                try:
                    self.publish(
                        "event/nav",
                        self.envelope("event", "nav.cruise.interrupted", body),
                        qos=1,
                    )
                except Exception:
                    pass
                try:
                    from onboard_state import release_mission, MODE_NAV
                    release_mission(keep_mode=MODE_NAV)
                except Exception:
                    pass
                try:
                    self._publish_health()
                except Exception:
                    pass
                return
            payload = to_resume_payload(plan)
            if not payload:
                mark_terminal("interrupted", "bad snapshot")
                return
            update_progress(status="resuming", detail="agent restart resume")
            rid = "resume-%s" % int(time.time() * 1000)
            body = {
                "kind": "resumed",
                "index": int(payload.get("startIndex") or 0),
                "msg": "Agent 重启后续跑计划",
                "runId": run_id,
                "missionId": str(plan.get("missionId") or ""),
                "ts": int(time.time() * 1000),
            }
            try:
                self.publish(
                    "event/nav",
                    self.envelope("event", "nav.cruise.resumed", body, request_id=rid),
                    qos=1,
                )
            except Exception:
                pass
            self._start_cruise(payload, rid)
        except Exception as e:
            print("[agent] plan boot skip:", e)

    def _start_cruise(self, payload, request_id):
        """整段任务 SM：航点 + 可选末尾 dock；need_action 等 continue 或超时跳过。"""
        def _run():
            try:
                from cruise_local import run_cruise, available
                if not available() or run_cruise is None:
                    self.publish_ack(request_id, False, "startCruise", "cruise_exec 未部署")
                    return
                wps = payload.get("waypoints") or []
                if not isinstance(wps, list) or not wps:
                    self.publish_ack(request_id, False, "startCruise", "waypoints 为空")
                    return
                timeout_s = float(
                    payload.get("timeoutSecPerWp")
                    if payload.get("timeoutSecPerWp") is not None
                    else (float(payload.get("timeoutMsPerWp") or 1_800_000) / 1000.0)
                )
                near_tol = float(payload.get("nearTol") if payload.get("nearTol") is not None else 0.30)
                auto_return = payload.get("autoReturnHome") in (True, 1, "1", "true", "TRUE", "yes")
                home = payload.get("home") if isinstance(payload.get("home"), dict) else None
                if home is None:
                    # 回退机载落盘泊位（平台曾 setHome）
                    try:
                        from onboard_state import load_state
                        st = load_state() or {}
                        h = st.get("home") if isinstance(st, dict) else None
                        if isinstance(h, dict) and (h.get("x") is not None or h.get("y") is not None):
                            home = h
                    except Exception:
                        home = None
                dock_tol = float(payload.get("dockTol") if payload.get("dockTol") is not None else 0.05)
                # 对齐普维 ang_err≈2°
                yaw_tol = float(payload.get("yawTol") if payload.get("yawTol") is not None else 0.035)
                # 平台掉线时到点动作不永久卡死（默认 120s 跳过）
                action_wait_s = float(
                    payload.get("actionWaitTimeoutSec")
                    if payload.get("actionWaitTimeoutSec") is not None
                    else (float(payload.get("actionWaitTimeoutMs") or 120_000) / 1000.0)
                )
                try:
                    start_index = int(payload.get("startIndex") or 0)
                except Exception:
                    start_index = 0
                if start_index < 0:
                    start_index = 0
                resume = payload.get("resumeFromSnapshot") in (True, 1, "1", "true", "TRUE", "yes")

                with self._cruise_lock:
                    if self._cruise_active:
                        self.publish_ack(request_id, False, "startCruise", "巡航已在进行")
                        return
                    self._cruise_active = True
                self._cruise_abort.clear()
                self._cruise_pause.clear()
                self._cruise_continue.clear()
                self._nav_wait_abort.clear()

                # 边缘计划快照：完整计划 + 游标（重启可续）
                try:
                    from plan_snapshot import build_plan_from_payload, save_plan, update_progress
                    if resume:
                        update_progress(
                            index=start_index, status="running",
                            detail="resumed", request_id=request_id,
                        )
                    else:
                        plan = build_plan_from_payload(payload, request_id=request_id)
                        plan["index"] = start_index
                        plan["status"] = "running"
                        save_plan(plan)
                except Exception as e:
                    print("[agent] plan snapshot save skip:", e)

                def get_pose():
                    p = self._pose_dict()
                    try:
                        from path_trace import append_pose

                        append_pose(p)
                    except Exception:
                        pass
                    return p

                def send_goal(gx, gy, gth):
                    return self._apply_goal(gx, gy, gth)

                def cancel_goal():
                    try:
                        self._apply_cancel()
                    except Exception:
                        pass

                def get_nav_status():
                    return self._last_nav_status

                try:
                    from path_trace import begin as path_trace_begin

                    if not resume:
                        path_trace_begin()
                except Exception as e:
                    print("[agent] path_trace begin skip:", e)

                def on_event(kind, index, wp, msg):
                    # navigating 仅更新快照游标，不上行（避免刷屏）
                    if kind == "navigating":
                        try:
                            from plan_snapshot import update_progress
                            update_progress(index=index, status="running", detail="navigating")
                        except Exception:
                            pass
                        return
                    body = {
                        "kind": kind,
                        "index": int(index) if index is not None else -1,
                        "msg": (msg or "")[:160],
                        "ts": int(time.time() * 1000),
                    }
                    if isinstance(wp, dict):
                        body["x"] = wp.get("x")
                        body["y"] = wp.get("y")
                        body["theta"] = wp.get("theta")
                        body["name"] = wp.get("name")
                        body["waitAction"] = bool(wp.get("waitAction"))
                    try:
                        self.publish(
                            "event/nav",
                            self.envelope("event", "nav.cruise." + str(kind), body, request_id=request_id),
                            qos=1,
                        )
                    except Exception:
                        pass
                    # 快照游标
                    try:
                        from plan_snapshot import update_progress, mark_terminal
                        if kind == "arrived":
                            update_progress(index=index, status="running", detail="arrived")
                        elif kind == "need_action":
                            update_progress(index=index, status="need_action", detail="wait action")
                        elif kind == "paused":
                            update_progress(index=index, status="paused", detail="paused")
                        elif kind == "returning":
                            update_progress(index=index, status="returning", detail="dock")
                        elif kind == "done":
                            mark_terminal("done", msg or "ok")
                        elif kind == "failed":
                            mark_terminal("failed", msg or "failed")
                        elif kind == "action_skipped":
                            update_progress(index=index, status="running", detail="action_skipped")
                    except Exception:
                        pass
                    # 权威态：返航中更新 phase；整段结束后自行释 busy（Java 挂了也能清占位）
                    try:
                        from onboard_state import update_mission_phase, release_mission, MODE_NAV
                        if kind == "returning":
                            update_mission_phase("returning")
                        elif kind in ("done", "failed"):
                            release_mission(keep_mode=MODE_NAV)
                    except Exception:
                        pass

                def wait_continue(index):
                    self._cruise_continue.clear()
                    deadline = time.time() + max(5.0, action_wait_s)
                    while not self._cruise_abort.is_set():
                        if self._cruise_continue.wait(0.2):
                            self._cruise_continue.clear()
                            return True
                        if self._cruise_pause.is_set():
                            time.sleep(0.2)
                            continue
                        if time.time() >= deadline:
                            on_event("action_skipped", index, wps[index] if index < len(wps) else None,
                                     "action wait timeout")
                            print("[agent] startCruise action_skipped index=%s after %.0fs" % (
                                index, action_wait_s))
                            return True
                    return False

                def dock_fn(home_pose):
                    from dock_local import dock_to_pose, available as dock_ok
                    if not dock_ok() or dock_to_pose is None:
                        return False, "dock_exec 未部署"
                    hx = float(home_pose.get("x") if home_pose.get("x") is not None else 0.0)
                    hy = float(home_pose.get("y") if home_pose.get("y") is not None else 0.0)
                    hth = float(home_pose.get("theta") if home_pose.get("theta") is not None else 0.0)

                    def cmd_vel(lin, ang):
                        # 与遥控一致：双写出口+入口，避免 smoother/behavior 刷零导致贴靠蠕不动
                        self._apply_dock_cmd_vel(float(lin), float(ang))

                    # 有来时轨迹则先倒序回走近泊位，失败仍直控 dock
                    try:
                        from path_return import follow_reverse_trace
                        from path_trace import end as path_trace_end

                        path_trace_end(keep=True)
                        attempted, tok, tmsg = follow_reverse_trace(
                            get_pose,
                            send_goal,
                            cancel_goal,
                            get_nav_status,
                            home_pose,
                            abort_check=lambda: self._cruise_abort.is_set(),
                            near_tol=max(0.30, float(near_tol)),
                        )
                        print(
                            "[agent] path_return attempted=%s ok=%s msg=%s"
                            % (attempted, tok, (tmsg or "")[:120])
                        )
                    except Exception as e:
                        print("[agent] path_return skip:", e)

                    def prox_snapshot():
                        try:
                            from proximity_local import fetch_proximity, get_params

                            prox = fetch_proximity(force=False) or {}
                            cfg = get_params() or {}
                            if isinstance(prox, dict) and cfg.get("stopMm") is not None:
                                prox = dict(prox)
                                prox["stopMm"] = cfg.get("stopMm")
                            return prox
                        except Exception:
                            return None

                    # prefer_direct：贴桩直控；assist_nav_m=0 避免膨胀原点 Nav2 空转
                    dok, dmsg = dock_to_pose(
                        get_pose,
                        send_goal,
                        cancel_goal,
                        cmd_vel,
                        hx,
                        hy,
                        hth,
                        dock_tol=dock_tol,
                        yaw_tol=yaw_tol,
                        prefer_direct=True,
                        assist_nav_m=0.0,
                        prox_snapshot=prox_snapshot,
                        abort_check=lambda: self._cruise_abort.is_set(),
                    )
                    if dok:
                        try:
                            from path_trace import clear as path_trace_clear

                            path_trace_clear("dock_ok")
                        except Exception:
                            pass
                    return dok, dmsg

                if self.sim:
                    if auto_return and home:
                        on_event("returning", len(wps) - 1, home, "sim")
                    on_event("done", len(wps) - 1, wps[-1], "sim")
                    self.publish_ack(request_id, True, "startCruise", "sim cruise ok")
                    return

                ok, msg = run_cruise(
                    wps,
                    get_pose,
                    send_goal,
                    cancel_goal,
                    get_nav_status,
                    on_event,
                    wait_continue,
                    timeout_s_per_wp=timeout_s,
                    near_tol=near_tol,
                    abort_check=lambda: self._cruise_abort.is_set(),
                    pause_check=lambda: self._cruise_pause.is_set(),
                    auto_return=auto_return,
                    home=home,
                    dock_fn=dock_fn if (auto_return and home) else None,
                    start_index=start_index,
                )
                print("[agent] startCruise ok=%s msg=%s autoReturn=%s startIndex=%s" % (
                    ok, (msg or "")[:160], auto_return and bool(home), start_index))
                # 异常退出未走 emit 时补终态
                try:
                    from plan_snapshot import is_active, mark_terminal
                    if is_active():
                        mark_terminal("done" if ok else "failed", msg or "")
                except Exception:
                    pass
                self.publish_ack(request_id, ok, "startCruise", msg or "")
            except Exception as e:
                print("[agent] startCruise EXC", e)
                try:
                    from plan_snapshot import mark_terminal
                    mark_terminal("failed", str(e)[:160])
                except Exception:
                    pass
                self.publish_ack(request_id, False, "startCruise", "巡航失败，请稍后重试")
            finally:
                with self._cruise_lock:
                    self._cruise_active = False
                try:
                    if self._control_lease:
                        self._control_lease.set_pinned(False)
                except Exception:
                    pass

        threading.Thread(target=_run, name="cruise-sm", daemon=True).start()

    def _start_dock_to_pose(self, payload, request_id):
        """机载闭环对接；完成后 ack（平台可长等）。"""
        def _run():
            try:
                from dock_local import dock_to_pose, available
                if not available() or dock_to_pose is None:
                    self.publish_ack(request_id, False, "dockToPose", "dock_exec 未部署")
                    return
                x = float(payload.get("x") if payload.get("x") is not None else 0.0)
                y = float(payload.get("y") if payload.get("y") is not None else 0.0)
                theta = float(payload.get("theta") if payload.get("theta") is not None else 0.0)
                dock_tol = float(payload.get("dockTol") if payload.get("dockTol") is not None else 0.05)
                yaw_tol = float(payload.get("yawTol") if payload.get("yawTol") is not None else 0.035)
                coarse_timeout = float(
                    payload.get("coarseTimeoutSec") if payload.get("coarseTimeoutSec") is not None else 180.0
                )
                fine_timeout = float(
                    payload.get("fineTimeoutSec") if payload.get("fineTimeoutSec") is not None else 90.0
                )

                def get_pose():
                    p = self._last_pose or {}
                    if not self._amcl_pose_mono or (time.time() - self._amcl_pose_mono) > 8.0:
                        # 无新鲜 AMCL 时仍返回最近 pose，由执行器超时
                        pass
                    try:
                        return {
                            "x": float(p.get("x") or 0.0),
                            "y": float(p.get("y") or 0.0),
                            "theta": float(p.get("theta") or 0.0),
                        }
                    except Exception:
                        return None

                def send_goal(gx, gy, gth):
                    return self._apply_goal(gx, gy, gth)

                def cancel_goal():
                    # 对接路径：Cancel 后勿长期压制，fine 还要发 cmd_vel
                    try:
                        self._apply_cancel()
                    except Exception:
                        pass

                def cmd_vel(lin, ang):
                    # 与遥控一致：双写出口+入口，避免 smoother/behavior 刷零导致贴靠蠕不动
                    self._apply_dock_cmd_vel(float(lin), float(ang))

                def prox_snapshot():
                    try:
                        from proximity_local import fetch_proximity, get_params

                        prox = fetch_proximity(force=False) or {}
                        cfg = get_params() or {}
                        if isinstance(prox, dict) and cfg.get("stopMm") is not None:
                            prox = dict(prox)
                            prox["stopMm"] = cfg.get("stopMm")
                        return prox
                    except Exception:
                        return None

                def progress(stage, msg=""):
                    try:
                        body = {
                            "stage": stage,
                            "msg": (msg or "")[:120],
                            "x": x,
                            "y": y,
                            "theta": theta,
                            "ts": int(time.time() * 1000),
                        }
                        # 对照观测：不对对接硬刹，只透出后方超声
                        try:
                            prox = prox_snapshot() or {}
                            if isinstance(prox, dict) and prox.get("present"):
                                body["rearMm"] = prox.get("minRearMm")
                                body["zoneRear"] = prox.get("zoneRear")
                                body["stopMm"] = prox.get("stopMm")
                        except Exception:
                            pass
                        self.publish(
                            "event/nav",
                            self.envelope("event", "nav.dock." + str(stage), body, request_id=request_id),
                            qos=1,
                        )
                    except Exception:
                        pass

                if self.sim:
                    self.publish_ack(request_id, True, "dockToPose", "sim dock ok")
                    return

                self._nav_wait_abort.clear()
                # 直控贴靠前先拆 Nav2 残留 goal，避免 behavior 持续占 /cmd_vel
                try:
                    self._apply_cancel(zero=True)
                except Exception:
                    pass
                # 手动返航：若有巡航来时轨迹，先倒序回走再对接
                use_trace = payload.get("usePathTrace") not in (False, 0, "0", "false", "FALSE", "no")
                if use_trace:
                    try:
                        from path_return import follow_reverse_trace

                        home = {"x": x, "y": y, "theta": theta}
                        attempted, tok, tmsg = follow_reverse_trace(
                            get_pose,
                            send_goal,
                            cancel_goal,
                            lambda: self._last_nav_status,
                            home,
                            abort_check=lambda: self._nav_wait_abort.is_set(),
                            progress=lambda stage, m="": progress("trace_" + str(stage), m),
                        )
                        print(
                            "[agent] dock path_return attempted=%s ok=%s msg=%s"
                            % (attempted, tok, (tmsg or "")[:120])
                        )
                    except Exception as e:
                        print("[agent] dock path_return skip:", e)

                # assist_nav 可由 payload 覆盖；默认 0=纯直控（贴桩/膨胀原点）
                assist_nav_m = 0.0
                if payload.get("assistNavM") is not None:
                    try:
                        assist_nav_m = float(payload.get("assistNavM"))
                    except Exception:
                        assist_nav_m = 0.0

                # prefer_direct：直控贴目标（无视膨胀）；超声只观测/禁退，不硬刹
                ok, msg = dock_to_pose(
                    get_pose,
                    send_goal,
                    cancel_goal,
                    cmd_vel,
                    x,
                    y,
                    theta,
                    dock_tol=dock_tol,
                    yaw_tol=yaw_tol,
                    coarse_timeout_s=coarse_timeout,
                    fine_timeout_s=fine_timeout,
                    prefer_direct=True,
                    assist_nav_m=assist_nav_m,
                    prox_snapshot=prox_snapshot,
                    progress=progress,
                    abort_check=lambda: self._nav_wait_abort.is_set(),
                )
                if ok:
                    try:
                        from path_trace import clear as path_trace_clear

                        path_trace_clear("dockToPose_ok")
                    except Exception:
                        pass
                print("[agent] dockToPose ok=%s msg=%s" % (ok, (msg or "")[:160]))
                self.publish_ack(request_id, ok, "dockToPose", msg or "")
            except Exception as e:
                print("[agent] dockToPose EXC", e)
                self.publish_ack(request_id, False, "dockToPose", "对接失败，请稍后重试")
            finally:
                try:
                    if self._control_lease:
                        self._control_lease.set_pinned(False)
                except Exception:
                    pass

        threading.Thread(target=_run, name="dock-to-pose", daemon=True).start()

    def _amcl_cov_xy(self):
        """最近 /amcl_pose 的 cov_xx / cov_yy；未知返回 (None, None)。"""
        return self._amcl_cov_x, self._amcl_cov_y

    def _amcl_quality_level(self):
        """返回 ok / soft / hard / unknown。"""
        cx, cy = self._amcl_cov_xy()
        if cx is None or cy is None:
            return "unknown"
        # 位姿过旧（>8s）视作未知，避免用过期协方差误拒
        if self._amcl_pose_mono and (time.time() - self._amcl_pose_mono) > 8.0:
            return "unknown"
        m = max(float(cx), float(cy))
        if m >= self._amcl_hard_cov:
            return "hard"
        if m >= self._amcl_soft_cov:
            return "soft"
        return "ok"

    def _clear_local_costmap(self):
        """堵死/定位飘时清局部代价图（对齐普维 blocked_map_clear）。"""
        now = time.time()
        if now - self._last_clear_local_mono < 8.0:
            return False
        self._last_clear_local_mono = now
        ok = self._ros_call_service(
            "/local_costmap/clear_entirely_local_costmap",
            "nav2_msgs/srv/ClearEntireCostmap",
            {},
        )
        print("[agent] clear_entirely_local_costmap ok=%s" % ok)
        return ok

    def _apply_goal(self, x, y, theta):
        if self.sim:
            return True
        level = self._amcl_quality_level()
        if level == "hard":
            cx, cy = self._amcl_cov_xy()
            msg = "定位不确定(cov≈%.2f/%.2f)，请在控制页重设初始位姿后再导航" % (
                float(cx or 0),
                float(cy or 0),
            )
            print("[agent] reject goal:", msg)
            self._publish_nav_event(6, msg)
            return False
        if level == "soft":
            self._clear_local_costmap()
            print("[agent] amcl soft cov, cleared local costmap then goal")
        # 消息形状与 Debug HTTP 共用（ros_prim_local.goal_pose_msg）
        import ros_prim_local
        topic, msg_type, msg = ros_prim_local.goal_pose_msg(x, y, theta)
        ok = self._ros_publish(topic, msg_type, msg, adv_key="goal_pose")
        if ok:
            # 粗到 Cancel 后 status_list 常残留 SUCCEEDED；新 goal 须先见执行态才认到达
            self._nav_await_executing = True
            self._last_nav_status = -1
        return ok

    def _apply_initial_pose(self, x, y, theta):
        if self.sim:
            return True
        # 消息/协方差与 Debug HTTP 共用（ros_prim_local.initialpose_msg）
        import ros_prim_local
        topic, msg_type, msg = ros_prim_local.initialpose_msg(x, y, theta)
        return self._ros_publish(topic, msg_type, msg, adv_key="initialpose")

    def _preempt_nav_for_teleop(self):
        """遥控抢速：取消进行中 Nav2 goal，不关栈、不先清零（随后由 motion 双写速度）。"""
        now = time.time()
        last = float(getattr(self, "_last_teleop_preempt_mono", 0.0) or 0.0)
        if now - last < 0.8:
            return
        self._last_teleop_preempt_mono = now
        self._apply_cancel(zero=False)

    def _apply_cancel(self, zero=True):
        """取消 Nav2 全部相关目标：navigate + follow_path + spin/backup 等。

        cancel 清单与顺序在 ros_prim_local（与 Debug HTTP 同一实现）。
        zero=True（默认）再双路零速；遥控抢速传 zero=False，避免刚 cancel 就把摇杆速度抹掉。
        """
        if self.sim:
            return True
        import ros_prim_local
        ros_prim_local.cancel_nav_goals(
            self._ros_call_service,
            zero=(self._zero_both if zero else None),
            on_error=lambda svc, e: self.log.warning("cancel %s failed: %s", svc, e),
        )
        return True

    def _publish_nav_event(self, status_code, status_text=None):
        code = int(status_code)
        text = status_text or NAV_STATUS_TEXT.get(code, "未知")
        navigating = code in (1, 2)
        reached = code == 4
        failed = code == 6
        payload = {
            "statusCode": code,
            "status": code,
            "statusText": text,
            "navigating": navigating,
            "reached": reached,
            "failed": failed,
            "ts": int(time.time() * 1000),
        }
        self.publish(
            "event/nav",
            self.envelope("event", "nav.status", payload),
            qos=1,
        )
        self._last_nav_status = code
        self._nav_status_mono = time.time()

    def _on_nav_status_msg(self, msg_data):
        """解析 GoalStatusArray，取最新一条上行 event/nav。"""
        status_list = msg_data.get("status_list") or []
        if not status_list:
            return
        latest = status_list[-1] if isinstance(status_list, list) else None
        if not isinstance(latest, dict):
            return
        try:
            code = int(latest.get("status"))
        except Exception:
            return
        # 新 goal 后：先见到 1/2 才允许再上报 4，避免旧 SUCCEEDED 造成平台假到达
        if self._nav_await_executing:
            if code in (1, 2):
                self._nav_await_executing = False
            elif code == 4:
                print("[agent] ignore stale nav SUCCEEDED (await executing after new goal)")
                return
        # 节流：同状态至少间隔 0.3s；终态立即发
        now = time.time()
        if code == self._last_nav_status and code not in (4, 5, 6) and (now - self._nav_status_mono) < 0.3:
            return
        # 导航失败：清一次局部代价图，便于下一航点/重试（堵死恢复）
        if code == 6 and self._last_nav_status != 6:
            try:
                self._clear_local_costmap()
            except Exception as e:
                print("[agent] clear local on nav fail:", e)
        self._publish_nav_event(code)
