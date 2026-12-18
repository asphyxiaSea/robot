import time


class ControlMixin:
    def _gate_peer_acl(self, rel_cmd, action, root, payload, request_id):
        """单车 agent_token 白名单；先于控制租约。返回 False 表示已拒。"""
        try:
            from peer_acl_local import extract_auth_token, get_peer_acl
        except Exception as e:
            print("[agent] peer_acl import err:", e)
            return True
        acl = get_peer_acl()
        token = extract_auth_token(root, payload)
        ok, reason = acl.allow(token, rel_cmd=rel_cmd, action=action)
        if ok:
            return True
        print(
            "[agent] peer_acl deny rel=%s action=%s reason=%s"
            % (rel_cmd, action, reason)
        )
        self.publish_ack(
            request_id,
            False,
            action or rel_cmd,
            reason or "auth_token_denied",
            extra={"peerAclRejected": True, "peerAclMode": acl.mode()},
        )
        return False

    def _gate_control_lease(self, rel_cmd, action, root, payload, request_id):
        """写通道控制租约门禁；返回 False 表示已拒并 ack，调用方勿再执行。"""
        lease = getattr(self, "_control_lease", None)
        if lease is None or not lease.enabled:
            return True
        try:
            from control_lease_local import extract_service_id, is_bypass_action, needs_lease
        except Exception as e:
            print("[agent] control_lease import err:", e)
            return True
        if not needs_lease(rel_cmd, action):
            return True
        sid = extract_service_id(root, payload)
        bypass = is_bypass_action(rel_cmd, action)
        # 急停可夺权；abortCruise 只放行不夺权（防丢失方二次 abort 抢回）
        steal = action == "emergencyStop"
        # 巡航/闭环启动钉住租约，防等待 Action 时空闲 TTL 放权
        pin = action in (
            "startCruise",
            "navigateToPoseAndWait",
            "dockToPose",
            "returnHome",
        ) or (rel_cmd == "cmd/mission" and action in ("start", "phase"))
        allowed, info = lease.ensure(sid, bypass=bypass, pin=pin, steal=steal)
        preempted_from = (info or {}).get("preempted_from") or ""
        kind = (info or {}).get("kind") or ""
        if preempted_from:
            self._on_control_preempted(preempted_from, sid or "", kind)
        if not allowed:
            msg = (info or {}).get("msg") or "control_rejected"
            print("[agent] control reject rel=%s action=%s msg=%s" % (rel_cmd, action, msg))
            self.publish_ack(
                request_id,
                False,
                action or rel_cmd,
                msg,
                extra={"controlRejected": True, "activePeer": (info or {}).get("peer") or ""},
            )
            return False
        if kind in ("granted", "preempted"):
            print(
                "[agent] control %s peer=%s from=%s"
                % (kind, sid, preempted_from or "-")
            )
            self._publish_control_event(
                "control.granted",
                {
                    "serviceId": sid,
                    "kind": kind,
                    "preemptedFrom": preempted_from or "",
                    "ts": int(time.time() * 1000),
                },
            )
        return True

    def _on_control_preempted(self, old_peer, new_peer, kind="preempted"):
        """被挤：中止本机巡航/等待，并通知原持约方。"""
        try:
            self._cruise_abort.set()
            self._cruise_pause.clear()
            self._cruise_continue.set()
            self._nav_wait_abort.set()
            try:
                self._apply_cancel()
                self._apply_cmd_vel(0.0, 0.0)
            except Exception:
                pass
            try:
                from plan_snapshot import mark_terminal

                mark_terminal("aborted", "control_preempted")
            except Exception:
                pass
            try:
                from onboard_state import release_mission

                release_mission()
            except Exception:
                pass
        except Exception as e:
            print("[agent] control preempt halt err:", e)
        self._publish_control_event(
            "control.lost",
            {
                "serviceId": old_peer,
                "takenBy": new_peer or "",
                "reason": kind or "preempted",
                "ts": int(time.time() * 1000),
            },
        )
        try:
            if self._control_lease:
                # 新持约若尚未 pin，任务中止后勿保持旧 pin
                if not new_peer:
                    self._control_lease.set_pinned(False)
        except Exception:
            pass

    def _publish_control_event(self, event, payload):
        """上行 event/control（control.granted / control.lost）。"""
        try:
            body = payload if isinstance(payload, dict) else {}
            snap = self._control_lease.snapshot() if self._control_lease else {}
            body.setdefault("activePeer", snap.get("activePeer") or "")
            body.setdefault("controlSeq", snap.get("controlSeq") or 0)
            self.publish(
                "event/control",
                self.envelope("event", event, body),
                qos=1,
            )
        except Exception as e:
            print("[agent] control event err:", e)

    def _handle_control(self, payload, request_id, root):
        """cmd/control：claim/release/query + registerPeer/listPeers/queryPeerAcl。"""
        action = (
            str(payload.get("action") or "").strip()
            or str(root.get("event") or "").replace("control.", "").strip()
        )
        # —— peer ACL 管理（绑定登记不要求已在名单）——
        if action in ("registerPeer", "listPeers", "queryPeerAcl"):
            try:
                from peer_acl_local import extract_auth_token, get_peer_acl
            except Exception as e:
                self.publish_ack(request_id, False, action, str(e))
                return
            acl = get_peer_acl()
            if action in ("listPeers", "queryPeerAcl"):
                # 名单明文仅调试台；MQTT 只回摘要
                self.publish_ack(
                    request_id, True, action, "ok", extra=acl.snapshot(include_tokens=False)
                )
                return
            # registerPeer
            token = extract_auth_token(root, payload) or str(
                payload.get("token") or ""
            ).strip()
            label = str(payload.get("label") or "").strip()
            bind_code = str(
                payload.get("bindCode") or payload.get("bind_code") or ""
            ).strip()
            ok, msg = acl.register_peer(token, label=label, bind_code=bind_code)
            self.publish_ack(
                request_id,
                ok,
                "registerPeer",
                msg,
                extra=acl.snapshot(include_tokens=False),
            )
            return

        try:
            from control_lease_local import extract_service_id
        except Exception as e:
            self.publish_ack(request_id, False, action or "control", str(e))
            return
        lease = self._control_lease
        if lease is None:
            self.publish_ack(request_id, False, action or "control", "lease_unavailable")
            return
        sid = extract_service_id(root, payload)
        if action in ("queryControl", "query", ""):
            snap = lease.snapshot()
            self.publish_ack(request_id, True, "queryControl", "ok", extra=snap)
            return
        if action in ("releaseControl", "release"):
            ok, old = lease.release(sid or None)
            if ok and old:
                self._publish_control_event(
                    "control.released",
                    {"serviceId": old, "by": sid or old, "ts": int(time.time() * 1000)},
                )
            self.publish_ack(
                request_id,
                ok,
                "releaseControl",
                "released" if ok else "not_owner",
                extra=lease.snapshot(),
            )
            return
        if action in ("claimControl", "claim"):
            # ACL 已在入口闸过
            allowed, info = lease.ensure(sid, bypass=False, pin=False)
            preempted_from = (info or {}).get("preempted_from") or ""
            if preempted_from:
                self._on_control_preempted(preempted_from, sid, (info or {}).get("kind"))
            if allowed and (info or {}).get("kind") in ("granted", "preempted", "renewed"):
                self._publish_control_event(
                    "control.granted",
                    {
                        "serviceId": sid,
                        "kind": (info or {}).get("kind"),
                        "preemptedFrom": preempted_from,
                        "ts": int(time.time() * 1000),
                    },
                )
            self.publish_ack(
                request_id,
                allowed,
                "claimControl",
                (info or {}).get("msg") or ((info or {}).get("kind") or ""),
                extra=lease.snapshot(),
            )
            return
        self.publish_ack(request_id, False, action or "control", "unknown_action")
