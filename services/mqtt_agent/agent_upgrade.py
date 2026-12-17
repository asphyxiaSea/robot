import os
import threading
import time


class UpgradeMixin:
    def _handle_upgrade(self, payload, request_id, root):
        """导航升级包：只收 URL+sha256；install/rollback/query；进度走 event/upgrade。"""
        action = (
            payload.get("action")
            or (root.get("event") or "").replace("upgrade.", "")
            or ""
        )
        action = str(action).strip()
        self._cmd_stats["upgrade"] = int(self._cmd_stats.get("upgrade") or 0) + 1

        # queryVersion 可并发；安装/回滚互斥且与重启互斥
        mutating = action in ("installNav", "rollbackNav")
        if mutating:
            with self._upgrade_lock:
                if self._upgrade_inflight:
                    self.publish_ack(request_id, False, action, "升级进行中，请勿重复下发")
                    return
                with self._restart_lock:
                    if self._restart_pending:
                        self.publish_ack(
                            request_id,
                            False,
                            action,
                            "重启进行中，请稍后再升级",
                        )
                        return
                self._upgrade_inflight = True

        def _emit(stage, msg=""):
            try:
                body = {
                    "action": action,
                    "stage": stage,
                    "msg": (msg or "")[:160],
                    "ts": int(time.time() * 1000),
                }
                try:
                    from upgrade_local import current_version_info
                    body.update(current_version_info())
                except Exception:
                    pass
                self.publish(
                    "event/upgrade",
                    self.envelope("event", "upgrade." + stage, body, request_id=request_id),
                    qos=1,
                )
            except Exception as e:
                print("[agent] upgrade event err:", e)

        def _run():
            restart = False
            try:
                from upgrade_local import execute as upgrade_execute
                from onboard_state import snapshot_for_health

                # 任务忙且未允许：拒装（query/rollback 仍可）
                allow_busy = bool(payload.get("allowBusy"))
                if action == "installNav" and not allow_busy:
                    try:
                        if bool((snapshot_for_health() or {}).get("missionBusy")):
                            self.publish_ack(request_id, False, action, "机载任务执行中，禁止升级")
                            _emit("failed", "missionBusy")
                            return
                    except Exception:
                        pass

                def progress(stage, msg=""):
                    _emit(stage, msg)

                ok, msg = upgrade_execute(action, payload, progress=progress, sim=self.sim)
                print("[agent] upgrade action=%s ok=%s msg=%s" % (action, ok, (msg or "")[:160]))
                self.publish_ack(request_id, ok, action, msg or "")
                if ok and action in ("installNav", "rollbackNav"):
                    # 进度条只展示短文案；完整 JSON 报告走 ack，避免 UI 混入原始 JSON
                    done_hint = "安装成功"
                    try:
                        if msg and str(msg).strip().startswith("{"):
                            import json as _json

                            _rep = _json.loads(msg)
                            _ver = str((_rep or {}).get("version") or "").strip()
                            if _ver:
                                done_hint = "安装成功 " + _ver
                        elif msg:
                            done_hint = str(msg)[:80]
                    except Exception:
                        pass
                    _emit("done", done_hint)
                    restart = bool(payload.get("restartAgent", True))
                    # 立刻刷 health 版本号
                    try:
                        self._publish_health()
                    except Exception:
                        pass
                elif not ok:
                    _emit("failed", (msg or "")[:120])
            except Exception as e:
                print("[agent] upgrade EXC", e)
                self.publish_ack(request_id, False, action or "upgrade", "升级失败，请稍后重试")
                _emit("failed", str(e))
            finally:
                if mutating:
                    with self._upgrade_lock:
                        self._upgrade_inflight = False
            if restart:
                with self._restart_lock:
                    self._restart_pending.add("restartAgent")

                def _die():
                    time.sleep(1.5)
                    print("[agent] upgrade restartAgent → exit for systemd relaunch")
                    os._exit(0)

                threading.Thread(target=_die, name="upgrade-restart", daemon=True).start()

        threading.Thread(target=_run, name="upgrade-" + (action or "noop"), daemon=True).start()
