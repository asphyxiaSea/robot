import json
import time
import uuid


class RosbridgeMixin:
    @staticmethod
    def _sub_id_for_topic(topic):
        """稳定订阅 id：重订前先 unsubscribe 同 id，避免每 15s 叠一份 /map。"""
        return "sub-" + str(topic or "").replace("/", "_").strip("_") or "sub-unknown"

    def _ros_ws_send_raw(self, obj):
        """在已持有或不持有锁的情况下发送；调用方负责并发策略。"""
        with self._ros_lock:
            ws = self._ros_ws
            if ws is None:
                return False
            try:
                ws.send(json.dumps(obj))
                return True
            except Exception as e:
                print("[agent] rosbridge send err:", e)
                return False

    def _unsubscribe_topic(self, topic):
        sid = self._sub_id_for_topic(topic)
        self._ros_ws_send_raw({"op": "unsubscribe", "id": sid, "topic": topic})

    def _subscribe_topic(self, topic, typ="", throttle_rate=None, queue_length=1):
        """订阅话题；固定 id + queue_length=1，避免积压旧帧。"""
        body = {
            "op": "subscribe",
            "id": self._sub_id_for_topic(topic),
            "topic": topic,
            "queue_length": int(queue_length) if queue_length else 1,
        }
        if typ:
            body["type"] = typ
        if throttle_rate is not None and float(throttle_rate) > 0:
            # rosbridge 要求 throttle_rate 为 int（Hz）；传 2.0 会直接拒订 /scan
            body["throttle_rate"] = max(1, int(round(float(throttle_rate))))
        return self._ros_ws_send_raw(body)

    def _set_scan_subscription(self, enabled):
        """订精简 /scan 作实时上行（建图雷达预览与 liveScan 共用）。"""
        want = bool(enabled)
        if not want:
            if self._scan_sub_active:
                self._unsubscribe_topic("/scan")
                self._scan_sub_active = False
                print("[agent] /scan unsubscribed")
            return
        hz = 1.0 / max(float(self._scan_period or 0.5), 0.25)
        thr = max(1, min(4, int(round(hz))))
        self._unsubscribe_topic("/scan")
        ok = self._subscribe_topic(
            "/scan",
            typ="",
            throttle_rate=thr,
            queue_length=1,
        )
        self._scan_sub_active = bool(ok)
        print("[agent] /scan subscribe ok=%s throttle=%sHz" % (ok, thr))

    def _resubscribe_ros_topics(self, force=False):
        """向当前 rosbridge 连接重发订阅（话题晚于 Agent 启动时必需）。

        使用稳定 id：先 unsubscribe 再 subscribe，禁止每 15s 叠订（曾导致 /map 洪水、
        预览延迟几十秒、停建图后遥控仍卡几秒）。
        """
        now = time.time()
        if not force and (now - self._ros_resub_mono) < 15.0:
            return
        with self._ros_lock:
            ws = self._ros_ws
            if ws is None:
                return
        try:
            for t, typ in self.ROS_SUBS:
                self._unsubscribe_topic(t)
                self._subscribe_topic(t, typ=typ or "", queue_length=1)
            # 建图：scan / grid 互斥；非建图：liveScan 可订 /scan
            if self._mapping_active:
                self._apply_mapping_preview_subs()
            else:
                self._set_map_subscription(False)
                self._refresh_scan_subscription()
            self._ros_resub_mono = now
            if force:
                print("[agent] resubscribed ros topics (after stack)")
        except Exception as e:
            print("[agent] resubscribe failed:", e)

    def _ros_call_service(self, service, srv_type, args):
        return self._ros_send(
            {
                "op": "call_service",
                "id": "srv-%s" % uuid.uuid4().hex[:8],
                "service": service,
                "type": srv_type,
                "args": args or {},
            }
        )

    def _ros_send(self, obj):
        with self._ros_lock:
            ws = self._ros_ws
            if ws is None:
                return False
            try:
                ws.send(json.dumps(obj))
                return True
            except Exception as e:
                print("[agent] rosbridge send err:", e)
                return False

    def _ros_advertise(self, topic, msg_type, adv_key):
        if self._adv.get(adv_key):
            return True
        ok = self._ros_send(
            {
                "op": "advertise",
                "id": "adv-%s-%s" % (adv_key, uuid.uuid4().hex[:8]),
                "topic": topic,
                "type": msg_type,
            }
        )
        if ok:
            self._adv[adv_key] = True
        return ok

    def _ros_publish(self, topic, msg_type, msg, adv_key):
        if not self._ros_advertise(topic, msg_type, adv_key):
            return False
        return self._ros_send(
            {
                "op": "publish",
                "id": "pub-%s" % uuid.uuid4().hex[:8],
                "topic": topic,
                "msg": msg,
                "type": msg_type,
            }
        )
