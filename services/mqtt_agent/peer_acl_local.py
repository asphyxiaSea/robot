# -*- coding: utf-8 -*-
"""机载 MQTT 授权白名单（单车 agent_token）。

用途：allowlist 模式下，仅 peers.json 中启用的 token 可下发写命令。
权威在机载；与 control_lease（认 from/serviceId）正交——先 ACL 再租约。
默认 mode=open 兼容现网。
"""
from __future__ import print_function

import json
import os
import secrets
import threading
import time


def _peers_path():
    override = os.environ.get("XDZS_PEERS_PATH") or ""
    if override.strip():
        return override.strip()
    here = os.path.dirname(os.path.abspath(__file__))
    data_dir = os.path.join(here, "data")
    try:
        if not os.path.isdir(data_dir):
            os.makedirs(data_dir)
    except Exception:
        data_dir = here
    return os.path.join(data_dir, "peers.json")


def _default_doc():
    return {
        "mode": "open",  # open | allowlist
        "peers": [],
        "bindCode": "",
        "bindCodeUntil": 0,
        "updatedAt": 0,
    }


def extract_auth_token(root, payload=None):
    """从信封取单车授权 token；优先 root.authToken。"""
    root = root if isinstance(root, dict) else {}
    payload = payload if isinstance(payload, dict) else {}
    for key in ("authToken", "agentToken", "agent_token", "auth_token"):
        v = root.get(key)
        if v is not None and str(v).strip():
            return str(v).strip()
    for key in ("authToken", "agentToken", "agent_token", "auth_token"):
        v = payload.get(key)
        if v is not None and str(v).strip():
            return str(v).strip()
    return ""


def is_acl_bypass_action(rel_cmd, action):
    """ACL 放行：急停、查询类、绑定登记、名单只读。"""
    act = str(action or "").strip()
    rel = str(rel_cmd or "").strip()
    if act in ("emergencyStop",):
        return True
    if rel.endswith("cmd/control") or rel == "cmd/control":
        if act in (
            "queryControl",
            "query",
            "registerPeer",
            "listPeers",
            "queryPeerAcl",
            "releaseControl",
            "release",
        ):
            return True
    if act in (
        "queryVersion",
        "query",
        "listMaps",
        "getLiveScan",
        "getMapPreviewMode",
        "getProximityParams",
        "getVoiceAudioParams",
        "getOdomCalib",
        "getLiftStatus",
        "listVisualModels",
        "listCameras",
    ):
        return True
    return False


class PeerAcl(object):
    """进程内 peer ACL；落盘 peers.json。"""

    def __init__(self, path=None):
        self.path = path or _peers_path()
        self._lock = threading.RLock()
        self._doc = _default_doc()
        self.reload()

    def reload(self):
        with self._lock:
            try:
                if os.path.isfile(self.path):
                    with open(self.path, "r", encoding="utf-8") as f:
                        raw = json.load(f)
                    if isinstance(raw, dict):
                        self._doc = _default_doc()
                        self._doc.update(raw)
                        if not isinstance(self._doc.get("peers"), list):
                            self._doc["peers"] = []
            except Exception as e:
                print("[peer_acl] reload err:", e)

    def _save_unlocked(self):
        self._doc["updatedAt"] = int(time.time() * 1000)
        parent = os.path.dirname(self.path)
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self._doc, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.path)

    def snapshot(self, include_tokens=False):
        with self._lock:
            peers_out = []
            for p in self._doc.get("peers") or []:
                if not isinstance(p, dict):
                    continue
                tok = str(p.get("token") or "").strip()
                item = {
                    "label": str(p.get("label") or ""),
                    "enabled": bool(p.get("enabled", True)),
                    "createdAt": p.get("createdAt") or 0,
                }
                if include_tokens:
                    item["token"] = tok
                else:
                    item["tokenHint"] = (
                        (tok[:4] + "…" + tok[-4:]) if len(tok) >= 10 else ("***" if tok else "")
                    )
                peers_out.append(item)
            return {
                "mode": str(self._doc.get("mode") or "open"),
                "peerCount": len(peers_out),
                "peers": peers_out,
                "bindCodeActive": bool(
                    self._doc.get("bindCode")
                    and int(self._doc.get("bindCodeUntil") or 0) > int(time.time())
                ),
                "updatedAt": self._doc.get("updatedAt") or 0,
            }

    def mode(self):
        with self._lock:
            return str(self._doc.get("mode") or "open").strip().lower()

    def set_mode(self, mode):
        m = str(mode or "").strip().lower()
        if m not in ("open", "allowlist"):
            return False, "mode_must_be_open_or_allowlist"
        with self._lock:
            self._doc["mode"] = m
            self._save_unlocked()
        return True, "ok"

    def allow(self, token, rel_cmd="", action=""):
        """返回 (ok, reason)。"""
        if is_acl_bypass_action(rel_cmd, action):
            return True, "bypass"
        with self._lock:
            mode = str(self._doc.get("mode") or "open").strip().lower()
            if mode != "allowlist":
                return True, "open"
            tok = str(token or "").strip()
            if not tok:
                return False, "auth_token_required"
            for p in self._doc.get("peers") or []:
                if not isinstance(p, dict):
                    continue
                if not bool(p.get("enabled", True)):
                    continue
                peer_tok = str(p.get("token") or "").strip()
                if peer_tok and secrets.compare_digest(peer_tok, tok):
                    return True, "allowed"
            return False, "auth_token_denied"

    def create_bind_code(self, ttl_sec=300):
        """生成短时绑定码（调试台展示）。"""
        code = "%06d" % (secrets.randbelow(1000000),)
        until = int(time.time()) + max(60, int(ttl_sec or 300))
        with self._lock:
            self._doc["bindCode"] = code
            self._doc["bindCodeUntil"] = until
            self._save_unlocked()
        return {
            "bindCode": code,
            "expiresAt": until * 1000,
            "ttlSec": until - int(time.time()),
        }

    def register_peer(self, token, label="", bind_code=""):
        """校验绑定码后登记 token。"""
        tok = str(token or "").strip()
        if not tok or len(tok) < 8:
            return False, "token_too_short"
        code = str(bind_code or "").strip()
        with self._lock:
            expect = str(self._doc.get("bindCode") or "").strip()
            until = int(self._doc.get("bindCodeUntil") or 0)
            now = int(time.time())
            if not expect or now > until:
                return False, "bind_code_expired"
            if not secrets.compare_digest(expect, code):
                return False, "bind_code_invalid"
            peers = list(self._doc.get("peers") or [])
            found = False
            for p in peers:
                if not isinstance(p, dict):
                    continue
                peer_tok = str(p.get("token") or "").strip()
                if peer_tok and secrets.compare_digest(peer_tok, tok):
                    p["enabled"] = True
                    if label:
                        p["label"] = str(label).strip()[:64]
                    p["updatedAt"] = int(time.time() * 1000)
                    found = True
                    break
            if not found:
                peers.append(
                    {
                        "token": tok,
                        "label": str(label or "").strip()[:64] or "platform",
                        "enabled": True,
                        "createdAt": int(time.time() * 1000),
                    }
                )
            self._doc["peers"] = peers
            self._doc["bindCode"] = ""
            self._doc["bindCodeUntil"] = 0
            # 首次绑定自动切入 allowlist
            if str(self._doc.get("mode") or "open") == "open":
                self._doc["mode"] = "allowlist"
            self._save_unlocked()
        return True, "registered"

    def set_peer_enabled(self, token_or_hint, enabled):
        key = str(token_or_hint or "").strip()
        if not key:
            return False, "token_required"
        with self._lock:
            peers = self._doc.get("peers") or []
            hit = 0
            for p in peers:
                if not isinstance(p, dict):
                    continue
                tok = str(p.get("token") or "").strip()
                hint = (tok[:4] + "…" + tok[-4:]) if len(tok) >= 10 else tok
                if tok == key or hint == key or (len(key) >= 8 and tok.endswith(key)):
                    p["enabled"] = bool(enabled)
                    hit += 1
            if hit == 0:
                return False, "peer_not_found"
            self._save_unlocked()
        return True, "ok"

    def remove_peer(self, token_or_hint):
        key = str(token_or_hint or "").strip()
        if not key:
            return False, "token_required"
        with self._lock:
            peers = []
            removed = 0
            for p in self._doc.get("peers") or []:
                if not isinstance(p, dict):
                    continue
                tok = str(p.get("token") or "").strip()
                hint = (tok[:4] + "…" + tok[-4:]) if len(tok) >= 10 else tok
                if tok == key or hint == key or (len(key) >= 8 and tok.endswith(key)):
                    removed += 1
                    continue
                peers.append(p)
            if removed == 0:
                return False, "peer_not_found"
            self._doc["peers"] = peers
            self._save_unlocked()
        return True, "removed"


_SINGLETON = None
_SINGLETON_LOCK = threading.Lock()


def get_peer_acl():
    global _SINGLETON
    with _SINGLETON_LOCK:
        if _SINGLETON is None:
            _SINGLETON = PeerAcl()
        return _SINGLETON
