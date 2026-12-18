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
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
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
    """ACL 免检：仅绑定登记。急停走调试台；MQTT 急停也要 token。"""
    act = str(action or "").strip()
    if act == "registerPeer":
        return True
    return False


class PeerAcl(object):
    """进程内 peer ACL；落盘 peers.json。"""

    def __init__(self, path=None):
        self.path = path or _peers_path()
        self._lock = threading.RLock()
        self._doc = _default_doc()
        self._mtime = None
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
                    try:
                        self._mtime = os.path.getmtime(self.path)
                    except Exception:
                        self._mtime = None
            except Exception as e:
                print("[peer_acl] reload err:", e)

    def _reload_if_stale(self):
        """调试台与 Agent 分进程共写 peers.json：读前按 mtime 热加载。"""
        try:
            mtime = os.path.getmtime(self.path) if os.path.isfile(self.path) else None
        except Exception:
            mtime = None
        if mtime != self._mtime:
            self.reload()

    def _save_unlocked(self):
        self._doc["updatedAt"] = int(time.time() * 1000)
        parent = os.path.dirname(self.path)
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self._doc, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.path)
        try:
            self._mtime = os.path.getmtime(self.path)
        except Exception:
            self._mtime = None

    def snapshot(self, include_tokens=False):
        with self._lock:
            self._reload_if_stale()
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
            self._reload_if_stale()
            self._doc["mode"] = m
            self._save_unlocked()
        return True, "ok"

    def allow(self, token, rel_cmd="", action=""):
        """返回 (ok, reason)。

        约定：有 token 才能交互；无 token 拒（registerPeer/急停除外）。
        open=任意非空 token；allowlist=须在启用名单中。
        """
        if is_acl_bypass_action(rel_cmd, action):
            return True, "bypass"
        tok = str(token or "").strip()
        if not tok:
            return False, "auth_token_required"
        with self._lock:
            self._reload_if_stale()
            mode = str(self._doc.get("mode") or "open").strip().lower()
            if mode != "allowlist":
                return True, "open"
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
        """生成短时绑定码（遗留；优先用 issue_token）。"""
        code = "%06d" % (secrets.randbelow(1000000),)
        until = int(time.time()) + max(60, int(ttl_sec or 300))
        with self._lock:
            self._reload_if_stale()
            self._doc["bindCode"] = code
            self._doc["bindCodeUntil"] = until
            self._save_unlocked()
        return {
            "bindCode": code,
            "expiresAt": until * 1000,
            "ttlSec": until - int(time.time()),
        }

    def issue_token(self, label=""):
        """机载直接签发授权 token：写入白名单并切 allowlist，业务端粘贴入库即可。"""
        tok = secrets.token_hex(16)
        created = int(time.time() * 1000)
        lab = str(label or "").strip()[:64]
        if not lab:
            # 默认名：业务-月日-时分，便于区分多次签发
            lab = time.strftime("业务-%m%d-%H%M", time.localtime(created / 1000.0))
        with self._lock:
            self._reload_if_stale()
            peers = list(self._doc.get("peers") or [])
            peers.append(
                {
                    "token": tok,
                    "label": lab,
                    "enabled": True,
                    "createdAt": created,
                }
            )
            self._doc["peers"] = peers
            self._doc["mode"] = "allowlist"
            self._doc["bindCode"] = ""
            self._doc["bindCodeUntil"] = 0
            self._save_unlocked()
        return {
            "token": tok,
            "label": lab,
            "createdAt": created,
            "mode": "allowlist",
            "peerCount": len(peers),
        }

    def register_peer(self, token, label="", bind_code=""):
        """校验绑定码后登记 token。"""
        tok = str(token or "").strip()
        if not tok or len(tok) < 8:
            return False, "token_too_short"
        code = str(bind_code or "").strip()
        with self._lock:
            # 绑定码由调试台进程写入；此处必须读盘，否则永远 expired
            self._reload_if_stale()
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
            self._reload_if_stale()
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
            self._reload_if_stale()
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
