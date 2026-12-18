# -*- coding: utf-8 -*-
"""机载 3D 车模缓存（cmd/stack）：URL 拉取或本机字节落盘。

用途：
  - 平台调试台：上传 GLB → MinIO → MQTT pushVisualModel → 本机 models/{id}.glb
  - 机载调试台：multipart 直写 register_from_bytes（不经 MinIO）
  - 选用：setActiveVisualModel；空 id = 程序化默认
禁止：非白名单动作；modelId 路径穿越；整包 MQTT 灌二进制。
"""
from __future__ import print_function

import json
import os
import re
import time

try:
    import urllib.request as urllib_request
except ImportError:
    import urllib2 as urllib_request  # type: ignore

MODELS_DIR = os.environ.get(
    "XDZS_VISUAL_MODELS_DIR", "/home/ws/services/mqtt_agent/data/visual_models"
)
STATE_PATH = os.environ.get(
    "XDZS_VISUAL_STATE_PATH", "/home/ws/services/mqtt_agent/data/visual_models_state.json"
)

ALLOWED = frozenset(
    [
        "pushVisualModel",
        "listVisualModels",
        "setActiveVisualModel",
        "removeVisualModel",
    ]
)

_ID_RE = re.compile(r"^[A-Za-z0-9._\-]{1,64}$")


def _safe_id(model_id):
    """仅允许简单 id，防止路径穿越。"""
    n = str(model_id or "").strip()
    if not n or not _ID_RE.match(n):
        return None
    return n


def _ensure_dir():
    if not os.path.isdir(MODELS_DIR):
        os.makedirs(MODELS_DIR)


def _ext_from_name(name, url):
    for src in (name, url):
        s = str(src or "").strip().lower()
        q = s.find("?")
        if q >= 0:
            s = s[:q]
        if s.endswith(".gltf"):
            return ".gltf"
        if s.endswith(".glb"):
            return ".glb"
    return ".glb"


def _path_for(model_id, ext=None):
    _ensure_dir()
    if ext:
        return os.path.join(MODELS_DIR, model_id + ext)
    for e in (".glb", ".gltf"):
        p = os.path.join(MODELS_DIR, model_id + e)
        if os.path.isfile(p):
            return p
    return os.path.join(MODELS_DIR, model_id + ".glb")


def _load_state():
    try:
        if os.path.isfile(STATE_PATH):
            # 显式 UTF-8：避免部分环境默认编码把中文名读坏
            with open(STATE_PATH, "r", encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict):
                return data
    except Exception as e:
        print("[visual_local] load state fail: %s" % e)
    return {"activeId": "", "models": {}}


def _save_state(state):
    parent = os.path.dirname(STATE_PATH)
    if parent and not os.path.isdir(parent):
        os.makedirs(parent)
    tmp = STATE_PATH + ".part"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(state, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.rename(tmp, STATE_PATH)


def _no_proxy_env():
    env = {}
    env.update(os.environ)
    for k in list(env.keys()):
        if k.lower() in ("http_proxy", "https_proxy", "all_proxy", "ftp_proxy"):
            env.pop(k, None)
    env["NO_PROXY"] = "*"
    env["no_proxy"] = "*"
    return env


def _http_get_bytes(url, timeout=60.0):
    """HTTP GET 返回字节；禁用代理。"""
    url = str(url or "").strip()
    if not url.startswith("http://") and not url.startswith("https://"):
        raise ValueError("invalid url: " + url[:80])
    timeout = float(timeout)
    try:
        import subprocess
        import tempfile

        fd, tmp = tempfile.mkstemp(prefix="visget_", suffix=".bin")
        os.close(fd)
        try:
            cmd = [
                "curl",
                "-fsSL",
                "--noproxy",
                "*",
                "--connect-timeout",
                "8",
                "--max-time",
                str(max(10, int(timeout))),
                "-o",
                tmp,
                url,
            ]
            p = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                env=_no_proxy_env(),
            )
            _, err = p.communicate()
            if p.returncode == 0 and os.path.isfile(tmp) and os.path.getsize(tmp) > 0:
                with open(tmp, "rb") as f:
                    return f.read()
            err_s = (err or b"").decode("utf-8", "replace")[:160]
            print("[visual_local] curl fail code=%s err=%s" % (p.returncode, err_s))
        finally:
            try:
                os.remove(tmp)
            except Exception:
                pass
    except Exception as e:
        print("[visual_local] curl unavailable: %s" % e)

    handler = urllib_request.ProxyHandler({})
    opener = urllib_request.build_opener(handler)
    resp = opener.open(url, timeout=timeout)
    try:
        data = resp.read()
    finally:
        try:
            resp.close()
        except Exception:
            pass
    if not data:
        raise IOError("empty download: " + url[:120])
    return data


def _download(url, dest_path, timeout=60.0):
    data = _http_get_bytes(url, timeout=timeout)
    parent = os.path.dirname(dest_path)
    if parent and not os.path.isdir(parent):
        os.makedirs(parent)
    tmp = dest_path + ".part"
    with open(tmp, "wb") as f:
        f.write(data)
    os.rename(tmp, dest_path)
    return len(data)


def snapshot():
    """机载车模状态快照（供 list ack / health）。"""
    state = _load_state()
    models = []
    catalog = state.get("models") or {}
    if isinstance(catalog, dict):
        for mid, meta in catalog.items():
            row = {"id": mid}
            if isinstance(meta, dict):
                row.update(meta)
            # 状态里可能残留宿主机绝对路径；容器内 isfile 会假阴性 → UI 误报「文件缺失」
            path = meta.get("path") if isinstance(meta, dict) else None
            if not path or not os.path.isfile(str(path)):
                path = _path_for(mid)
            row["exists"] = bool(path and os.path.isfile(path))
            if row["exists"]:
                try:
                    row["bytes"] = os.path.getsize(path)
                    row["path"] = path
                except Exception:
                    pass
                row["fileUrl"] = "/api/visual/models/%s/file" % mid
            models.append(row)
    # 也扫目录里未知文件
    _ensure_dir()
    known = set(catalog.keys()) if isinstance(catalog, dict) else set()
    try:
        for fn in os.listdir(MODELS_DIR):
            if not (fn.endswith(".glb") or fn.endswith(".gltf")):
                continue
            mid = fn.rsplit(".", 1)[0]
            if mid in known:
                continue
            p = os.path.join(MODELS_DIR, fn)
            models.append(
                {
                    "id": mid,
                    "fileName": fn,
                    "path": p,
                    "exists": True,
                    "bytes": os.path.getsize(p) if os.path.isfile(p) else 0,
                    "orphan": True,
                    "fileUrl": "/api/visual/models/%s/file" % mid,
                }
            )
    except Exception:
        pass
    return {
        "activeId": str(state.get("activeId") or ""),
        "modelsDir": MODELS_DIR,
        "models": models,
    }


def _stem_to_id(file_name, preferred=None):
    """从文件名生成安全 modelId；冲突时追加时间戳后缀。"""
    if preferred:
        mid = _safe_id(preferred)
        if mid:
            return mid
    stem = os.path.splitext(str(file_name or "model").strip())[0]
    stem = re.sub(r"[^A-Za-z0-9._\-]+", "_", stem).strip("._-")
    if not stem:
        stem = "m%d" % int(time.time())
    stem = stem[:48]
    mid = _safe_id(stem)
    if not mid:
        mid = "m%d" % int(time.time())
    path = _path_for(mid)
    if os.path.isfile(path):
        alt = _safe_id("%s_%d" % (mid[:40], int(time.time()) % 100000))
        mid = alt or ("m%d" % int(time.time()))
    return mid


def register_from_bytes(file_name, data, model_id=None, activate=False, name=None):
    """本机字节落盘并登记（机载调试台上传；不经 URL/MinIO）。

    :return: (ok, msg_json_or_error)
    """
    if not data:
        return False, "empty data"
    if len(data) > 80 * 1024 * 1024:
        return False, "file too large (max 80MB)"
    file_name = str(file_name or "model.glb").strip() or "model.glb"
    base = os.path.basename(file_name.replace("\\", "/"))
    if ".." in base or not base:
        return False, "bad fileName"
    ext = _ext_from_name(base, "")
    if ext not in (".glb", ".gltf"):
        return False, "only .glb / .gltf"
    mid = _stem_to_id(base, preferred=model_id)
    dest = _path_for(mid, ext)
    _ensure_dir()
    tmp = dest + ".part"
    with open(tmp, "wb") as f:
        f.write(data)
    os.rename(tmp, dest)
    disp = str(name or base).strip() or base
    state = _load_state()
    models = state.get("models")
    if not isinstance(models, dict):
        models = {}
    models[mid] = {
        "name": disp,
        "fileName": base if base.lower().endswith(ext) else (mid + ext),
        "path": dest,
        "bytes": len(data),
        "source": "local_upload",
    }
    state["models"] = models
    if activate:
        state["activeId"] = mid
    _save_state(state)
    body = {
        "modelId": mid,
        "path": dest,
        "bytes": len(data),
        "fileName": models[mid]["fileName"],
        "activeId": str(state.get("activeId") or ""),
        "fileUrl": "/api/visual/models/%s/file" % mid,
    }
    return True, json.dumps(body, ensure_ascii=False)


def resolve_model_file(model_id):
    """返回机载 glb/gltf 绝对路径；不存在则 None。"""
    mid = _safe_id(model_id)
    if not mid:
        return None
    path = _path_for(mid)
    if path and os.path.isfile(path):
        return path
    return None


def push_visual_model(payload, sim=False):
    """拉取 URL 落盘并登记。"""
    payload = payload or {}
    model_id = _safe_id(payload.get("modelId") or payload.get("id"))
    if not model_id:
        return False, "invalid modelId"
    url = str(payload.get("url") or "").strip()
    if not url.startswith("http://") and not url.startswith("https://"):
        return False, "invalid url"
    name = str(payload.get("name") or payload.get("fileName") or model_id).strip()
    file_name = str(payload.get("fileName") or name).strip()
    ext = _ext_from_name(file_name, url)
    dest = _path_for(model_id, ext)
    activate = bool(payload.get("activate"))
    if sim:
        _ensure_dir()
        with open(dest, "wb") as f:
            f.write(b"SIM_GLB")
        nbytes = 7
    else:
        print("[visual_local] push get %s → %s" % (url[:160], dest))
        nbytes = _download(url, dest, timeout=90.0)
    state = _load_state()
    models = state.get("models")
    if not isinstance(models, dict):
        models = {}
    models[model_id] = {
        "name": name,
        "fileName": file_name if file_name.endswith(ext) else (model_id + ext),
        "url": url,
        "path": dest,
        "bytes": nbytes,
    }
    state["models"] = models
    if activate:
        state["activeId"] = model_id
    _save_state(state)
    body = {
        "modelId": model_id,
        "path": dest,
        "bytes": nbytes,
        "fileName": models[model_id]["fileName"],
        "activeId": str(state.get("activeId") or ""),
        "fileUrl": "/api/visual/models/%s/file" % model_id,
    }
    return True, json.dumps(body, ensure_ascii=False)


def set_active(payload):
    """设置当前选用；空 modelId 表示程序化默认。"""
    payload = payload or {}
    raw = payload.get("modelId")
    if raw is None:
        raw = payload.get("id")
    if raw is None or str(raw).strip() == "":
        state = _load_state()
        state["activeId"] = ""
        _save_state(state)
        return True, json.dumps({"activeId": ""}, ensure_ascii=False)
    model_id = _safe_id(raw)
    if not model_id:
        return False, "invalid modelId"
    state = _load_state()
    models = state.get("models") or {}
    path = _path_for(model_id)
    if model_id not in models and not os.path.isfile(path):
        return False, "model not on disk: " + model_id
    state["activeId"] = model_id
    _save_state(state)
    return True, json.dumps(
        {"activeId": model_id, "path": path if os.path.isfile(path) else None},
        ensure_ascii=False,
    )


def remove_model(payload):
    """删除机载缓存文件与登记。"""
    payload = payload or {}
    model_id = _safe_id(payload.get("modelId") or payload.get("id"))
    if not model_id:
        return False, "invalid modelId"
    state = _load_state()
    models = state.get("models") if isinstance(state.get("models"), dict) else {}
    meta = models.pop(model_id, None)
    paths = []
    if isinstance(meta, dict) and meta.get("path"):
        paths.append(meta["path"])
    for e in (".glb", ".gltf"):
        paths.append(os.path.join(MODELS_DIR, model_id + e))
    removed = []
    for p in paths:
        try:
            if p and os.path.isfile(p):
                os.remove(p)
                removed.append(p)
        except Exception as e:
            print("[visual_local] remove fail %s: %s" % (p, e))
    if state.get("activeId") == model_id:
        state["activeId"] = ""
    state["models"] = models
    _save_state(state)
    return True, json.dumps(
        {"removedId": model_id, "removedPaths": removed, "activeId": state.get("activeId") or ""},
        ensure_ascii=False,
    )


def execute(action, payload=None, sim=False):
    """cmd/stack 车模动作入口。"""
    action = str(action or "").strip()
    if action not in ALLOWED:
        return False, "unsupported visual action: " + action
    if action == "listVisualModels":
        return True, json.dumps(snapshot(), ensure_ascii=False)
    if action == "pushVisualModel":
        return push_visual_model(payload, sim=sim)
    if action == "setActiveVisualModel":
        return set_active(payload)
    if action == "removeVisualModel":
        return remove_model(payload)
    return False, "unsupported visual action: " + action
