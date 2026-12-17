# -*- coding: utf-8 -*-
"""机载地图运维（cmd/map）：只收 URL，本机 HTTP 与 MinIO 交互。

用途：对齐无人机航线「只传资源地址」；
  pushMap：GET MinIO 落盘 map_list/{dir}；
  pullMap：PUT 本地 pgm/yaml 到预签名 URL。
禁止：非白名单动作；dir 路径穿越；整包 MQTT 灌二进制；经平台 HTTP ingest。
"""
from __future__ import print_function

import json
import os
import shutil

try:
    import urllib.request as urllib_request
except ImportError:
    import urllib2 as urllib_request  # type: ignore

MAP_LIST_BASE = "/home/ws/third_party/waveshare/ugv/src/ugv_main/ugv_nav/maps/map_list"

ALLOWED = frozenset(["pushMap", "listMaps", "deleteMap", "pullMap", "occupancyEdit"])


def _safe_dir(name):
    """仅允许简单目录名，防止路径穿越。"""
    n = str(name or "").strip()
    if not n:
        return None
    import re

    if not re.match(r"^[A-Za-z0-9._\-]+$", n):
        return None
    return n


def _parse_p5_wh(data):
    """解析 P5 PGM 头，返回 (w, h, data_offset)；失败返回 None。"""
    if not data or not isinstance(data, (bytes, bytearray)):
        return None
    if len(data) < 8 or data[0:2] != b"P5":
        return None
    pos = [2]
    n = len(data)

    def skip_ws_comment():
        i = pos[0]
        while i < n:
            c = data[i]
            if c in (32, 9, 10, 13):
                i += 1
                continue
            if c == 35:  # '#'
                while i < n and data[i] not in (10, 13):
                    i += 1
                continue
            break
        pos[0] = i

    def read_token():
        skip_ws_comment()
        i = pos[0]
        s = i
        while i < n and data[i] not in (32, 9, 10, 13, 35):
            i += 1
        pos[0] = i
        if s == i:
            return None
        try:
            return data[s:i].decode("ascii")
        except Exception:
            return None

    w_s = read_token()
    h_s = read_token()
    mv_s = read_token()
    if not w_s or not h_s or not mv_s:
        return None
    try:
        w = int(w_s)
        h = int(h_s)
        mv = int(mv_s)
    except Exception:
        return None
    if w <= 0 or h <= 0 or mv <= 0 or mv > 255:
        return None
    i = pos[0]
    if i < n and data[i] in (32, 9, 10, 13):
        i += 1
    if i + (w * h) > n:
        return None
    return w, h, i


def occupancy_edit(payload, sim=False):
    """用前端导出的 P5 PGM 覆盖 map_list/{dir}/map.pgm（不改 yaml/origin/resolution）。

    payload: dir + pgmBytes（bytes）；尺寸须与现有 map.pgm 一致。
    """
    payload = payload or {}
    dir_name = _safe_dir(payload.get("dir"))
    pgm_bytes = payload.get("pgmBytes") or payload.get("pgm_bytes")
    if not dir_name:
        return False, "dir required/invalid"
    if not isinstance(pgm_bytes, (bytes, bytearray)) or len(pgm_bytes) < 16:
        return False, "pgmBytes required"
    parsed = _parse_p5_wh(bytes(pgm_bytes))
    if not parsed:
        return False, "invalid P5 PGM"
    w, h, _off = parsed
    map_dir = os.path.join(MAP_LIST_BASE, dir_name)
    pgm_path = os.path.join(map_dir, "map.pgm")
    yaml_path = os.path.join(map_dir, "map.yaml")
    if sim:
        return True, json.dumps(
            {"sim": True, "dir": dir_name, "w": w, "h": h}, ensure_ascii=False
        )
    if not os.path.isfile(pgm_path) or not os.path.isfile(yaml_path):
        return False, "local map missing: " + map_dir
    try:
        with open(pgm_path, "rb") as f:
            old = f.read()
        old_wh = _parse_p5_wh(old)
        if not old_wh:
            return False, "existing map.pgm unreadable"
        ow, oh, _ = old_wh
        if ow != w or oh != h:
            return False, "size mismatch: %dx%d vs existing %dx%d" % (w, h, ow, oh)
        tmp = pgm_path + ".tmp"
        bak = pgm_path + ".bak"
        with open(tmp, "wb") as f:
            f.write(bytes(pgm_bytes))
            f.flush()
            os.fsync(f.fileno())
        # 保留一份 .bak，yaml 不动（origin/resolution 权威）
        try:
            if os.path.isfile(pgm_path):
                if os.path.isfile(bak):
                    os.remove(bak)
                os.replace(pgm_path, bak)
        except Exception:
            pass
        os.replace(tmp, pgm_path)
        print(
            "[map_local] occupancyEdit ok dir=%s %dx%d bytes=%d"
            % (dir_name, w, h, len(pgm_bytes))
        )
        return True, json.dumps(
            {"dir": dir_name, "w": w, "h": h, "bytes": len(pgm_bytes)},
            ensure_ascii=False,
        )
    except Exception as e:
        try:
            if os.path.isfile(pgm_path + ".tmp"):
                os.remove(pgm_path + ".tmp")
        except Exception:
            pass
        print("[map_local] occupancyEdit fail dir=%s err=%s" % (dir_name, e))
        return False, "occupancyEdit failed: " + str(e)


def _no_proxy_env(base=None):
    """MinIO 直连：清掉继承来的 HTTP(S)_PROXY（机载常见 192.168.10.x 代理不可达）。"""
    env = {}
    if base is None:
        env.update(os.environ)
    else:
        env.update(base)
    for k in list(env.keys()):
        if k.lower() in ("http_proxy", "https_proxy", "all_proxy", "ftp_proxy"):
            env.pop(k, None)
    env["NO_PROXY"] = "*"
    env["no_proxy"] = "*"
    return env


def _urllib_opener_noproxy():
    """不走代理的 urllib opener。"""
    handler = urllib_request.ProxyHandler({})
    return urllib_request.build_opener(handler)


def _http_get_bytes(url, timeout=30.0):
    """HTTP GET 返回字节；禁用代理（Agent 进程常继承不可达 HTTP_PROXY）。"""
    url = str(url or "").strip()
    if not url.startswith("http://") and not url.startswith("https://"):
        raise ValueError("invalid url: " + url[:80])
    timeout = float(timeout)
    # 1) curl 直连
    try:
        import subprocess
        import tempfile

        fd, tmp = tempfile.mkstemp(prefix="mapget_", suffix=".bin")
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
                str(max(5, int(timeout))),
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
            print("[map_local] curl fail code=%s err=%s" % (p.returncode, err_s))
        finally:
            try:
                os.remove(tmp)
            except Exception:
                pass
    except Exception as e:
        print("[map_local] curl unavailable: %s" % e)

    # 2) urllib 直连（忽略环境代理）
    opener = _urllib_opener_noproxy()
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


def _download(url, dest_path, timeout=30.0):
    """HTTP GET 写文件；成功返回字节数。"""
    data = _http_get_bytes(url, timeout=timeout)
    parent = os.path.dirname(dest_path)
    if parent and not os.path.isdir(parent):
        os.makedirs(parent)
    tmp = dest_path + ".part"
    with open(tmp, "wb") as f:
        f.write(data)
    os.rename(tmp, dest_path)
    return len(data)


def _http_put(url, data, timeout=45.0):
    """HTTP PUT 到预签名 URL；禁用代理，且不带 Content-Type（避免破坏 MinIO 签名）。"""
    url = str(url or "").strip()
    if not url.startswith("http://") and not url.startswith("https://"):
        raise ValueError("invalid put url: " + url[:80])
    if data is None:
        data = b""
    # 优先 curl 直连 PUT
    try:
        import subprocess
        import tempfile

        fd, tmp = tempfile.mkstemp(prefix="mapput_", suffix=".bin")
        os.close(fd)
        try:
            with open(tmp, "wb") as f:
                f.write(data)
            cmd = [
                "curl",
                "-fsS",
                "--noproxy",
                "*",
                "--connect-timeout",
                "8",
                "--max-time",
                str(max(5, int(timeout))),
                "-X",
                "PUT",
                "--data-binary",
                "@" + tmp,
                "-o",
                "/dev/null",
                "-w",
                "%{http_code}",
                url,
            ]
            p = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                env=_no_proxy_env(),
            )
            out, err = p.communicate()
            code_s = (out or b"").decode("utf-8", "replace").strip()
            if p.returncode == 0 and code_s.isdigit() and int(code_s) < 400:
                return int(code_s), b""
            print(
                "[map_local] curl put fail code=%s http=%s err=%s"
                % (p.returncode, code_s, (err or b"").decode("utf-8", "replace")[:120])
            )
        finally:
            try:
                os.remove(tmp)
            except Exception:
                pass
    except Exception as e:
        print("[map_local] curl put unavailable: %s" % e)

    try:
        req = urllib_request.Request(url, data=data, method="PUT")
    except TypeError:
        req = urllib_request.Request(url, data=data)
        req.get_method = lambda: "PUT"
    opener = _urllib_opener_noproxy()
    resp = opener.open(req, timeout=float(timeout))
    try:
        body = resp.read()
        code = getattr(resp, "getcode", lambda: 200)()
        return code, body
    finally:
        try:
            resp.close()
        except Exception:
            pass


def push_map(payload, sim=False):
    """拉取 pgmUrl/yamlUrl 到 map_list/{dir}/map.pgm|yaml。"""
    payload = payload or {}
    dir_name = _safe_dir(payload.get("dir"))
    if not dir_name:
        return False, "dir required/invalid"
    pgm_url = (payload.get("pgmUrl") or payload.get("pgm_url") or "").strip()
    yaml_url = (payload.get("yamlUrl") or payload.get("yaml_url") or "").strip()
    if not pgm_url or not yaml_url:
        return False, "pgmUrl and yamlUrl required"
    map_dir = os.path.join(MAP_LIST_BASE, dir_name)
    if sim:
        return True, "sim pushMap dir=" + dir_name
    try:
        print("[map_local] pushMap get pgm=%s" % pgm_url[:160])
        print("[map_local] pushMap get yaml=%s" % yaml_url[:160])
        # 先网络后写盘，缩短占锁窗口（锁在 agent 侧对 delete/list 使用）
        pgm_data = _http_get_bytes(pgm_url, timeout=30.0)
        yaml_data = _http_get_bytes(yaml_url, timeout=30.0)
        if not os.path.isdir(MAP_LIST_BASE):
            os.makedirs(MAP_LIST_BASE)
        if not os.path.isdir(map_dir):
            os.makedirs(map_dir)
        pgm_path = os.path.join(map_dir, "map.pgm")
        yaml_path = os.path.join(map_dir, "map.yaml")
        for path, data in ((pgm_path, pgm_data), (yaml_path, yaml_data)):
            tmp = path + ".part"
            with open(tmp, "wb") as f:
                f.write(data)
            os.rename(tmp, path)
        print(
            "[map_local] pushMap ok dir=%s pgm=%d yaml=%d"
            % (dir_name, len(pgm_data), len(yaml_data))
        )
        return True, "地图已下发到机载"
    except Exception as e:
        print(
            "[map_local] pushMap fail dir=%s pgm=%s yaml=%s err=%s"
            % (dir_name, pgm_url[:120], yaml_url[:120], e)
        )
        return False, "下发失败，请稍后重试"


def _quick_yaml_meta(yaml_path):
    """轻量读 resolution / origin（不依赖 PyYAML）。"""
    res, ox, oy = 0.05, 0.0, 0.0
    try:
        with open(yaml_path, "rb") as f:
            text = f.read(2048).decode("utf-8", "replace")
        import re
        m = re.search(r"resolution:\s*([-\d.eE]+)", text)
        if m:
            res = float(m.group(1))
        m = re.search(
            r"origin:\s*\[\s*([-\d.eE]+)\s*,\s*([-\d.eE]+)", text
        )
        if m:
            ox, oy = float(m.group(1)), float(m.group(2))
    except Exception:
        pass
    return res, ox, oy


def _quick_pgm_wh(pgm_path):
    """只读 P5 头拿宽高，避免整文件进内存。"""
    try:
        with open(pgm_path, "rb") as f:
            head = f.read(128)
        if not head.startswith(b"P5"):
            return 0, 0
        import re
        # 跳过注释行后取 w h maxval
        m = re.search(
            br"^P5(?:\r?\n|\s)+(?:#[^\n]*\n)*(?:\s*)(\d+)\s+(\d+)\s+(\d+)",
            head,
            re.M,
        )
        if not m:
            return 0, 0
        return int(m.group(1)), int(m.group(2))
    except Exception:
        return 0, 0


def list_maps(payload=None, sim=False):
    """列出 map_list（mtime 新→旧）。msg 为 JSON：优先 items[]，兼容 dirs[]。"""
    if sim:
        return True, json.dumps(
            {"dirs": ["sim_map"], "items": [{"dir": "sim_map", "mtimeMs": 0}]},
            ensure_ascii=False,
        )
    try:
        if not os.path.isdir(MAP_LIST_BASE):
            return True, json.dumps({"dirs": [], "items": []}, ensure_ascii=False)
        entries = []
        for name in os.listdir(MAP_LIST_BASE):
            path = os.path.join(MAP_LIST_BASE, name)
            if not os.path.isdir(path):
                continue
            if _safe_dir(name) is None:
                continue
            pgm = os.path.join(path, "map.pgm")
            yaml = os.path.join(path, "map.yaml")
            if not (os.path.isfile(pgm) and os.path.isfile(yaml)):
                continue
            try:
                mt = max(
                    os.path.getmtime(path),
                    os.path.getmtime(pgm),
                    os.path.getmtime(yaml),
                )
                pgm_sz = os.path.getsize(pgm)
            except Exception:
                mt, pgm_sz = 0.0, 0
            res, ox, oy = _quick_yaml_meta(yaml)
            w, h = _quick_pgm_wh(pgm)
            entries.append(
                {
                    "dir": name,
                    "mtimeMs": int(mt * 1000),
                    "pgmBytes": int(pgm_sz),
                    "w": int(w or 0),
                    "h": int(h or 0),
                    "res": float(res),
                    "ox": float(ox),
                    "oy": float(oy),
                }
            )
        entries.sort(
            key=lambda it: (it.get("mtimeMs") or 0, it.get("dir") or ""),
            reverse=True,
        )
        names = [it["dir"] for it in entries]
        return True, json.dumps(
            {"dirs": names, "items": entries}, ensure_ascii=False
        )
    except Exception as e:
        return False, "listMaps failed: " + str(e)


def delete_map(payload, sim=False):
    """删除 map_list/{dir}。

    payload 兼容字段：dir / mapDir / name（取其一）。
    """
    payload = payload or {}
    raw = (
        payload.get("dir")
        or payload.get("mapDir")
        or payload.get("map_dir")
        or payload.get("name")
        or ""
    )
    dir_name = _safe_dir(raw)
    if not dir_name:
        return False, "dir required/invalid（需合法目录名，如 20261216_112243）"
    map_dir = os.path.join(MAP_LIST_BASE, dir_name)
    if sim:
        return True, "sim deleteMap dir=" + dir_name
    try:
        if not os.path.isdir(map_dir):
            return True, "机载地图已不存在"
        shutil.rmtree(map_dir)
        return True, "机载地图已删除"
    except Exception as e:
        return False, "删除机载地图失败: " + str(e)[:160]


def pull_map(payload, sim=False):
    """读本地 map_list/{dir}，PUT 到平台签发的 MinIO 预签名 URL。"""
    payload = payload or {}
    dir_name = _safe_dir(payload.get("dir"))
    pgm_put = (payload.get("pgmPutUrl") or payload.get("pgm_put_url") or "").strip()
    yaml_put = (payload.get("yamlPutUrl") or payload.get("yaml_put_url") or "").strip()
    if not dir_name:
        return False, "dir required/invalid"
    if not pgm_put or not yaml_put:
        return False, "pgmPutUrl and yamlPutUrl required"
    map_dir = os.path.join(MAP_LIST_BASE, dir_name)
    pgm_path = os.path.join(map_dir, "map.pgm")
    yaml_path = os.path.join(map_dir, "map.yaml")
    if sim:
        return True, json.dumps({"sim": True, "dir": dir_name}, ensure_ascii=False)
    if not os.path.isfile(pgm_path) or not os.path.isfile(yaml_path):
        return False, "local map missing: " + map_dir
    try:
        with open(pgm_path, "rb") as f:
            pgm_data = f.read()
        with open(yaml_path, "rb") as f:
            yaml_data = f.read()
        code1, _ = _http_put(pgm_put, pgm_data)
        code2, _ = _http_put(yaml_put, yaml_data)
        if int(code1 or 0) >= 400 or int(code2 or 0) >= 400:
            return False, "minio put rejected pgm=%s yaml=%s" % (code1, code2)
        print(
            "[map_local] pullMap ok dir=%s pgm=%d yaml=%d"
            % (dir_name, len(pgm_data), len(yaml_data))
        )
        return True, "机载地图已上传"
    except Exception as e:
        return False, "同步机载地图失败"


def execute(action, payload=None, sim=False):
    action = str(action or "").strip()
    if action not in ALLOWED:
        return False, "unknown map action: " + action
    if action == "pushMap":
        return push_map(payload, sim=sim)
    if action == "listMaps":
        return list_maps(payload, sim=sim)
    if action == "deleteMap":
        return delete_map(payload, sim=sim)
    if action == "pullMap":
        return pull_map(payload, sim=sim)
    if action == "occupancyEdit":
        return occupancy_edit(payload, sim=sim)
    return False, "unhandled: " + action
