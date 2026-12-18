# -*- coding: utf-8 -*-
"""机载导航系统升级包（cmd/upgrade）：只收 URL，本机拉取校验并切换。

用途：对齐「导航系统升级」向导；installNav / rollbackNav / queryVersion。
含组件探测（manifest.components）与 configPolicy（codeOnly/merge/resetDefaults）。
禁止：非白名单动作；路径穿越；整包 MQTT 灌二进制；默认重编 ugv_ws；混装底盘固件。
"""
from __future__ import print_function

import hashlib
import json
import os
import re
import shutil
import tarfile
import tempfile
import time

try:
    import urllib.request as urllib_request
except ImportError:
    import urllib2 as urllib_request  # type: ignore

ALLOWED = frozenset(["installNav", "rollbackNav", "queryVersion"])
CONFIG_POLICIES = frozenset(["codeOnly", "merge", "resetDefaults"])
DEFAULT_CONFIG_POLICY = "codeOnly"

# 现行默认档案：微雪差速 UGV（后续机型另建 adapters/<profile> + 独立包）
DEFAULT_HW_PROFILE = "weixue_ugv"

# 版本化根目录；过渡期仍把 mqtt_agent 同步到 LEGACY_AGENT_DIR
ONBOARD_ROOT = os.environ.get("XDZS_ONBOARD_ROOT", "/home/ws/xdzs_onboard")
LEGACY_AGENT_DIR = os.environ.get("XDZS_MQTT_AGENT_DIR", "/home/ws/services/mqtt_agent")
# 宿主机真实运行目录（systemd）；容器内常见挂载镜像为 /home/ws/services/sensor_hub
SENSOR_HUB_DIR = os.environ.get(
    "XDZS_SENSOR_HUB_DIR", "/home/jetson/robot/services/sensor_hub"
)
# 容器内可见的挂载根：宿主机 /home/jetson/robot → /home/ws
SENSOR_HUB_DIR_IN_CONTAINER = os.environ.get(
    "XDZS_SENSOR_HUB_DIR_IN_CONTAINER", "/home/ws/services/sensor_hub"
)
RELEASES = os.path.join(ONBOARD_ROOT, "releases")
CURRENT_LINK = os.path.join(ONBOARD_ROOT, "current")
PREVIOUS_LINK = os.path.join(ONBOARD_ROOT, "previous")
ACTIVE_JSON = os.path.join(ONBOARD_ROOT, "active.json")
HW_PROFILE_PATH = os.path.join(ONBOARD_ROOT, "hw_profile")
LEGACY_HW_PROFILE_PATH = os.path.join(LEGACY_AGENT_DIR, "config", "hw_profile")
PROXIMITY_PARAMS_PATH = os.environ.get(
    "XDZS_PROX_PARAMS_PATH",
    os.path.join(LEGACY_AGENT_DIR, "config", "proximity_params.json"),
)
CAMERAS_YAML_PATH = os.path.join(LEGACY_AGENT_DIR, "config", "cameras.yaml")

# 程序同步时默认保留的现场配置（codeOnly / merge 基线）
_KEEP_CONFIG_NAMES = ("cameras.yaml", "proximity_params.json")


def _safe_hw_profile(name):
    n = str(name or "").strip()
    if not n or not re.match(r"^[A-Za-z0-9._\-]+$", n):
        return None
    return n


def read_hw_profile():
    """机载当前硬件档案：环境变量 > onboard 根文件 > legacy Agent 旁文件 > 默认微雪。"""
    env = _safe_hw_profile(os.environ.get("XDZS_HW_PROFILE"))
    if env:
        return env
    for path in (HW_PROFILE_PATH, LEGACY_HW_PROFILE_PATH):
        try:
            if not os.path.isfile(path):
                continue
            with open(path, "r", encoding="utf-8") as f:
                line = f.readline()
            p = _safe_hw_profile((line or "").strip())
            if p:
                return p
        except Exception:
            pass
    return DEFAULT_HW_PROFILE


def write_hw_profile(profile):
    p = _safe_hw_profile(profile) or DEFAULT_HW_PROFILE
    for path in (HW_PROFILE_PATH, LEGACY_HW_PROFILE_PATH):
        try:
            parent = os.path.dirname(path)
            if parent and not os.path.isdir(parent):
                os.makedirs(parent)
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                f.write(p + "\n")
            os.replace(tmp, path)
        except Exception:
            pass
    return p


def _safe_version(name):
    n = str(name or "").strip()
    if not n or not re.match(r"^[A-Za-z0-9._+\-]+$", n):
        return None
    if ".." in n or "/" in n or "\\" in n:
        return None
    return n


def _normalize_config_policy(raw):
    p = str(raw or "").strip() or DEFAULT_CONFIG_POLICY
    if p not in CONFIG_POLICIES:
        return DEFAULT_CONFIG_POLICY
    return p


def _no_proxy_env(base=None):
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


def _http_get_bytes(url, timeout=120.0):
    url = str(url or "").strip()
    if not url.startswith("http://") and not url.startswith("https://"):
        raise ValueError("invalid url")
    timeout = float(timeout)
    try:
        import subprocess

        fd, tmp = tempfile.mkstemp(prefix="navup_", suffix=".bin")
        os.close(fd)
        try:
            cmd = [
                "curl", "-fsSL", "--noproxy", "*",
                "--connect-timeout", "15",
                "--max-time", str(max(30, int(timeout))),
                "-o", tmp, url,
            ]
            p = subprocess.call(cmd, env=_no_proxy_env(), timeout=timeout + 20)
            if p == 0 and os.path.getsize(tmp) > 0:
                with open(tmp, "rb") as f:
                    return f.read()
        finally:
            try:
                os.remove(tmp)
            except Exception:
                pass
    except Exception:
        pass
    opener = urllib_request.build_opener(urllib_request.ProxyHandler({}))
    req = urllib_request.Request(url)
    resp = opener.open(req, timeout=timeout)
    try:
        return resp.read()
    finally:
        try:
            resp.close()
        except Exception:
            pass


def _sha256_bytes(data):
    h = hashlib.sha256()
    h.update(data)
    return h.hexdigest()


def _file_fingerprint(path, limit=65536):
    """短指纹：size + sha256 前 12 位；不存在则空串。"""
    try:
        if not os.path.isfile(path):
            return ""
        size = os.path.getsize(path)
        h = hashlib.sha256()
        with open(path, "rb") as f:
            h.update(f.read(limit))
        return "%s:%s" % (size, h.hexdigest()[:12])
    except Exception:
        return ""


def _read_json(path, default=None):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return default


def _write_json(path, obj):
    parent = os.path.dirname(path)
    if parent and not os.path.isdir(parent):
        os.makedirs(parent)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.replace(tmp, path)


def _deep_merge_missing(base, overlay):
    """把 overlay 中 base 缺失的键补进 base（不覆盖已有）。"""
    if not isinstance(base, dict):
        base = {}
    if not isinstance(overlay, dict):
        return base
    out = dict(base)
    for k, v in overlay.items():
        if k not in out:
            out[k] = v
        elif isinstance(out.get(k), dict) and isinstance(v, dict):
            out[k] = _deep_merge_missing(out[k], v)
    return out


def _resolve_link(path):
    if not os.path.exists(path) and not os.path.islink(path):
        return None
    try:
        return os.path.realpath(path)
    except Exception:
        return path if os.path.isdir(path) else None


def _read_manifest(release_dir):
    return _read_json(os.path.join(release_dir, "manifest.json"), {}) or {}


def _probe_path_present(path):
    return bool(path) and (os.path.isfile(path) or os.path.isdir(path))


def _probe_components():
    """探测已装组件与配置指纹，供 queryVersion / 向导展示。"""
    cur = _resolve_link(CURRENT_LINK)
    man = _read_manifest(cur) if cur else {}
    declared = man.get("components") if isinstance(man.get("components"), list) else []
    hp = read_hw_profile()

    items = []

    def add(cid, label, present, detail=None, config_fp=""):
        row = {
            "id": cid,
            "label": label,
            "present": bool(present),
            "configFingerprint": config_fp or "",
        }
        if detail:
            row["detail"] = str(detail)[:120]
        items.append(row)

    agent_py = os.path.join(LEGACY_AGENT_DIR, "agent.py")
    add(
        "mqtt_agent",
        "MQTT Agent",
        _probe_path_present(agent_py) or (cur and _probe_path_present(os.path.join(cur, "mqtt_agent"))),
        LEGACY_AGENT_DIR,
    )
    add(
        "nav_exec",
        "导航执行层",
        cur and _probe_path_present(os.path.join(cur, "nav_exec")),
        os.path.join(cur or "", "nav_exec") if cur else "",
    )
    hub_runtime = _pick_existing_sensor_hub_runtime()
    hub_server = os.path.join(hub_runtime, "server.py") if hub_runtime else ""
    hub_in_release = cur and os.path.join(cur, "sensor_hub", "server.py")
    hub_cfg = (
        os.path.join(hub_runtime, "config", "config.json")
        if hub_runtime
        else os.path.join(SENSOR_HUB_DIR, "config", "config.json")
    )
    add(
        "sensor_hub",
        "传感器枢纽",
        (hub_server and _probe_path_present(hub_server))
        or (hub_in_release and _probe_path_present(hub_in_release)),
        hub_runtime
        if hub_server and _probe_path_present(hub_server)
        else (hub_in_release or ""),
        _file_fingerprint(hub_cfg),
    )
    add(
        "adapters",
        "硬件档案",
        cur and _probe_path_present(os.path.join(cur, "adapters", hp)),
        hp,
    )
    add(
        "proximity",
        "近距闸参数",
        _probe_path_present(PROXIMITY_PARAMS_PATH)
        or _probe_path_present(os.path.join(LEGACY_AGENT_DIR, "src", "proximity_local.py")),
        PROXIMITY_PARAMS_PATH,
        _file_fingerprint(PROXIMITY_PARAMS_PATH),
    )
    add(
        "cameras",
        "相机目录",
        _probe_path_present(CAMERAS_YAML_PATH)
        or (
            cur
            and _probe_path_present(os.path.join(cur, "adapters", hp, "cameras.yaml"))
        ),
        CAMERAS_YAML_PATH,
        _file_fingerprint(CAMERAS_YAML_PATH),
    )

    # 若包声明了额外 id，补一条未知探测
    known = set([x["id"] for x in items])
    for cid in declared:
        c = str(cid or "").strip()
        if c and c not in known:
            add(c, c, cur and _probe_path_present(os.path.join(cur, c)), "")

    return items


def current_version_info():
    """供 health / queryVersion（含组件探测）。"""
    info = {
        "onboardNavVersion": "",
        "onboardNavGit": "",
        "onboardNavBuiltAt": 0,
        "onboardNavPrevious": "",
        "onboardNavRoot": ONBOARD_ROOT,
        "hwProfile": read_hw_profile(),
        "components": [],
        "configPolicySupported": sorted(CONFIG_POLICIES),
        "defaultConfigPolicy": DEFAULT_CONFIG_POLICY,
    }
    active = _read_json(ACTIVE_JSON, {}) or {}
    if active.get("hwProfile"):
        info["hwProfile"] = str(active.get("hwProfile"))
    cur = _resolve_link(CURRENT_LINK)
    if cur:
        man = _read_manifest(cur)
        info["onboardNavVersion"] = str(
            active.get("version") or man.get("version") or os.path.basename(cur) or ""
        )
        info["onboardNavGit"] = str(man.get("gitDescribe") or active.get("gitDescribe") or "")
        if man.get("hwProfile"):
            info["hwProfile"] = str(man.get("hwProfile"))
        try:
            info["onboardNavBuiltAt"] = int(man.get("builtAt") or active.get("builtAt") or 0)
        except Exception:
            info["onboardNavBuiltAt"] = 0
        if isinstance(man.get("components"), list):
            info["packageComponents"] = list(man.get("components"))
    elif os.path.isfile(os.path.join(LEGACY_AGENT_DIR, "VERSION")):
        try:
            with open(os.path.join(LEGACY_AGENT_DIR, "VERSION"), "r", encoding="utf-8") as f:
                info["onboardNavVersion"] = f.read().strip()
        except Exception:
            pass
    prev = _resolve_link(PREVIOUS_LINK)
    if prev:
        pman = _read_manifest(prev)
        info["onboardNavPrevious"] = str(pman.get("version") or os.path.basename(prev) or "")
    try:
        info["components"] = _probe_components()
    except Exception as e:
        info["componentsProbeError"] = str(e)[:120]
        info["components"] = []
    return info


def _copy_tree_overwrite(src, dst, skip_names=None):
    """把 src 树同步到 dst；skip_names 为顶层文件名集合（不覆盖）。"""
    skip = set(skip_names or ())
    if not os.path.isdir(src):
        return False, "源目录不存在"
    if not os.path.isdir(dst):
        os.makedirs(dst)
    for name in os.listdir(src):
        if name.endswith(".pyc") or name == "__pycache__":
            continue
        if name in skip:
            continue
        s = os.path.join(src, name)
        d = os.path.join(dst, name)
        if os.path.isdir(s):
            if os.path.isdir(d):
                shutil.rmtree(d, ignore_errors=True)
            shutil.copytree(s, d)
        elif os.path.isfile(s):
            shutil.copy2(s, d)
    return True, "ok"


def _apply_json_config_policy(dst_path, default_path, policy, report_key, report):
    """对 JSON 配置按策略写入；更新 report[report_key]。"""
    action = "skipped"
    default_obj = _read_json(default_path, None)
    exists = os.path.isfile(dst_path)
    if policy == "codeOnly":
        action = "kept" if exists else "absent"
    elif policy == "resetDefaults":
        if default_obj is None:
            action = "no_default"
        else:
            _write_json(dst_path, default_obj)
            action = "reset"
    elif policy == "merge":
        if default_obj is None:
            action = "no_default"
        elif not exists:
            _write_json(dst_path, default_obj)
            action = "installed_default"
        else:
            cur = _read_json(dst_path, {}) or {}
            merged = _deep_merge_missing(cur, default_obj)
            _write_json(dst_path, merged)
            action = "merged"
    report[report_key] = action
    return action


def _apply_cameras_policy(release_dir, hw_profile, policy, report):
    """相机 yaml：codeOnly 保留；resetDefaults 用 adapters/<profile>/cameras.yaml；merge 仅在缺失时安装。"""
    src = os.path.join(release_dir, "adapters", hw_profile, "cameras.yaml")
    if not os.path.isfile(src):
        # 兼容包内 defaults
        alt = os.path.join(release_dir, "defaults", "cameras.yaml")
        src = alt if os.path.isfile(alt) else src
    exists = os.path.isfile(CAMERAS_YAML_PATH)
    if policy == "codeOnly":
        report["cameras"] = "kept" if exists else "absent"
        return
    if policy == "merge":
        if exists:
            report["cameras"] = "kept"
            return
        if os.path.isfile(src):
            parent = os.path.dirname(CAMERAS_YAML_PATH)
            if parent and not os.path.isdir(parent):
                os.makedirs(parent)
            shutil.copy2(src, CAMERAS_YAML_PATH)
            report["cameras"] = "installed_default"
        else:
            report["cameras"] = "no_default"
        return
    # resetDefaults
    if os.path.isfile(src):
        parent = os.path.dirname(CAMERAS_YAML_PATH)
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        shutil.copy2(src, CAMERAS_YAML_PATH)
        report["cameras"] = "reset"
    else:
        report["cameras"] = "no_default"


def _sync_legacy_agent(release_dir, config_policy=DEFAULT_CONFIG_POLICY, report=None):
    """把包内 mqtt_agent 同步到现网 /home/ws/services/mqtt_agent；按策略处理配置。"""
    if report is None:
        report = {}
    src = os.path.join(release_dir, "mqtt_agent")
    if not os.path.isdir(src):
        return False, "包内无 mqtt_agent"
    if not os.path.isdir(LEGACY_AGENT_DIR):
        os.makedirs(LEGACY_AGENT_DIR)

    # codeOnly / merge：先备份再还原配置；resetDefaults：不还原（随后写默认）
    keep_backup = {}
    if config_policy != "resetDefaults":
        for name in _KEEP_CONFIG_NAMES:
            p = os.path.join(LEGACY_AGENT_DIR, "config", name)
            if os.path.isfile(p):
                bak = p + ".bak_upgrade"
                try:
                    shutil.copy2(p, bak)
                    keep_backup[name] = bak
                except Exception:
                    pass

    ok, msg = _copy_tree_overwrite(src, LEGACY_AGENT_DIR, skip_names=())
    if not ok:
        return False, msg

    if config_policy != "resetDefaults":
        for name, bak in keep_backup.items():
            try:
                if os.path.isfile(bak):
                    shutil.copy2(bak, os.path.join(LEGACY_AGENT_DIR, "config", name))
                    os.remove(bak)
            except Exception:
                pass
        for name in _KEEP_CONFIG_NAMES:
            if name not in keep_backup:
                # 现场原本没有，保持没有（merge 稍后补默认）
                pass

    man = _read_manifest(release_dir)
    ver = str(man.get("version") or "")
    if ver:
        try:
            with open(os.path.join(LEGACY_AGENT_DIR, "VERSION"), "w", encoding="utf-8") as f:
                f.write(ver + "\n")
        except Exception:
            pass
    hp = _safe_hw_profile(man.get("hwProfile")) or DEFAULT_HW_PROFILE
    write_hw_profile(hp)

    # 配置策略
    prox_default = os.path.join(release_dir, "defaults", "proximity_params.json")
    _apply_json_config_policy(
        PROXIMITY_PARAMS_PATH, prox_default, config_policy, "proximity", report
    )
    _apply_cameras_policy(release_dir, hp, config_policy, report)
    report["mqtt_agent"] = "synced"
    report["nav_exec"] = (
        "linked" if os.path.isdir(os.path.join(release_dir, "nav_exec")) else "absent_in_pkg"
    )
    return True, "synced"


def _norm_path(p):
    return str(p or "").replace("\\", "/").rstrip("/")


def _sensor_hub_runtime_candidates():
    """宿主机 systemd 运行目录在本进程可见的候选路径（优先可写挂载镜像）。"""
    cands = []
    for p in (
        SENSOR_HUB_DIR_IN_CONTAINER,
        SENSOR_HUB_DIR,
        "/home/ws/services/sensor_hub",
        "/home/jetson/robot/services/sensor_hub",
        "/host/home/jetson/robot/services/sensor_hub",
        "/host" + _norm_path(SENSOR_HUB_DIR),
    ):
        n = _norm_path(p)
        if n and n not in cands:
            cands.append(n)
    return cands


def _pick_existing_sensor_hub_runtime():
    """探测已有的宿主机运行目录（含容器挂载镜像）。"""
    for d in _sensor_hub_runtime_candidates():
        if _probe_path_present(os.path.join(d, "server.py")):
            return d
    for d in _sensor_hub_runtime_candidates():
        if os.path.isdir(d):
            return d
    return ""


def _is_host_runtime_hub_path(path):
    """是否宿主机真实运行路径（点「重启 sensor_hub」可换新代码）。"""
    p = _norm_path(path)
    if not p:
        return False
    if "sensor_hub_live" in p:
        return False
    if "/xdzs_onboard/" in p and ("releases" in p or "current" in p):
        return False
    for good in _sensor_hub_runtime_candidates():
        if p == good or p.startswith(good + "/"):
            return True
    return False


def _which(cmd):
    try:
        from shutil import which
        return which(cmd)
    except Exception:
        pass
    for d in os.environ.get("PATH", "").split(os.pathsep):
        cand = os.path.join(d, cmd)
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def _host_ssh_hub_targets():
    """容器内经 SSH 写宿主机 hub 时的目标 host 列表。"""
    env = (os.environ.get("XDZS_HUB_SSH_HOST") or os.environ.get("XDZS_OAK_SSH_HOST") or "").strip()
    hosts = []
    for h in ("127.0.0.1", "172.17.0.1", env, "192.168.1.167", "192.168.1.176"):
        if h and h not in hosts:
            hosts.append(h)
    return hosts


def _sync_sensor_hub_via_ssh(src, config_policy, report):
    """本地挂载不可写时：ssh/scp 同步到宿主机 SENSOR_HUB_DIR。"""
    import subprocess

    remote_dir = _norm_path(SENSOR_HUB_DIR) or "/home/jetson/robot/services/sensor_hub"
    user = (
        os.environ.get("XDZS_HUB_SSH_USER")
        or os.environ.get("XDZS_OAK_SSH_USER")
        or "jetson"
    ).strip()
    password = (
        os.environ.get("XDZS_HUB_SSH_PASS")
        or os.environ.get("XDZS_OAK_SSH_PASS")
        or "jetson"
    )
    sshpass = _which("sshpass")
    scp = _which("scp")
    ssh = _which("ssh")
    if not ssh or not scp:
        return None, "ssh/scp_not_found"

    # 先在本机临时目录打好树（含 config 策略）
    tmp = tempfile.mkdtemp(prefix="hubsync_")
    try:
        ok, msg = _copy_tree_overwrite(src, tmp)
        if not ok:
            return None, msg
        cfg_path = os.path.join(tmp, "config", "config.json")
        default_cfg = os.path.join(src, "config.example.json")
        # 远程若已有 config，先拉下来再按策略合并
        last_err = ""
        for host in _host_ssh_hub_targets():
            try:
                ssh_base = [
                    "ssh",
                    "-o", "StrictHostKeyChecking=no",
                    "-o", "UserKnownHostsFile=/dev/null",
                    "-o", "ConnectTimeout=6",
                    "%s@%s" % (user, host),
                ]
                scp_base = [
                    "scp",
                    "-o", "StrictHostKeyChecking=no",
                    "-o", "UserKnownHostsFile=/dev/null",
                    "-o", "ConnectTimeout=6",
                    "-r",
                ]
                if sshpass:
                    ssh_cmd = ["sshpass", "-p", password] + ssh_base
                    scp_cmd = ["sshpass", "-p", password] + scp_base
                else:
                    ssh_cmd = ssh_base + ["-o", "BatchMode=yes"]
                    scp_cmd = scp_base

                # mkdir + 可选拉 config
                subprocess.check_output(
                    ssh_cmd + ["mkdir -p %s/plugins" % remote_dir],
                    stderr=subprocess.STDOUT,
                    timeout=20,
                    universal_newlines=True,
                )
                if config_policy != "resetDefaults":
                    try:
                        remote_cfg = "%s@%s:%s/config/config.json" % (user, host, remote_dir)
                        local_cfg = os.path.join(tmp, "config", "config.json")
                        subprocess.check_output(
                            scp_cmd + [remote_cfg, local_cfg],
                            stderr=subprocess.STDOUT,
                            timeout=20,
                            universal_newlines=True,
                        )
                    except Exception:
                        pass
                _apply_json_config_policy(
                    cfg_path, default_cfg, config_policy, "sensor_hub_config", report
                )
                # 推送整树（scp -r 会在远端建同名末级目录，故推内容）
                for name in os.listdir(tmp):
                    local_item = os.path.join(tmp, name)
                    remote_item = "%s@%s:%s/%s" % (user, host, remote_dir, name)
                    subprocess.check_output(
                        scp_cmd + [local_item, remote_item],
                        stderr=subprocess.STDOUT,
                        timeout=60,
                        universal_newlines=True,
                    )
                print("[upgrade_local] sensor_hub ssh → %s@%s:%s" % (user, host, remote_dir))
                return remote_dir, "ssh:%s" % host
            except Exception as e:
                last_err = "%s:%s" % (host, e)
                continue
        return None, last_err or "ssh_failed"
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _apply_hub_tree_to_dst(src, dst, config_policy, report):
    """把包内 sensor_hub 覆盖到 dst，并按策略处理 config.json。"""
    parent = os.path.dirname(dst)
    if parent and not os.path.isdir(parent):
        if not os.access(os.path.dirname(parent) or "/", os.W_OK):
            raise OSError("parent not writable: %s" % parent)
    if not os.path.isdir(dst):
        os.makedirs(dst)
    cfg_path = os.path.join(dst, "config", "config.json")
    cfg_bak = None
    if config_policy != "resetDefaults" and os.path.isfile(cfg_path):
        cfg_bak = cfg_path + ".bak_upgrade"
        shutil.copy2(cfg_path, cfg_bak)
    ok, msg = _copy_tree_overwrite(src, dst)
    if not ok:
        raise OSError(msg or "copy failed")
    if cfg_bak and os.path.isfile(cfg_bak):
        try:
            shutil.copy2(cfg_bak, cfg_path)
            os.remove(cfg_bak)
        except Exception:
            pass
    default_cfg = os.path.join(src, "config.example.json")
    _apply_json_config_policy(
        cfg_path, default_cfg, config_policy, "sensor_hub_config", report
    )
    return dst


def _sync_sensor_hub(release_dir, config_policy=DEFAULT_CONFIG_POLICY, report=None):
    """同步 sensor_hub 到宿主机运行目录；不可写时再试 SSH，最后才落 live。"""
    if report is None:
        report = {}
    src = os.path.join(release_dir, "sensor_hub")
    if not os.path.isdir(src):
        report["sensor_hub"] = "absent_in_pkg"
        return True, "no sensor_hub in package"

    # 1) 优先写宿主机运行路径（含 /home/ws/services/sensor_hub 挂载镜像）
    applied = None
    last_err = ""
    for dst in _sensor_hub_runtime_candidates():
        try:
            applied = _apply_hub_tree_to_dst(src, dst, config_policy, report)
            break
        except Exception as e:
            last_err = str(e)[:120]
            continue

    # 2) 本地不可写 → SSH 推宿主机
    if not applied:
        ssh_dst, ssh_msg = _sync_sensor_hub_via_ssh(src, config_policy, report)
        if ssh_dst:
            applied = ssh_dst
            report["sensor_hubVia"] = ssh_msg
        elif ssh_msg:
            last_err = (last_err + ";" + ssh_msg) if last_err else ssh_msg

    # 3) 兜底：仅容器内 live（重启按钮无法换宿主机进程）
    live_dst = _norm_path(os.path.join(ONBOARD_ROOT, "sensor_hub_live"))
    if not applied:
        try:
            applied = _apply_hub_tree_to_dst(src, live_dst, config_policy, report)
        except Exception as e:
            last_err = str(e)[:120]

    if applied:
        report["sensor_hub"] = "synced:%s" % applied
        report["sensor_hubRuntime"] = bool(_is_host_runtime_hub_path(applied))
        report["restartHints"] = list(
            set((report.get("restartHints") or []) + ["sensor_hub", "mqtt_agent"])
        )
        return True, "sensor_hub → " + applied
    report["sensor_hub"] = "release_only"
    report["sensor_hubRuntime"] = False
    if last_err:
        report["sensor_hubNote"] = last_err
    return True, "sensor_hub kept in release only"


def _atomic_symlink(link_path, target_dir):
    parent = os.path.dirname(link_path)
    if parent and not os.path.isdir(parent):
        os.makedirs(parent)
    tmp = link_path + ".tmp_link"
    try:
        if os.path.islink(tmp) or os.path.exists(tmp):
            os.remove(tmp)
    except Exception:
        pass
    os.symlink(target_dir, tmp)
    os.replace(tmp, link_path)


def _extract_tar_gz(data, dest_parent):
    fd, tmp = tempfile.mkstemp(prefix="navpkg_", suffix=".tar.gz")
    os.close(fd)
    try:
        with open(tmp, "wb") as f:
            f.write(data)
        if not os.path.isdir(dest_parent):
            os.makedirs(dest_parent)
        with tarfile.open(tmp, "r:gz") as tar:
            members = []
            for m in tar.getmembers():
                name = m.name.replace("\\", "/")
                if name.startswith("/") or ".." in name.split("/"):
                    raise ValueError("unsafe tar member: " + name[:80])
                members.append(m)
            tar.extractall(dest_parent, members=members)
        for name in os.listdir(dest_parent):
            cand = os.path.join(dest_parent, name)
            if os.path.isdir(cand) and os.path.isfile(os.path.join(cand, "manifest.json")):
                return cand
        raise ValueError("包内未找到 manifest.json")
    finally:
        try:
            os.remove(tmp)
        except Exception:
            pass


def _action_zh(action):
    """把内部动作码翻成可读中文。"""
    m = {
        "synced": "程序已更新",
        "linked": "已挂到当前版本目录",
        "kept": "配置已保留（未改）",
        "merged": "已合并缺省键（未覆盖已有）",
        "reset": "已重置为包内默认",
        "installed_default": "原无配置，已写入包内默认",
        "absent": "现场原本无此文件",
        "absent_in_pkg": "本包未包含",
        "no_default": "包内无默认文件，未改",
        "release_only": "仅落在版本目录，未同步到运行路径",
        "skipped": "跳过",
    }
    a = str(action or "")
    if a.startswith("synced:"):
        return "程序已同步到 " + a.split(":", 1)[1]
    return m.get(a, a or "未知")


def _build_impact(report, payload=None, before_info=None, package_components=None):
    """生成面向 UI 的影响摘要：重启、生效、变更清单。"""
    payload = payload or {}
    before_info = before_info or {}
    restart_agent = bool(payload.get("restartAgent", True))
    policy = report.get("configPolicy") or DEFAULT_CONFIG_POLICY
    policy_zh = {
        "codeOnly": "只更新程序，保留现场配置",
        "merge": "程序更新 + 合并缺省配置",
        "resetDefaults": "程序更新 + 重置为包内默认",
    }.get(policy, policy)

    ver_before = str(
        before_info.get("onboardNavVersion")
        or report.get("versionBefore")
        or ""
    )
    ver_after = str(report.get("version") or "")
    comps = report.get("components") or {}

    changes = []
    labels = {
        "mqtt_agent": "MQTT Agent 程序",
        "nav_exec": "导航执行层 nav_exec",
        "sensor_hub": "传感器枢纽 sensor_hub",
        "proximity": "近距闸参数 proximity_params.json",
        "cameras": "相机目录 cameras.yaml",
        "sensor_hub_config": "sensor_hub 配置 config.json",
    }
    for cid, lab in labels.items():
        raw = comps.get(cid)
        if raw is None or raw == "":
            continue
        changes.append({
            "id": cid,
            "label": lab,
            "action": str(raw),
            "actionZh": _action_zh(raw),
        })

    # adapters 无单独同步动作，补一句「随包装入」
    if "adapters" in (package_components or []) and not any(
        x.get("id") == "adapters" for x in changes
    ):
        changes.append({
            "id": "adapters",
            "label": "硬件档案 adapters",
            "action": "in_package",
            "actionZh": "已随包装入版本目录（供默认 cameras 等）",
        })

    restart = {
        "agent": "scheduled" if restart_agent else "manual_required",
        "agentZh": (
            "安装成功后 Agent 将自动重启（约 5～15 秒），新程序随后生效"
            if restart_agent
            else "未勾选自动重启：需手动重启 Agent 后程序才生效"
        ),
        "sensor_hub": "none",
        "sensor_hubZh": "本次未改动运行中的 sensor_hub，或无需重启",
    }
    hub_act = str(comps.get("sensor_hub") or "")
    hub_runtime = bool(report.get("sensor_hubRuntime"))
    if hub_act.startswith("synced:"):
        dest = hub_act.split(":", 1)[1].strip()
        # /home/ws/services/sensor_hub = 宿主机挂载镜像，可生效；仅 sensor_hub_live 无效
        if hub_runtime or _is_host_runtime_hub_path(dest):
            restart["sensor_hub"] = "ui_restart"
            restart["sensor_hubZh"] = (
                "sensor_hub 已更新到宿主机运行目录 %s；请在本页点「重启 sensor_hub」（MQTT，无需 SSH）"
                % dest
            )
            hints = list(report.get("restartHints") or [])
            if "sensor_hub" not in hints:
                hints.append("sensor_hub")
            report["restartHints"] = hints
        else:
            restart["sensor_hub"] = "not_applied"
            restart["sensor_hubZh"] = (
                "sensor_hub 只写到 %s（非宿主机运行目录）；"
                "点「重启 sensor_hub」不会换新代码。请确认 /home/ws/services/sensor_hub 可写或再跑 _deploy_sensor_hub"
                % dest
            )
    elif hub_act.startswith("synced"):
        restart["sensor_hub"] = "ui_restart"
        restart["sensor_hubZh"] = (
            "sensor_hub 文件已更新；请在本页点「重启 sensor_hub」（MQTT，无需 SSH）"
        )
        hints = list(report.get("restartHints") or [])
        if "sensor_hub" not in hints:
            hints.append("sensor_hub")
        report["restartHints"] = hints
    elif hub_act == "release_only":
        restart["sensor_hub"] = "not_applied"
        restart["sensor_hubZh"] = (
            "sensor_hub 仅在版本目录，未同步到运行路径；超声枢纽仍用旧文件，"
            "需要时再跑 _deploy_sensor_hub 或检查 /home/ws/services/sensor_hub 可写"
        )

    how_to_verify = [
        "等待 Agent 自动重启完成后，点「刷新探测」或「再确认」",
        "「当前版本」应显示 %s（安装前：%s）" % (ver_after or "（目标版）", ver_before or "无"),
        "能力指示灯 / health 中 onboardNavVersion 与上面一致即程序侧已生效",
    ]
    if restart["sensor_hub"] == "ui_restart":
        how_to_verify.append("在本页点「重启 sensor_hub」后再看超声/proximity")
    elif restart["sensor_hub"] == "not_applied":
        how_to_verify.append("本次 sensor_hub 运行文件未真正替换，重启按钮无法让新代码生效")

    summary = [
        "配置策略：%s" % policy_zh,
        "版本：%s → %s" % (ver_before or "（无）", ver_after or "（未知）"),
        restart["agentZh"],
    ]
    if restart["sensor_hub"] != "none":
        summary.append(restart["sensor_hubZh"])
    for ch in changes:
        summary.append("%s：%s" % (ch["label"], ch["actionZh"]))

    impact = {
        "versionBefore": ver_before,
        "versionAfter": ver_after,
        "configPolicy": policy,
        "configPolicyZh": policy_zh,
        "restart": restart,
        "restartAgent": restart_agent,
        "changes": changes,
        "impactSummary": summary,
        "howToVerify": how_to_verify,
        "effectiveWhen": (
            "Agent 重启完成后程序生效；配置按策略已写入磁盘（codeOnly 则配置未改）"
        ),
    }
    report["impact"] = impact
    report["impactSummary"] = summary
    report["versionBefore"] = ver_before
    report["howToVerify"] = how_to_verify
    return report


def install_nav(payload, progress=None, sim=False):
    """安装导航系统包。progress(stage, msg) 可选。成功时 msg 为 JSON 报告。"""
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    config_policy = _normalize_config_policy((payload or {}).get("configPolicy"))
    before_info = {}
    try:
        before_info = current_version_info() or {}
    except Exception:
        before_info = {}

    if sim:
        ver = str((payload or {}).get("version") or "sim")
        prog("done", "sim ok")
        report = {
            "version": ver,
            "configPolicy": config_policy,
            "sim": True,
            "restartHints": ["mqtt_agent"],
            "components": {"mqtt_agent": "synced", "nav_exec": "linked"},
        }
        _build_impact(report, payload=payload, before_info=before_info)
        return True, json.dumps(report, ensure_ascii=False)

    version = _safe_version((payload or {}).get("version"))
    package_url = str((payload or {}).get("packageUrl") or "").strip()
    expect_sha = str((payload or {}).get("sha256") or "").strip().lower()
    want_profile = _safe_hw_profile((payload or {}).get("hwProfile")) or read_hw_profile()
    if not version:
        return False, "version 非法"
    if not package_url:
        return False, "缺少 packageUrl"
    if not expect_sha or len(expect_sha) < 32:
        return False, "缺少 sha256"

    if not os.path.isdir(RELEASES):
        os.makedirs(RELEASES)

    prog("downloading", version)
    data = _http_get_bytes(package_url, timeout=180.0)
    if not data or len(data) < 64:
        return False, "下载失败或包过小"

    prog("verifying", "")
    got = _sha256_bytes(data)
    if got != expect_sha:
        return False, "sha256 不匹配"

    prog("installing", version)
    extract_tmp = tempfile.mkdtemp(prefix="navext_", dir=RELEASES)
    report = {
        "configPolicy": config_policy,
        "restartHints": ["mqtt_agent"],
        "components": {},
        "versionBefore": str(before_info.get("onboardNavVersion") or ""),
    }
    try:
        try:
            report["componentsBefore"] = _probe_components()
        except Exception:
            pass
        extracted = _extract_tar_gz(data, extract_tmp)
        man = _read_manifest(extracted)
        pkg_profile = _safe_hw_profile(man.get("hwProfile")) or DEFAULT_HW_PROFILE
        compat = man.get("compatibleProfiles") or [pkg_profile]
        if not isinstance(compat, list):
            compat = [pkg_profile]
        compat_set = set([_safe_hw_profile(x) or "" for x in compat])
        if want_profile not in compat_set and pkg_profile != want_profile:
            return False, "hwProfile 不匹配: device=%s package=%s" % (want_profile, pkg_profile)
        pkg_ver = _safe_version(man.get("version") or version) or version
        release_dir = os.path.join(RELEASES, pkg_ver)
        if os.path.isdir(release_dir):
            shutil.rmtree(release_dir, ignore_errors=True)
        shutil.move(extracted, release_dir)

        old_cur = _resolve_link(CURRENT_LINK)
        if old_cur and os.path.realpath(old_cur) != os.path.realpath(release_dir):
            _atomic_symlink(PREVIOUS_LINK, old_cur)

        _atomic_symlink(CURRENT_LINK, release_dir)
        ok_sync, sync_msg = _sync_legacy_agent(
            release_dir, config_policy=config_policy, report=report
        )
        if not ok_sync:
            return False, sync_msg

        prog("syncing_hub", "")
        ok_hub, hub_msg = _sync_sensor_hub(
            release_dir, config_policy=config_policy, report=report
        )
        if not ok_hub:
            return False, hub_msg

        write_hw_profile(pkg_profile)
        active = {
            "version": pkg_ver,
            "hwProfile": pkg_profile,
            "gitDescribe": man.get("gitDescribe") or "",
            "builtAt": man.get("builtAt") or 0,
            "installedAt": int(time.time()),
            "sha256": got,
            "configPolicy": config_policy,
        }
        _write_json(ACTIVE_JSON, active)
        report["version"] = pkg_ver
        report["hwProfile"] = pkg_profile
        report["message"] = "installed %s hwProfile=%s policy=%s" % (
            pkg_ver, pkg_profile, config_policy
        )
        report["components"] = {
            "mqtt_agent": report.get("mqtt_agent"),
            "nav_exec": report.get("nav_exec"),
            "sensor_hub": report.get("sensor_hub"),
            "proximity": report.get("proximity"),
            "cameras": report.get("cameras"),
            "sensor_hub_config": report.get("sensor_hub_config"),
        }
        try:
            report["componentsAfter"] = _probe_components()
        except Exception:
            pass
        _build_impact(
            report,
            payload=payload,
            before_info=before_info,
            package_components=man.get("components") if isinstance(man.get("components"), list) else None,
        )
        prog("done", pkg_ver)
        return True, json.dumps(report, ensure_ascii=False)
    finally:
        shutil.rmtree(extract_tmp, ignore_errors=True)


def rollback_nav(payload, progress=None, sim=False):
    def prog(stage, msg=""):
        if callable(progress):
            try:
                progress(stage, msg)
            except Exception:
                pass

    before_info = {}
    try:
        before_info = current_version_info() or {}
    except Exception:
        before_info = {}

    if sim:
        prog("done", "sim rollback")
        return True, "sim rollbackNav"

    prev = _resolve_link(PREVIOUS_LINK)
    if not prev or not os.path.isdir(prev):
        return False, "无 previous 可回滚"
    cur = _resolve_link(CURRENT_LINK)
    prog("installing", "rollback")
    if cur and os.path.realpath(cur) != os.path.realpath(prev):
        _atomic_symlink(PREVIOUS_LINK, cur)
    _atomic_symlink(CURRENT_LINK, prev)
    # 回滚默认 codeOnly，保留现场配置
    report = {
        "configPolicy": "codeOnly",
        "rollback": True,
        "restartHints": ["mqtt_agent"],
        "versionBefore": str(before_info.get("onboardNavVersion") or ""),
    }
    ok_sync, sync_msg = _sync_legacy_agent(prev, config_policy="codeOnly", report=report)
    if not ok_sync:
        return False, sync_msg
    _sync_sensor_hub(prev, config_policy="codeOnly", report=report)
    man = _read_manifest(prev)
    ver = str(man.get("version") or os.path.basename(prev))
    hp = _safe_hw_profile(man.get("hwProfile")) or read_hw_profile()
    write_hw_profile(hp)
    _write_json(ACTIVE_JSON, {
        "version": ver,
        "hwProfile": hp,
        "gitDescribe": man.get("gitDescribe") or "",
        "builtAt": man.get("builtAt") or 0,
        "installedAt": int(time.time()),
        "rolledBack": True,
    })
    report["version"] = ver
    report["message"] = "rolled back to " + ver
    report["components"] = {
        "mqtt_agent": report.get("mqtt_agent"),
        "nav_exec": report.get("nav_exec"),
        "sensor_hub": report.get("sensor_hub"),
        "proximity": report.get("proximity"),
        "cameras": report.get("cameras"),
        "sensor_hub_config": report.get("sensor_hub_config"),
    }
    _build_impact(report, payload=payload or {}, before_info=before_info)
    prog("done", ver)
    return True, json.dumps(report, ensure_ascii=False)


def _cross_process_lock():
    """安装/回滚跨进程互斥（MQTT Agent 与 Debug HTTP 双入口共用）。

    返回持有锁的文件对象（须在 finally 中 close 释放）；非 POSIX 平台返回 None
    （开发机无真实安装，降级为进程内不互斥）。
    """
    lock_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             ".upgrade.lock")
    try:
        import fcntl
    except ImportError:
        return None
    try:
        fh = open(lock_path, "a+")
        fcntl.flock(fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return fh
    except Exception:
        return None


def execute(action, payload, progress=None, sim=False):
    action = str(action or "").strip()
    if action not in ALLOWED:
        return False, "unknown action"
    if action == "queryVersion":
        info = current_version_info()
        return True, json.dumps(info, ensure_ascii=False)
    if action in ("installNav", "rollbackNav"):
        lock = _cross_process_lock()
        if lock is None and os.name == "posix":
            return False, "另一升级进行中（文件锁被占）"
        try:
            if action == "installNav":
                return install_nav(payload or {}, progress=progress, sim=sim)
            return rollback_nav(payload or {}, progress=progress, sim=sim)
        finally:
            if lock is not None:
                try:
                    import fcntl
                    fcntl.flock(lock, fcntl.LOCK_UN)
                except Exception:
                    pass
                try:
                    lock.close()
                except Exception:
                    pass
    return False, "unknown action"
