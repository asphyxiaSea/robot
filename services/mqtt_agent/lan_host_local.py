# -*- coding: utf-8 -*-
"""探测机载局域网 IPv4，供 MQTT presence/health 上报 lanIp。

优先 eth*/en*（有线），其次 wlan*；跳过 lo/docker/br-/veth。
无第三方依赖。
"""
from __future__ import print_function

import os
import re
import socket
import struct


def _is_rfc1918(ip):
    try:
        parts = [int(x) for x in ip.split(".")]
        if len(parts) != 4:
            return False
        a, b = parts[0], parts[1]
        if a == 10:
            return True
        if a == 172 and 16 <= b <= 31:
            return True
        if a == 192 and b == 168:
            return True
        return False
    except Exception:
        return False


def _iface_rank(name):
    """越小越优先。"""
    n = (name or "").lower()
    if n.startswith("eth") or n.startswith("en"):
        return 0
    if n.startswith("wlan") or n.startswith("wl"):
        return 1
    return 9


def _skip_iface(name):
    n = (name or "").lower()
    if not n or n == "lo":
        return True
    for p in ("docker", "br-", "veth", "virbr", "cni", "flannel", "kube"):
        if n.startswith(p) or p in n:
            return True
    return False


def _read_ipv4_sysfs():
    """从 /sys/class/net + /proc 或 ioctl 读各网卡 IPv4。"""
    base = "/sys/class/net"
    if not os.path.isdir(base):
        return []
    found = []
    try:
        names = os.listdir(base)
    except Exception:
        return []
    for name in names:
        if _skip_iface(name):
            continue
        # 优先读 operstate=up
        try:
            with open(os.path.join(base, name, "operstate"), "r") as f:
                state = (f.read() or "").strip().lower()
            if state not in ("up", "unknown"):
                continue
        except Exception:
            pass
        ip = _iface_ipv4(name)
        if ip and _is_rfc1918(ip):
            found.append((name, ip))
    found.sort(key=lambda x: (_iface_rank(x[0]), x[0]))
    return found


def _iface_ipv4(ifname):
    """ioctl SIOCGIFADDR；失败再试 ip -4 -o addr。"""
    try:
        import fcntl

        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            ifreq = struct.pack("256s", ifname[:15].encode("utf-8"))
            res = fcntl.ioctl(s.fileno(), 0x8915, ifreq)  # SIOCGIFADDR
            return socket.inet_ntoa(res[20:24])
        finally:
            s.close()
    except Exception:
        pass
    try:
        import subprocess

        out = subprocess.check_output(
            ["ip", "-4", "-o", "addr", "show", "dev", ifname],
            stderr=subprocess.DEVNULL,
            timeout=2,
        ).decode("utf-8", "ignore")
        m = re.search(r"inet\s+(\d+\.\d+\.\d+\.\d+)", out)
        if m:
            return m.group(1)
    except Exception:
        pass
    return None


def detect_lan_ip():
    """返回首选局域网 IPv4，或空串。"""
    try:
        items = _read_ipv4_sysfs()
        if items:
            return items[0][1]
    except Exception as e:
        print("[lan_host] detect err:", e)
    return ""


def detect_lan_ifaces():
    """返回 [{name, ip}, ...]（仅 RFC1918）。"""
    try:
        return [{"name": n, "ip": ip} for n, ip in _read_ipv4_sysfs()]
    except Exception:
        return []


def enrich_payload(payload):
    """就地写入 lanIp / lanIfaces；payload 须为 dict。"""
    if not isinstance(payload, dict):
        return payload
    ip = detect_lan_ip()
    ifaces = detect_lan_ifaces()
    if ip:
        payload["lanIp"] = ip
    if ifaces:
        payload["lanIfaces"] = ifaces
    return payload
