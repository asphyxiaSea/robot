# -*- coding: utf-8 -*-
"""串口会话层：一口一锁、常驻打开、原始收发。

协议插件（E09 / 日后 IMU）只经本层访问硬件，不各自 open/close。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Dict


class SerialSessionError(Exception):
    """串口会话错误。"""


@dataclass
class PortConfig:
    """单个串口配置。"""

    name: str
    path: str
    baudrate: int = 9600
    bytesize: int = 8
    parity: str = "N"
    stopbits: int = 1
    owner: str = ""  # 占用方说明，如 e09


@dataclass
class PortState:
    """运行态快照（给 /api/ports）。"""

    name: str
    path: str
    baudrate: int
    owner: str
    open: bool
    last_error: str = ""
    tx_bytes: int = 0
    rx_bytes: int = 0
    last_tx_at: float = 0.0
    last_rx_at: float = 0.0


class SerialSession:
    """单个串口的独占会话。"""

    def __init__(self, cfg: PortConfig):
        self.cfg = cfg
        self._lock = threading.RLock()
        self._ser = None
        self.last_error = ""
        self.tx_bytes = 0
        self.rx_bytes = 0
        self.last_tx_at = 0.0
        self.last_rx_at = 0.0

    def open(self) -> None:
        with self._lock:
            if self._ser is not None and getattr(self._ser, "is_open", False):
                return
            try:
                import serial  # 延迟导入，便于无串口环境测 API
            except ModuleNotFoundError as exc:
                raise SerialSessionError(
                    "未安装 pyserial（apt: python3-serial / pip3 install pyserial）"
                ) from exc
            try:
                self._ser = serial.Serial(
                    port=self.cfg.path,
                    baudrate=self.cfg.baudrate,
                    bytesize=self.cfg.bytesize,
                    parity=self.cfg.parity,
                    stopbits=self.cfg.stopbits,
                    timeout=0.05,
                    write_timeout=0.2,
                )
                self.last_error = ""
            except Exception as exc:  # noqa: BLE001
                self.last_error = str(exc)
                self._ser = None
                raise SerialSessionError(
                    "打开 %s 失败: %s" % (self.cfg.path, exc)
                ) from exc

    def close(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:  # noqa: BLE001
                    pass
                self._ser = None

    @property
    def is_open(self) -> bool:
        return self._ser is not None and getattr(self._ser, "is_open", False)

    def flush_input(self) -> None:
        with self._lock:
            if not self.is_open:
                raise SerialSessionError("串口未打开: %s" % self.cfg.path)
            try:
                self._ser.reset_input_buffer()
            except Exception as exc:  # noqa: BLE001
                self.last_error = str(exc)
                raise SerialSessionError(str(exc)) from exc

    def write(self, data: bytes) -> None:
        with self._lock:
            if not self.is_open:
                raise SerialSessionError("串口未打开: %s" % self.cfg.path)
            self._ser.write(data)
            self._ser.flush()
            self.tx_bytes += len(data)
            self.last_tx_at = time.time()

    def read_exact(self, size: int, timeout_s: float) -> bytes:
        """在 timeout_s 内尽量读满 size 字节。"""
        with self._lock:
            if not self.is_open:
                raise SerialSessionError("串口未打开: %s" % self.cfg.path)
            deadline = time.monotonic() + max(0.01, timeout_s)
            buf = bytearray()
            while len(buf) < size and time.monotonic() < deadline:
                remain = deadline - time.monotonic()
                self._ser.timeout = min(0.05, max(0.01, remain))
                chunk = self._ser.read(size - len(buf))
                if chunk:
                    buf.extend(chunk)
                    self.rx_bytes += len(chunk)
                    self.last_rx_at = time.time()
                else:
                    time.sleep(0.005)
            return bytes(buf)

    def read_until(self, predicate, timeout_s: float) -> bytes:
        """读到 predicate(buf)->True 或超时；predicate 收到 bytearray。"""
        with self._lock:
            if not self.is_open:
                raise SerialSessionError("串口未打开: %s" % self.cfg.path)
            deadline = time.monotonic() + max(0.01, timeout_s)
            buf = bytearray()
            while time.monotonic() < deadline:
                n = getattr(self._ser, "in_waiting", 0) or 0
                if n:
                    chunk = self._ser.read(n)
                    if chunk:
                        buf.extend(chunk)
                        self.rx_bytes += len(chunk)
                        self.last_rx_at = time.time()
                        if predicate(buf):
                            break
                else:
                    time.sleep(0.005)
            return bytes(buf)

    def transact(
        self,
        request: bytes,
        expect_len: int,
        timeout_s: float = 0.5,
        flush: bool = True,
    ) -> bytes:
        """写请求并读满 expect_len（或超时返回已收字节）。"""
        with self._lock:
            if flush:
                self.flush_input()
            self.write(request)
            return self.read_exact(expect_len, timeout_s)

    def snapshot(self) -> PortState:
        return PortState(
            name=self.cfg.name,
            path=self.cfg.path,
            baudrate=self.cfg.baudrate,
            owner=self.cfg.owner,
            open=self.is_open,
            last_error=self.last_error,
            tx_bytes=self.tx_bytes,
            rx_bytes=self.rx_bytes,
            last_tx_at=self.last_tx_at,
            last_rx_at=self.last_rx_at,
        )


class SerialRegistry:
    """多口注册表：按 name 取会话。"""

    def __init__(self):
        self._ports: Dict[str, SerialSession] = {}
        self._lock = threading.RLock()

    def register(self, cfg: PortConfig, open_now: bool = True) -> SerialSession:
        with self._lock:
            if cfg.name in self._ports:
                old = self._ports[cfg.name]
                old.close()
            sess = SerialSession(cfg)
            self._ports[cfg.name] = sess
            if open_now:
                try:
                    sess.open()
                except SerialSessionError:
                    # 启动时口可能暂不可用；后台轮询会重试
                    pass
            return sess

    def get(self, name: str) -> SerialSession:
        with self._lock:
            if name not in self._ports:
                raise SerialSessionError("未知串口名: %s" % name)
            return self._ports[name]

    def list_states(self):
        with self._lock:
            return [s.snapshot() for s in self._ports.values()]

    def ensure_open(self, name: str) -> SerialSession:
        sess = self.get(name)
        if not sess.is_open:
            sess.open()
        return sess

    def rebind(self, name: str, path: str, baudrate=None) -> SerialSession:
        """热换路径（USB 口序漂移后重新占口）；同路径则只 ensure_open。"""
        with self._lock:
            sess = self.get(name)
            new_path = str(path or "").strip()
            if not new_path:
                raise SerialSessionError("rebind 路径为空: %s" % name)
            same = sess.cfg.path == new_path and (
                baudrate is None or int(baudrate) == int(sess.cfg.baudrate)
            )
            if same and sess.is_open:
                return sess
            sess.close()
            sess.cfg.path = new_path
            if baudrate is not None:
                sess.cfg.baudrate = int(baudrate)
            try:
                sess.open()
            except SerialSessionError:
                pass
            return sess

    def close_all(self) -> None:
        with self._lock:
            for s in self._ports.values():
                s.close()
