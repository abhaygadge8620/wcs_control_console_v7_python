from __future__ import annotations

import json
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Dict, Optional


DEFAULT_JOYSTICK_GROUP_ADDR = "239.255.2.2"
DEFAULT_JOYSTICK_PORT = 50101
DEFAULT_JOYSTICK_STALENESS_MS = 1500


@dataclass(frozen=True)
class JoystickDropSnapshot:
    connected: bool
    description: str
    last_rx_time_ms: Optional[int]
    buttons: Dict[int, int]


class JoystickDropListener:
    def __init__(
        self,
        *,
        enabled: bool = True,
        group_addr: str = DEFAULT_JOYSTICK_GROUP_ADDR,
        port: int = DEFAULT_JOYSTICK_PORT,
        iface: str = "",
        staleness_ms: int = DEFAULT_JOYSTICK_STALENESS_MS,
    ) -> None:
        self._enabled = bool(enabled)
        self._group_addr = str(group_addr)
        self._port = int(port)
        self._iface = str(iface).strip()
        self._staleness_ms = int(staleness_ms)

        self._stop = threading.Event()
        self._rx_thread = None
        self._rx_sock = None
        self._lock = threading.Lock()
        self._last_rx_time_ms: Optional[int] = None
        self._buttons: Dict[int, int] = {}

    def start(self) -> None:
        if not self._enabled:
            return
        if self._rx_thread and self._rx_thread.is_alive():
            return
        self._stop.clear()
        self._setup_socket()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._rx_thread:
            self._rx_thread.join(timeout=1.0)
        self._rx_thread = None
        try:
            if self._rx_sock is not None:
                self._rx_sock.close()
        except Exception:
            pass
        self._rx_sock = None

    def snapshot(self) -> JoystickDropSnapshot:
        with self._lock:
            connected, desc = self._connection_state_locked()
            return JoystickDropSnapshot(
                connected=connected,
                description=desc,
                last_rx_time_ms=self._last_rx_time_ms,
                buttons=dict(self._buttons),
            )

    def _setup_socket(self) -> None:
        if self._rx_sock is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except Exception:
            pass
        try:
            sock.bind(("", self._port))
        except OSError:
            sock.bind((self._group_addr, self._port))
        group = socket.inet_aton(self._group_addr)
        iface = socket.inet_aton(self._iface) if self._iface else struct.pack("=I", socket.INADDR_ANY)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + iface)
        sock.settimeout(0.25)
        self._rx_sock = sock

    def _rx_loop(self) -> None:
        assert self._rx_sock is not None
        while not self._stop.is_set():
            try:
                data, _addr = self._rx_sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                if not self._stop.is_set():
                    time.sleep(0.05)
                continue

            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                continue

            buttons = self._extract_buttons(payload)
            if buttons is None:
                continue

            now_ms = int(time.time() * 1000)
            with self._lock:
                self._buttons = buttons
                self._last_rx_time_ms = now_ms

    def _extract_buttons(self, payload: dict) -> Optional[Dict[int, int]]:
        if not isinstance(payload, dict):
            return None
        buttons_obj = payload.get("buttons")
        if not isinstance(buttons_obj, dict):
            return None
        buttons: Dict[int, int] = {}
        for key, value in buttons_obj.items():
            index = self._button_key_to_index(key)
            if index is None:
                continue
            try:
                buttons[index] = 1 if int(value) else 0
            except Exception:
                continue
        return buttons

    @staticmethod
    def _button_key_to_index(key: object) -> Optional[int]:
        text = str(key or "").strip().lower()
        if not text.startswith("button_"):
            return None
        try:
            return int(text.split("_", 1)[1])
        except Exception:
            return None

    def _connection_state_locked(self) -> tuple[bool, str]:
        last = self._last_rx_time_ms
        if last is None:
            return False, f"WAITING {self._group_addr}:{self._port}"
        age_ms = int(time.time() * 1000) - int(last)
        if age_ms > self._staleness_ms:
            return False, f"STALE {self._group_addr}:{self._port} age={age_ms}ms"
        return True, f"CONNECTED {self._group_addr}:{self._port} age={age_ms}ms"
