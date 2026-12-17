import json
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Optional


DEFAULT_PANEL_GROUP_ADDR = "239.255.2.3"
DEFAULT_PANEL_PORT = 50103
DEFAULT_PANEL_STALENESS_MS = 1500


@dataclass(frozen=True)
class PanelElementState:
    id: int
    name: str
    value: int


@dataclass(frozen=True)
class PanelSnapshot:
    connected: bool
    description: str
    last_rx_time_ms: Optional[int]
    inputs_by_id: Dict[int, PanelElementState] = field(default_factory=dict)
    inputs_by_name: Dict[str, PanelElementState] = field(default_factory=dict)


class PanelIoController:
    def __init__(
        self,
        group_addr: str = DEFAULT_PANEL_GROUP_ADDR,
        port: int = DEFAULT_PANEL_PORT,
        iface: str = "",
        staleness_ms: int = DEFAULT_PANEL_STALENESS_MS,
    ):
        self._group_addr = str(group_addr)
        self._port = int(port)
        self._iface = str(iface).strip()
        self._staleness_ms = int(staleness_ms)

        self._stop = threading.Event()
        self._rx_thread = None
        self._rx_sock = None
        self._tx_sock = None
        self._lock = threading.Lock()
        self._seq = 0
        self._last_rx_time_ms: Optional[int] = None
        self._inputs_by_id: Dict[int, PanelElementState] = {}
        self._inputs_by_name: Dict[str, PanelElementState] = {}

    def start(self):
        if self._rx_thread and self._rx_thread.is_alive():
            return
        self._stop.clear()
        self._setup_sockets()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def stop(self):
        self._stop.set()
        if self._rx_thread:
            self._rx_thread.join(timeout=1.0)
        self._rx_thread = None
        for sock in (self._rx_sock, self._tx_sock):
            try:
                if sock is not None:
                    sock.close()
            except Exception:
                pass
        self._rx_sock = None
        self._tx_sock = None

    def snapshot(self) -> PanelSnapshot:
        with self._lock:
            connected, desc = self._connection_state_locked()
            return PanelSnapshot(
                connected=connected,
                description=desc,
                last_rx_time_ms=self._last_rx_time_ms,
                inputs_by_id=dict(self._inputs_by_id),
                inputs_by_name=dict(self._inputs_by_name),
            )

    def pulse_led(self, led_id: int, name: str, duration_ms: int = 200):
        self.set_led(led_id, name, 1)
        threading.Thread(
            target=self._delayed_led_off,
            args=(int(led_id), str(name), max(1, int(duration_ms))),
            daemon=True,
        ).start()

    def set_led(self, led_id: int, name: str, value: int):
        if self._tx_sock is None:
            return
        with self._lock:
            self._seq += 1
            seq = int(self._seq)
        payload = {
            "type": "button_led",
            "channel": "button_led",
            "seq": seq,
            "id": int(led_id),
            "name": str(name),
            "value": 1 if int(value) else 0,
            "direction": "tx",
            "source": "main_display",
        }
        try:
            self._tx_sock.sendto(
                json.dumps(payload, separators=(",", ":")).encode("utf-8"),
                (self._group_addr, self._port),
            )
        except Exception:
            pass

    def _delayed_led_off(self, led_id: int, name: str, duration_ms: int):
        time.sleep(duration_ms / 1000.0)
        self.set_led(led_id, name, 0)

    def _setup_sockets(self):
        if self._rx_sock is None:
            self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except Exception:
                pass
            try:
                self._rx_sock.bind(("", self._port))
            except OSError:
                self._rx_sock.bind((self._group_addr, self._port))
            group = socket.inet_aton(self._group_addr)
            iface = socket.inet_aton(self._iface) if self._iface else struct.pack("=I", socket.INADDR_ANY)
            self._rx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + iface)
            self._rx_sock.settimeout(0.25)

        if self._tx_sock is None:
            self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("b", 1))
            if self._iface:
                try:
                    self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(self._iface))
                except OSError:
                    pass

    def _rx_loop(self):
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

            if str(payload.get("channel") or "").strip() != "button_led":
                continue
            if str(payload.get("type") or "").strip() != "button_led_snapshot":
                continue

            inputs_by_id: Dict[int, PanelElementState] = {}
            inputs_by_name: Dict[str, PanelElementState] = {}
            for section_name in ("buttons", "switches", "knobs"):
                section = payload.get(section_name)
                if not isinstance(section, dict):
                    continue
                for name, item in section.items():
                    if not isinstance(item, dict):
                        continue
                    try:
                        panel_id = int(item.get("id"))
                        value = int(item.get("value") or 0)
                    except Exception:
                        continue
                    state = PanelElementState(id=panel_id, name=str(name), value=value)
                    inputs_by_id[panel_id] = state
                    inputs_by_name[str(name).upper().strip()] = state

            now_ms = int(time.time() * 1000)
            with self._lock:
                self._inputs_by_id = inputs_by_id
                self._inputs_by_name = inputs_by_name
                self._last_rx_time_ms = now_ms

    def _connection_state_locked(self) -> tuple[bool, str]:
        last = self._last_rx_time_ms
        if last is None:
            return False, f"WAITING {self._group_addr}:{self._port}"
        age_ms = int(time.time() * 1000) - int(last)
        if age_ms > self._staleness_ms:
            return False, f"STALE {self._group_addr}:{self._port} age={age_ms}ms"
        return True, f"CONNECTED {self._group_addr}:{self._port} age={age_ms}ms"
