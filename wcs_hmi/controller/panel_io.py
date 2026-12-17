from __future__ import annotations

import json
import logging
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Optional

from PyQt6.QtCore import QObject, pyqtSignal

from wcs_hmi.config import PanelIoSection
from wcs_hmi.wcs_log.event_log import EventLog

log = logging.getLogger("wcs_hmi.panel_io")


@dataclass(frozen=True)
class PanelElementState:
    id: int
    name: str
    value: int
    section: str = "buttons"


@dataclass(frozen=True)
class PanelSnapshot:
    connected: bool
    description: str
    last_rx_time_ms: Optional[int]
    inputs_by_id: Dict[int, PanelElementState] = field(default_factory=dict)
    inputs_by_name: Dict[str, PanelElementState] = field(default_factory=dict)


class PanelIoController(QObject):
    connection_changed = pyqtSignal(bool, str)
    state_changed = pyqtSignal()

    def __init__(self, cfg: PanelIoSection, event_log: EventLog) -> None:
        super().__init__()
        self._cfg = cfg
        self._event_log = event_log
        self._stop = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._rx_sock: Optional[socket.socket] = None
        self._tx_sock: Optional[socket.socket] = None
        self._lock = threading.Lock()
        self._seq = 0
        self._last_rx_time_ms: Optional[int] = None
        self._inputs_by_id: Dict[int, PanelElementState] = {}
        self._inputs_by_name: Dict[str, PanelElementState] = {}
        self._last_led_values: Dict[int, int] = {}
        self._connected = False
        self._desc = "PANEL OFF"

    def start(self) -> None:
        if not bool(self._cfg.enabled):
            self._set_connected(False, "PANEL DISABLED")
            return
        self._stop.clear()
        try:
            self._setup_sockets()
        except Exception as e:
            self._event_log.error(f"Panel I/O setup failed: {e}")
            self._set_connected(False, f"PANEL ERROR: {e}")
            return
        self._rx_thread = threading.Thread(target=self._rx_loop, name="panel-io-rx", daemon=True)
        self._rx_thread.start()
        self._event_log.info(f"Panel I/O RX started on {self._cfg.group_addr}:{self._cfg.port}")

    def stop(self) -> None:
        self._stop.set()
        if self._rx_thread and self._rx_thread.is_alive():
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

    def reload_config(self, cfg: PanelIoSection) -> None:
        previous = (
            bool(self._cfg.enabled),
            str(self._cfg.group_addr),
            int(self._cfg.port),
            str(self._cfg.iface),
            bool(self._cfg.loopback),
            int(self._cfg.staleness_ms),
        )
        updated = (
            bool(cfg.enabled),
            str(cfg.group_addr),
            int(cfg.port),
            str(cfg.iface),
            bool(cfg.loopback),
            int(cfg.staleness_ms),
        )
        self._cfg = cfg
        if previous == updated:
            self._refresh_connection_state()
            return

        was_running = self._rx_thread is not None and self._rx_thread.is_alive()
        self.stop()
        with self._lock:
            self._last_rx_time_ms = None
        if was_running or bool(self._cfg.enabled):
            self.start()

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

    def sync_leds(self, led_values: Dict[int, tuple[str, int]], *, force_ids: set[int] | None = None) -> None:
        force_ids = set(force_ids or set())
        for led_id, item in sorted(led_values.items()):
            name, value = item
            desired = 1 if int(value) else 0
            with self._lock:
                prev = self._last_led_values.get(int(led_id))
                if prev == desired and int(led_id) not in force_ids:
                    continue
                self._last_led_values[int(led_id)] = desired
                self._seq += 1
                seq = int(self._seq)
            self._send_led(int(led_id), str(name), desired, seq)

    def publish_input_state(self, panel_id: int, name: str, value: int, *, section: str = "buttons") -> None:
        normalized_name = str(name or "").upper().strip()
        normalized_section = str(section or "buttons").strip().lower()
        state = PanelElementState(
            id=int(panel_id),
            name=str(name),
            value=1 if int(value) else 0,
            section=normalized_section,
        )
        with self._lock:
            inputs_by_id = dict(self._inputs_by_id)
            inputs_by_name = dict(self._inputs_by_name)
            inputs_by_id[int(panel_id)] = state
            inputs_by_name[normalized_name] = state
            self._inputs_by_id = inputs_by_id
            self._inputs_by_name = inputs_by_name
            self._last_rx_time_ms = int(time.time() * 1000)
            self._seq += 1
            seq = int(self._seq)
            connected, desc = self._connection_state_locked()
            payload = self._build_snapshot_payload_locked(seq)
        self._set_connected(connected, desc)
        self.state_changed.emit()
        self._send_snapshot(payload)

    def _setup_sockets(self) -> None:
        if self._rx_sock is None:
            self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                try:
                    self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
            try:
                self._rx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(self._cfg.loopback) else 0)
            except OSError:
                pass
            try:
                self._rx_sock.bind((str(self._cfg.group_addr), int(self._cfg.port)))
            except OSError:
                self._rx_sock.bind(("", int(self._cfg.port)))
            group = socket.inet_aton(str(self._cfg.group_addr))
            iface = socket.inet_aton(str(self._cfg.iface)) if str(self._cfg.iface).strip() else struct.pack("=I", socket.INADDR_ANY)
            self._rx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + iface)
            self._rx_sock.settimeout(0.25)

        if self._tx_sock is None:
            self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            ttl = struct.pack("b", 1)
            self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, ttl)
            try:
                self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(self._cfg.loopback) else 0)
            except OSError:
                pass
            iface_ip = str(self._cfg.iface).strip()
            if iface_ip:
                try:
                    self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface_ip))
                except OSError:
                    pass

    def _rx_loop(self) -> None:
        assert self._rx_sock is not None
        while not self._stop.is_set():
            try:
                data, _addr = self._rx_sock.recvfrom(65535)
            except socket.timeout:
                self._refresh_connection_state()
                continue
            except OSError:
                if not self._stop.is_set():
                    log.exception("Panel I/O RX failed")
                break

            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                log.debug("Ignoring invalid panel JSON", exc_info=True)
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
                    state = PanelElementState(id=panel_id, name=str(name), value=value, section=section_name)
                    inputs_by_id[panel_id] = state
                    inputs_by_name[str(name).upper().strip()] = state

            now_ms = int(time.time() * 1000)
            with self._lock:
                self._inputs_by_id = inputs_by_id
                self._inputs_by_name = inputs_by_name
                self._last_rx_time_ms = now_ms
                connected, desc = self._connection_state_locked()
            self._set_connected(connected, desc)
            self.state_changed.emit()

    def _refresh_connection_state(self) -> None:
        with self._lock:
            connected, desc = self._connection_state_locked()
        self._set_connected(connected, desc)

    def _connection_state_locked(self) -> tuple[bool, str]:
        last = self._last_rx_time_ms
        if last is None:
            return False, f"WAITING {self._cfg.group_addr}:{self._cfg.port}"
        age_ms = int(time.time() * 1000) - int(last)
        if age_ms > int(self._cfg.staleness_ms):
            return False, f"STALE {self._cfg.group_addr}:{self._cfg.port} age={age_ms}ms"
        return True, f"CONNECTED {self._cfg.group_addr}:{self._cfg.port} age={age_ms}ms"

    def _set_connected(self, connected: bool, desc: str) -> None:
        prev_connected = self._connected
        prev_desc = self._desc
        if connected != prev_connected or desc != prev_desc:
            if connected != prev_connected:
                with self._lock:
                    # Force the next sync_leds() call to re-send the full LED state
                    # after a panel link transition.
                    self._last_led_values.clear()
            self._connected = connected
            self._desc = desc
            self.connection_changed.emit(connected, desc)
            if connected != prev_connected or not connected:
                log.info(f"Panel I/O status: connected={connected} desc={desc}")

    def _send_led(self, led_id: int, name: str, value: int, seq: int) -> None:
        if self._tx_sock is None:
            return
        payload = {
            "type": "button_led",
            "channel": "button_led",
            "seq": int(seq),
            "id": int(led_id),
            "name": str(name),
            "value": int(value),
            "direction": "tx",
            "source": "wcs_hmi",
        }
        try:
            self._tx_sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), (self._cfg.group_addr, int(self._cfg.port)))
        except Exception as e:
            self._event_log.warn(f"Panel LED TX failed id={led_id} name={name}: {e}")

    def _build_snapshot_payload_locked(self, seq: int) -> dict:
        buttons: Dict[str, dict] = {}
        switches: Dict[str, dict] = {}
        knobs: Dict[str, dict] = {}
        sections = {
            "buttons": buttons,
            "switches": switches,
            "knobs": knobs,
        }
        for state in self._inputs_by_id.values():
            section_name = str(getattr(state, "section", "buttons") or "buttons").strip().lower()
            target = sections.get(section_name, buttons)
            target[str(state.name)] = {
                "id": int(state.id),
                "value": int(state.value),
            }
        return {
            "type": "button_led_snapshot",
            "channel": "button_led",
            "seq": int(seq),
            "direction": "tx",
            "source": "wcs_hmi",
            "buttons": buttons,
            "switches": switches,
            "knobs": knobs,
        }

    def _send_snapshot(self, payload: dict) -> None:
        if self._tx_sock is None:
            return
        try:
            self._tx_sock.sendto(
                json.dumps(payload, separators=(",", ":")).encode("utf-8"),
                (self._cfg.group_addr, int(self._cfg.port)),
            )
        except Exception as e:
            self._event_log.warn(f"Panel snapshot TX failed: {e}")
