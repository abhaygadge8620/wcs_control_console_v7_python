from __future__ import annotations

import json
import logging
import socket
import struct
import threading
import time
from typing import Any, Dict, Optional

from PyQt6.QtCore import QObject, pyqtSignal

from wcs_hmi.config import TrackerTelemetrySection, TransportSection
from wcs_hmi.wcs_log.event_log import EventLog

log = logging.getLogger("wcs_hmi.tracker_telemetry")


class TrackerTelemetryReceiver(QObject):
    telemetry_received = pyqtSignal(object)  # payload(dict)
    connection_changed = pyqtSignal(bool, str)

    def __init__(
        self,
        cfg: TrackerTelemetrySection,
        transport_cfg: TransportSection,
        event_log: EventLog,
        *,
        payload_type: str = "tracker_telemetry",
        label: str = "TRACKER",
    ) -> None:
        super().__init__()
        self._cfg = cfg
        self._transport_cfg = transport_cfg
        self._event_log = event_log
        self._payload_type = str(payload_type or "tracker_telemetry").strip() or "tracker_telemetry"
        self._label = str(label or "TRACKER").strip().upper() or "TRACKER"
        self._stop = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._rx_sock: Optional[socket.socket] = None
        self._last_rx_time_ms: Optional[int] = None
        self._connected = False
        self._desc = f"{self._label} OFF"

    def start(self) -> None:
        if not bool(self._cfg.enabled):
            self._set_connected(False, f"{self._label} DISABLED")
            return
        self._stop.clear()
        try:
            self._setup_socket()
        except Exception as e:
            self._event_log.error(f"{self._label.title()} telemetry setup failed: {e}")
            self._set_connected(False, f"{self._label} ERROR: {e}")
            return
        self._rx_thread = threading.Thread(target=self._rx_loop, name="tracker-telemetry-rx", daemon=True)
        self._rx_thread.start()
        self._event_log.info(
            f"{self._label.title()} telemetry RX started on {self._cfg.group_addr}:{self._cfg.port}"
        )

    def stop(self) -> None:
        self._stop.set()
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        self._rx_thread = None
        try:
            if self._rx_sock is not None:
                self._rx_sock.close()
        except Exception:
            pass
        self._rx_sock = None

    def reload_config(self, cfg: TrackerTelemetrySection, transport_cfg: TransportSection) -> None:
        previous = (
            bool(self._cfg.enabled),
            str(self._cfg.group_addr),
            int(self._cfg.port),
            str(self._cfg.iface),
            bool(self._cfg.loopback),
            int(self._cfg.staleness_ms),
            str(self._transport_cfg.iface),
        )
        updated = (
            bool(cfg.enabled),
            str(cfg.group_addr),
            int(cfg.port),
            str(cfg.iface),
            bool(cfg.loopback),
            int(cfg.staleness_ms),
            str(transport_cfg.iface),
        )
        self._cfg = cfg
        self._transport_cfg = transport_cfg
        if previous == updated:
            self._refresh_connection()
            return

        was_running = self._rx_thread is not None and self._rx_thread.is_alive()
        self.stop()
        self._last_rx_time_ms = None
        if was_running or bool(self._cfg.enabled):
            self.start()

    def _setup_socket(self) -> None:
        if self._rx_sock is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(self._cfg.loopback) else 0)
        except OSError:
            pass
        try:
            sock.bind((str(self._cfg.group_addr), int(self._cfg.port)))
        except OSError:
            sock.bind(("", int(self._cfg.port)))
        group = socket.inet_aton(str(self._cfg.group_addr))
        iface_str = str(self._cfg.iface).strip() or str(self._transport_cfg.iface).strip()

        def _mreq_for(iface_ip: str) -> bytes:
            if iface_ip:
                return group + socket.inet_aton(iface_ip)
            return group + struct.pack("=I", socket.INADDR_ANY)

        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, _mreq_for(iface_str))
        except OSError:
            if iface_str:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, _mreq_for(""))
            else:
                raise
        sock.settimeout(0.25)
        self._rx_sock = sock

    def _rx_loop(self) -> None:
        assert self._rx_sock is not None
        while not self._stop.is_set():
            try:
                data, _addr = self._rx_sock.recvfrom(65535)
            except socket.timeout:
                self._refresh_connection()
                continue
            except OSError:
                if not self._stop.is_set():
                    log.exception("Tracker telemetry RX failed")
                break

            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                log.debug("Ignoring invalid %s telemetry JSON", self._label.lower(), exc_info=True)
                continue

            if str(payload.get("type") or "").strip() != self._payload_type:
                continue

            self._last_rx_time_ms = int(time.time() * 1000)
            try:
                self.telemetry_received.emit(payload)
            except RuntimeError:
                break
            self._refresh_connection()

    def _refresh_connection(self) -> None:
        last = self._last_rx_time_ms
        if last is None:
            self._set_connected(False, f"{self._label} WAITING {self._cfg.group_addr}:{self._cfg.port}")
            return
        age_ms = int(time.time() * 1000) - int(last)
        if age_ms > int(self._cfg.staleness_ms):
            self._set_connected(
                False,
                f"{self._label} STALE {self._cfg.group_addr}:{self._cfg.port} age={age_ms}ms",
            )
            return
        self._set_connected(
            True,
            f"{self._label} CONNECTED {self._cfg.group_addr}:{self._cfg.port} age={age_ms}ms",
        )

    def _set_connected(self, connected: bool, desc: str) -> None:
        if connected != self._connected or desc != self._desc:
            self._connected = connected
            self._desc = desc
            try:
                self.connection_changed.emit(connected, desc)
            except RuntimeError:
                pass

