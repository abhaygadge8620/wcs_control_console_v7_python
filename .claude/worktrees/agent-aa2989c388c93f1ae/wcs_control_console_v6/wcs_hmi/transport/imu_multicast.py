from __future__ import annotations

import json
import logging
import socket
import struct
import threading
import time
from typing import Any, Optional

from PyQt6.QtCore import QObject, pyqtSignal

from wcs_hmi.config import ImuTelemetrySection, TransportSection
from wcs_hmi.wcs_log.event_log import EventLog

log = logging.getLogger("wcs_hmi.imu_multicast")

_UMC_MAGIC = 0x554D4331
_UMC_VERSION = 1
_HDR_LEN = 26


class ImuMulticastReceiver(QObject):
    telemetry_received = pyqtSignal(str, object)  # topic, payload(dict)
    connection_changed = pyqtSignal(bool, str)

    def __init__(self, cfg: ImuTelemetrySection, transport_cfg: TransportSection, event_log: EventLog) -> None:
        super().__init__()
        self._cfg = cfg
        self._transport_cfg = transport_cfg
        self._event_log = event_log
        self._stop = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._rx_sock: Optional[socket.socket] = None
        self._last_rx_time_ms: Optional[int] = None
        self._connected = False
        self._desc = "IMU OFF"
        self._last_seq_by_topic: dict[str, int] = {}

    def start(self) -> None:
        if not bool(self._cfg.enabled):
            self._set_connected(False, "IMU DISABLED")
            return
        self._stop.clear()
        try:
            self._setup_socket()
        except Exception as e:
            self._event_log.error(f"IMU telemetry setup failed: {e}")
            self._set_connected(False, f"IMU ERROR: {e}")
            return
        self._rx_thread = threading.Thread(target=self._rx_loop, name="imu-multicast-rx", daemon=True)
        self._rx_thread.start()
        self._event_log.info(f"IMU telemetry RX started on {self._cfg.group_addr}:{self._cfg.port}")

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

    def reload_config(self, cfg: ImuTelemetrySection, transport_cfg: TransportSection) -> None:
        previous = (
            bool(self._cfg.enabled),
            str(self._cfg.group_addr),
            int(self._cfg.port),
            str(self._cfg.iface),
            bool(self._cfg.loopback),
            int(self._cfg.staleness_ms),
            str(self._cfg.root_topic),
            str(self._transport_cfg.iface),
        )
        updated = (
            bool(cfg.enabled),
            str(cfg.group_addr),
            int(cfg.port),
            str(cfg.iface),
            bool(cfg.loopback),
            int(cfg.staleness_ms),
            str(cfg.root_topic),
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
        self._last_seq_by_topic.clear()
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
            sock.bind(("", int(self._cfg.port)))
        except OSError:
            sock.bind((str(self._cfg.group_addr), int(self._cfg.port)))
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
        prefix = (self._cfg.root_topic or "IMU").strip().rstrip("/") + "/"
        while not self._stop.is_set():
            try:
                data, _addr = self._rx_sock.recvfrom(65535)
            except socket.timeout:
                self._refresh_connection()
                continue
            except OSError:
                if not self._stop.is_set():
                    log.exception("IMU multicast RX failed")
                break

            parsed = self._parse_umc_packet(data)
            if parsed is None:
                continue
            topic, payload, packet_ms, seq = parsed
            if not topic.startswith(prefix):
                continue
            age_ms = max(0, int(time.time() * 1000) - int(packet_ms))
            if age_ms > int(self._cfg.staleness_ms):
                continue
            last_seq = self._last_seq_by_topic.get(topic)
            if last_seq is not None and seq <= last_seq:
                continue
            self._last_seq_by_topic[topic] = seq
            self._last_rx_time_ms = int(time.time() * 1000)
            self.telemetry_received.emit(topic, payload)
            self._refresh_connection()

    def _parse_umc_packet(self, data: bytes) -> tuple[str, Any, int, int] | None:
        if len(data) < _HDR_LEN:
            return None
        try:
            magic, version, _flags, header_len, topic_len, payload_len, unix_ms, seq = struct.unpack(
                "!IBBHHIQI", data[:_HDR_LEN]
            )
        except struct.error:
            return None
        if magic != _UMC_MAGIC or version != _UMC_VERSION:
            return None
        if header_len != (_HDR_LEN + topic_len):
            return None
        if len(data) < (header_len + payload_len):
            return None
        try:
            topic = data[_HDR_LEN:header_len].decode("utf-8")
            payload_raw = data[header_len:header_len + payload_len]
            payload = json.loads(payload_raw.decode("utf-8"))
        except Exception:
            return None
        return topic, payload, int(unix_ms), int(seq)

    def _refresh_connection(self) -> None:
        last = self._last_rx_time_ms
        if last is None:
            self._set_connected(False, f"WAITING {self._cfg.group_addr}:{self._cfg.port}")
            return
        age_ms = int(time.time() * 1000) - int(last)
        if age_ms > int(self._cfg.staleness_ms):
            self._set_connected(False, f"STALE {self._cfg.group_addr}:{self._cfg.port} age={age_ms}ms")
            return
        self._set_connected(True, f"CONNECTED {self._cfg.group_addr}:{self._cfg.port} age={age_ms}ms")

    def _set_connected(self, connected: bool, desc: str) -> None:
        if connected != self._connected or desc != self._desc:
            self._connected = connected
            self._desc = desc
            self.connection_changed.emit(connected, desc)
