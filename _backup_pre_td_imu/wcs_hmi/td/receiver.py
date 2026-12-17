"""
@file       receiver.py
@brief      TD target receiver: UDP unicast or multicast, worker thread, bounded queue.

@details    The worker thread blocks on ``recvfrom`` with a 0.25 s timeout (no busy
            loop), parses packets with :class:`TargetParser` and pushes parsed records
            into a bounded queue (oldest dropped when full). The GUI thread drains the
            queue with :meth:`drain`. Socket setup follows the app's existing receivers
            (SO_REUSEADDR/SO_REUSEPORT, IP_ADD_MEMBERSHIP with optional iface, loopback).
            On a socket error the worker closes the socket and, if ``auto_reconnect``,
            re-opens it after ``reconnect_delay_ms``. No exception escapes the thread.
"""

from __future__ import annotations

import logging
import queue
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from wcs_hmi.td.models import RateLimitedLogger, TargetRecord
from wcs_hmi.td.parser import TargetParser

log = logging.getLogger("wcs_hmi.td.receiver")

DEFAULT_QUEUE_SIZE = 512


@dataclass(frozen=True)
class ReceiverSettings:
    receiver_mode: str
    bind_ip: str
    port: int
    multicast_group: str
    iface: str
    loopback: bool
    max_packet_bytes: int
    auto_reconnect: bool
    reconnect_delay_ms: int
    message_format: str
    schema: str
    elevation_meaning: str
    source_name: str

    @staticmethod
    def from_section(rx) -> "ReceiverSettings":
        return ReceiverSettings(
            receiver_mode=str(rx.receiver_mode).upper(),
            bind_ip=str(rx.bind_ip or "").strip(),
            port=int(rx.port),
            multicast_group=str(rx.multicast_group or "").strip(),
            iface=str(rx.iface or "").strip(),
            loopback=bool(rx.loopback),
            max_packet_bytes=int(rx.max_packet_bytes),
            auto_reconnect=bool(rx.auto_reconnect),
            reconnect_delay_ms=int(rx.reconnect_delay_ms),
            message_format=str(rx.message_format).upper(),
            schema=str(rx.schema).upper(),
            elevation_meaning=str(rx.elevation_meaning).lower(),
            source_name=str(rx.source_name or ""),
        )


def open_receiver_socket(settings: ReceiverSettings) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
        except OSError:
            pass
        if settings.receiver_mode == "MULTICAST":
            try:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if settings.loopback else 0)
            except OSError:
                pass
            # Linux: binding to the group filters other groups; Windows needs INADDR_ANY.
            try:
                sock.bind((settings.multicast_group, int(settings.port)))
            except OSError:
                sock.bind(("", int(settings.port)))
            group = socket.inet_aton(settings.multicast_group)
            iface = socket.inet_aton(settings.iface) if settings.iface else struct.pack("=I", socket.INADDR_ANY)
            try:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + iface)
            except OSError:
                if not settings.iface:
                    raise
                sock.setsockopt(
                    socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + struct.pack("=I", socket.INADDR_ANY)
                )
        else:
            sock.bind((settings.bind_ip or "0.0.0.0", int(settings.port)))
        sock.settimeout(0.25)
        return sock
    except Exception:
        sock.close()
        raise


class TdReceiver:
    """Thread-based receiver. Pure Python (no Qt) so it can be tested headless."""

    def __init__(
        self,
        settings: ReceiverSettings,
        *,
        queue_size: int = DEFAULT_QUEUE_SIZE,
        socket_factory: Callable[[ReceiverSettings], socket.socket] = open_receiver_socket,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._settings = settings
        self._parser = TargetParser(
            message_format=settings.message_format,
            schema=settings.schema,
            elevation_meaning=settings.elevation_meaning,
            default_source=settings.source_name,
            max_packet_bytes=settings.max_packet_bytes,
        )
        self._socket_factory = socket_factory
        self._clock = clock
        self._queue: "queue.Queue[TargetRecord]" = queue.Queue(maxsize=max(1, int(queue_size)))
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock: Optional[socket.socket] = None
        self._sock_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._connected = False
        self._description = "TD RX STOPPED"
        self._last_rx_time: Optional[float] = None
        self.stats = {"packets": 0, "records": 0, "invalid": 0, "queue_dropped": 0, "reconnects": 0}
        self._rl = RateLimitedLogger(log, interval_s=5.0)

    @property
    def settings(self) -> ReceiverSettings:
        return self._settings

    def status(self) -> Tuple[bool, str]:
        with self._state_lock:
            return self._connected, self._description

    def last_rx_time(self) -> Optional[float]:
        with self._state_lock:
            return self._last_rx_time

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        if self.is_running():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="td-receiver", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 1.5) -> None:
        self._stop.set()
        self._close_socket()
        thread = self._thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=timeout_s)
        self._thread = None
        self._set_status(False, "TD RX STOPPED")

    def drain(self, max_items: int = 1000) -> List[TargetRecord]:
        items: List[TargetRecord] = []
        for _ in range(max(1, int(max_items))):
            try:
                items.append(self._queue.get_nowait())
            except queue.Empty:
                break
        return items

    # -- worker -------------------------------------------------------------
    def _set_status(self, connected: bool, desc: str) -> None:
        with self._state_lock:
            self._connected = bool(connected)
            self._description = str(desc)

    def _close_socket(self) -> None:
        with self._sock_lock:
            sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def _endpoint(self) -> str:
        s = self._settings
        host = s.multicast_group if s.receiver_mode == "MULTICAST" else (s.bind_ip or "0.0.0.0")
        return f"{s.receiver_mode} {host}:{s.port}"

    def _run(self) -> None:
        delay_s = max(0.1, self._settings.reconnect_delay_ms / 1000.0)
        first = True
        while not self._stop.is_set():
            try:
                sock = self._socket_factory(self._settings)
            except Exception as exc:  # noqa: BLE001 - worker must never die silently
                self._set_status(False, f"TD RX ERROR {self._endpoint()}: {exc}")
                self._rl.log(logging.ERROR, "open", "TD receiver open failed on %s: %s", self._endpoint(), exc)
                if not self._settings.auto_reconnect:
                    return
                self._stop.wait(delay_s)
                continue
            with self._sock_lock:
                if self._stop.is_set():
                    sock.close()
                    return
                self._sock = sock
            if not first:
                self.stats["reconnects"] += 1
            first = False
            self._set_status(True, f"TD RX LISTENING {self._endpoint()}")
            log.info("TD receiver listening on %s", self._endpoint())
            error = self._receive_loop(sock)
            self._close_socket()
            if self._stop.is_set():
                break
            self._set_status(False, f"TD RX LOST {self._endpoint()}: {error}")
            self._rl.log(logging.WARNING, "lost", "TD receiver socket error on %s: %s", self._endpoint(), error)
            if not self._settings.auto_reconnect:
                return
            self._stop.wait(delay_s)

    def _receive_loop(self, sock: socket.socket) -> str:
        bufsize = int(self._settings.max_packet_bytes) + 1  # +1 detects oversize datagrams
        while not self._stop.is_set():
            try:
                data, addr = sock.recvfrom(bufsize)
            except socket.timeout:
                continue
            except OSError as exc:
                if self._stop.is_set():
                    return "stopped"
                # Windows reports oversize datagrams as WSAEMSGSIZE (10040).
                if getattr(exc, "winerror", None) == 10040:
                    self.stats["invalid"] += 1
                    self._rl.log(logging.WARNING, "drop:size", "TD packet dropped: larger than %d bytes", bufsize - 1)
                    continue
                return str(exc)
            except Exception as exc:  # noqa: BLE001
                return str(exc)
            try:
                self._handle_packet(data, addr)
            except Exception as exc:  # noqa: BLE001 - malformed input must never kill the thread
                self.stats["invalid"] += 1
                self._rl.log(logging.WARNING, "drop:internal", "TD packet dropped (internal error): %s", exc)
        return "stopped"

    def _handle_packet(self, data: bytes, addr) -> None:
        now = self._clock()
        self.stats["packets"] += 1
        with self._state_lock:
            self._last_rx_time = now
        records, errors = self._parser.parse(data, now)
        for reason in errors:
            self.stats["invalid"] += 1
            self._rl.log(logging.WARNING, f"drop:{reason[:40]}", "TD packet/record dropped from %s: %s", addr, reason)
        for record in records:
            self.stats["records"] += 1
            try:
                self._queue.put_nowait(record)
            except queue.Full:
                try:
                    self._queue.get_nowait()
                except queue.Empty:
                    pass
                self.stats["queue_dropped"] += 1
                self._rl.log(logging.WARNING, "drop:queue", "TD receive queue full: oldest record dropped")
                try:
                    self._queue.put_nowait(record)
                except queue.Full:
                    pass
