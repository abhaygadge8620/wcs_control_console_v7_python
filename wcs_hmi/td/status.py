"""
@file       status.py
@brief      TD diagnostics multicast publisher (module health + review metadata only).

@details    Separate TX socket from the LCU command channel. Sends are non-blocking;
            a failed send is logged (rate-limited) and dropped. This channel never
            carries target coordinates or drive commands: :func:`build_heartbeat` and
            :func:`build_reject_event` are the only payload builders and contain
            neither.
"""

from __future__ import annotations

import json
import logging
import socket
import struct
from datetime import datetime, timezone
from typing import Any, Callable, Dict, Optional

from wcs_hmi.td.models import RateLimitedLogger

log = logging.getLogger("wcs_hmi.td.status")

REJECT_MESSAGE = "Operator Reject the TD"


def iso_utc(epoch_s: Optional[float] = None) -> str:
    dt = datetime.now(timezone.utc) if epoch_s is None else datetime.fromtimestamp(float(epoch_s), timezone.utc)
    return dt.isoformat(timespec="milliseconds").replace("+00:00", "Z")


def build_heartbeat(
    *,
    td_on: bool,
    mode: str,
    state: str,
    receiver_connected: bool,
    active_review: bool,
    drive_busy: bool,
    imu_fresh: bool = False,
    heading_source: str = "",
    position_source: str = "",
    static_fallback_active: bool = False,
    now: Optional[float] = None,
) -> Dict[str, Any]:
    # Health only: no heading value, no coordinates, no drive command.
    return {
        "module": "TD",
        "event": "HEARTBEAT",
        "td_on": bool(td_on),
        "mode": str(mode),
        "state": str(state),
        "receiver_connected": bool(receiver_connected),
        "active_review": bool(active_review),
        "drive_busy": bool(drive_busy),
        "imu_fresh": bool(imu_fresh),
        "heading_source": str(heading_source),
        "position_source": str(position_source),
        "static_fallback_active": bool(static_fallback_active),
        "timestamp": iso_utc(now),
    }


def build_reject_event(target_id: str, now: Optional[float] = None) -> Dict[str, Any]:
    return {
        "module": "TD",
        "event": "TARGET_REJECTED",
        "message": REJECT_MESSAGE,
        "target_id": str(target_id),
        "timestamp": iso_utc(now),
    }


def open_publisher_socket(iface: str, ttl: int, loopback: bool) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("B", max(0, min(255, int(ttl)))))
        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if loopback else 0)
        except OSError:
            pass
        if str(iface or "").strip():
            try:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(str(iface).strip()))
            except OSError:
                pass
        sock.setblocking(False)
        return sock
    except Exception:
        sock.close()
        raise


class DiagnosticPublisher:
    def __init__(
        self,
        group: str,
        port: int,
        *,
        iface: str = "",
        ttl: int = 1,
        loopback: bool = True,
        socket_factory: Callable[[str, int, bool], socket.socket] = open_publisher_socket,
    ) -> None:
        self._dest = (str(group), int(port))
        self._iface = str(iface or "")
        self._ttl = int(ttl)
        self._loopback = bool(loopback)
        self._factory = socket_factory
        self._sock: Optional[socket.socket] = None
        self._rl = RateLimitedLogger(log, interval_s=10.0)
        self.sent_count = 0

    @property
    def destination(self) -> tuple:
        return self._dest

    def start(self) -> bool:
        if self._sock is not None:
            return True
        try:
            self._sock = self._factory(self._iface, self._ttl, self._loopback)
            return True
        except Exception as exc:  # noqa: BLE001
            self._rl.log(logging.ERROR, "open", "TD diagnostics socket open failed: %s", exc)
            self._sock = None
            return False

    def stop(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    @property
    def is_open(self) -> bool:
        return self._sock is not None

    def publish(self, payload: Dict[str, Any]) -> bool:
        if self._sock is None:
            return False
        try:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(data, self._dest)
            self.sent_count += 1
            return True
        except (BlockingIOError, InterruptedError):
            self._rl.log(logging.WARNING, "busy", "TD diagnostics send would block; message dropped")
        except Exception as exc:  # noqa: BLE001
            self._rl.log(logging.WARNING, "send", "TD diagnostics send failed: %s", exc)
        return False
