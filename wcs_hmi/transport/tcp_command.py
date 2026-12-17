from __future__ import annotations

import json
import logging
import heapq
import socket
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from wcs_hmi.config import AppConfig
from wcs_hmi.wcs_log.event_log import EventLog

log = logging.getLogger("wcs_hmi.transport")


@dataclass(frozen=True)
class TxStats:
    last_queue_delay_ms: Optional[float]
    track_queue_delay_ms: Optional[float]
    track_queue_delay_med_ms: Optional[float]


def _norm_axis(v: Any) -> str:
    s = str(v or "").strip().upper()
    if s in ("PAN", "TILT", "BOTH"):
        return s
    return ""


def _priority_kind(payload: Dict[str, Any]) -> str:
    meta = payload.get("meta")
    if isinstance(meta, dict):
        k = str(meta.get("pri_kind") or "").strip().upper()
        if k:
            return k
    name = str(payload.get("name") or "").strip()
    if name == "EStop":
        return "ESTOP"
    if name == "Halt":
        return "HALT"
    if name == "DisableDrive":
        return "DISABLE"
    if name == "ResetDrive":
        return "RESET"
    if name == "MoveToPositionDeg":
        return "MOVE"
    if name in ("PanLock", "PanUnlock", "TiltLock", "TiltUnlock"):
        return "LOCK"
    if name in ("JogFwd", "JogRev"):
        return "JOG"
    return "OTHER"


def _priority_rank(kind: str) -> int:
    # Lower is higher priority (user-defined order).
    k = (kind or "").strip().upper()
    if k == "ESTOP":
        return 0
    if k == "HALT":
        return 1
    if k == "RESET":
        return 2
    if k == "DISABLE":
        return 3

    if _is_motion_kind(k):
        return 10
    if k in ("LOCK", "UNLOCK"):
        return 11

    return 50


def _coalesce_key(payload: Dict[str, Any], kind: str) -> Optional[Tuple[str, str]]:
    # Coalesce "latest wins" commands to avoid latency from stale queued motion.
    # Discrete step commands are intentionally not coalesced.
    k = (kind or "").strip().upper()
    if k in (
        "JOG",
        "JOG_PLUS",
        "JOG_MINUS",
        "MOVE",
        "HOME",
        "TRACK",
        "POS_JOG",
        "LOCK",
        "UNLOCK",
        "HALT",
        "DISABLE",
        "RESET",
    ):
        meta = payload.get("meta")
        if isinstance(meta, dict) and meta.get("axis") is not None:
            axis = _norm_axis(meta.get("axis"))
        else:
            body = payload.get("body")
            axis = _norm_axis(body.get("axis")) if isinstance(body, dict) else ""
        return (k, axis)
    return None


def _is_motion_kind(kind: str) -> bool:
    k = (kind or "").strip().upper()
    return k in ("MOVE", "HOME", "TRACK", "POS_JOG", "JOG", "JOG_PLUS", "JOG_MINUS")


def _axes_overlap(a: str, b: str) -> bool:
    ax_a = _norm_axis(a)
    ax_b = _norm_axis(b)
    if not ax_a or not ax_b:
        return True
    if ax_a == "BOTH" or ax_b == "BOTH":
        return True
    return ax_a == ax_b


class TcpCommandClient:
    def __init__(self, cfg: AppConfig, event_log: EventLog) -> None:
        self._cfg = cfg
        self._event_log = event_log

        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock: Optional[socket.socket] = None

        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._heap: list[tuple[int, int, int, Dict[str, Any]]] = []  # (pri, order_key, token, payload)
        self._seq: int = 0
        self._token: int = 0
        self._cancelled: set[int] = set()
        self._latest_by_key: dict[Tuple[str, str], int] = {}
        self._latest_motion_payloads: dict[str, Dict[str, Any]] = {}
        self._last_queue_delay_ms: Optional[float] = None
        self._last_track_queue_delay_ms: Optional[float] = None
        self._track_queue_delays_ms: deque[float] = deque(maxlen=32)

    def tx_stats(self) -> TxStats:
        with self._lock:
            track_med = None
            if self._track_queue_delays_ms:
                samples = sorted(self._track_queue_delays_ms)
                track_med = float(samples[len(samples) // 2])
            return TxStats(
                last_queue_delay_ms=self._last_queue_delay_ms,
                track_queue_delay_ms=self._last_track_queue_delay_ms,
                track_queue_delay_med_ms=track_med,
            )

    def start(self) -> None:
        if not self._cfg.command_tcp.enabled:
            return
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="tcp-command-tx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self._close_sock()

    def flush_pending_motion(self, axis: str) -> None:
        """Cancel any queued motion commands (MOVE/HOME/JOG) for the given axis.

        This is used by joystick control: when the stick returns to deadband/zero,
        we want the final HOLD command to take effect immediately without being
        delayed behind stale queued motion targets.
        """
        ax = _norm_axis(axis)
        if ax not in ("PAN", "TILT", "BOTH"):
            return

        with self._cv:
            # Cancel any queued payloads that resolve to motion kinds for this axis.
            cancelled: set[int] = set()
            kept: list[tuple[int, int, int, Dict[str, Any]]] = []
            for pri, seq, token, payload in self._heap:
                try:
                    kind = _priority_kind(payload)
                    if _is_motion_kind(kind):
                        ck = _coalesce_key(payload, kind)
                        if ck is not None and ck[1] == ax:
                            cancelled.add(token)
                            continue
                except Exception:
                    pass
                kept.append((pri, seq, token, payload))

            if cancelled:
                self._cancelled |= cancelled
                self._heap = kept
                heapq.heapify(self._heap)
                # Remove motion coalesce entries for this axis.
                self._latest_by_key = {
                    k: t for k, t in self._latest_by_key.items() if not (_is_motion_kind(k[0]) and k[1] == ax)
                }
            self._drop_motion_mailbox_axis(ax)
            self._cv.notify()

    def send(self, payload: Dict[str, Any]) -> None:
        if not self._cfg.command_tcp.enabled:
            self._event_log.warn("Command TX disabled (set [command_tcp].enabled=true)")
            return
        if not (self._thread and self._thread.is_alive()):
            self.start()
        meta = payload.get("meta")
        if not isinstance(meta, dict):
            meta = {}
            payload["meta"] = meta
        meta["_enqueue_monotonic_us"] = int(time.monotonic_ns() // 1000)

        kind = _priority_kind(payload)
        pri = _priority_rank(kind)

        self._enqueue(payload, pri, kind)

    def _enqueue(self, payload: Dict[str, Any], pri: int, kind: str) -> None:
        # Priority rules:
        # - ESTOP flushes everything and goes first
        # - HALT/RESET/DISABLE cancel any lower-priority backlog to avoid "late motion after stop"
        # - Motion commands never build a WCS-side queue; newest motion replaces older queued motion.
        coalesce = _coalesce_key(payload, kind)

        with self._cv:
            if pri == 0:  # ESTOP
                self._heap.clear()
                self._cancelled.clear()
                self._latest_by_key.clear()
                self._latest_motion_payloads.clear()

            if pri in (1, 2, 3):  # HALT, RESET, DISABLE
                # Cancel anything lower priority than this command.
                self._cancelled |= {token for (p, _seq, token, _pl) in self._heap if p > pri}
                self._heap = [(p, s, t, pl) for (p, s, t, pl) in self._heap if p <= pri]
                heapq.heapify(self._heap)
                # Clean coalesce map from cancelled tokens.
                self._latest_by_key = {k: t for k, t in self._latest_by_key.items() if t not in self._cancelled}
                # Stop any unsent latest-wins motion from going out after stop/reset/disable.
                self._latest_motion_payloads.clear()

            if _is_motion_kind(kind):
                new_axis = coalesce[1] if coalesce is not None else ""
                motion_tokens = {
                    token
                    for (_p, _seq, token, queued_payload) in self._heap
                    if _is_motion_kind(_priority_kind(queued_payload))
                    and _axes_overlap(
                        new_axis,
                        (_coalesce_key(queued_payload, _priority_kind(queued_payload)) or ("", ""))[1],
                    )
                }
                if motion_tokens:
                    self._cancelled |= motion_tokens
                    self._heap = [
                        (p, s, t, pl) for (p, s, t, pl) in self._heap if t not in motion_tokens
                    ]
                    heapq.heapify(self._heap)
                    self._latest_by_key = {
                        k: t for k, t in self._latest_by_key.items() if t not in motion_tokens
                    }
                self._store_latest_motion_payload(new_axis, payload)
                self._cv.notify()
                return

            if coalesce is not None:
                prev = self._latest_by_key.get(coalesce)
                if prev is not None:
                    self._cancelled.add(prev)
                self._latest_by_key[coalesce] = self._token + 1

            self._seq += 1
            self._token += 1
            token = self._token
            # For equal-priority motion items, prefer the newest command first so
            # joystick follow-up behaves like "latest target wins" instead of
            # letting an older incremental target go out ahead of the latest one.
            order_key = -self._seq if _is_motion_kind(kind) else self._seq
            heapq.heappush(self._heap, (pri, order_key, token, payload))

            # Prevent unbounded growth if something spams send().
            if len(self._heap) > 128:
                # Drop lowest-priority backlog first (keep highest priority items).
                self._heap.sort(key=lambda x: (x[0], x[1]))
                drop = self._heap[96:]
                self._heap = self._heap[:96]
                heapq.heapify(self._heap)
                self._cancelled |= {t for (_p, _s, t, _pl) in drop}
                self._latest_by_key = {k: t for k, t in self._latest_by_key.items() if t not in self._cancelled}
                self._event_log.warn("Command TX backlog trimmed; dropping low-priority queued commands")

            self._cv.notify()

    def _drop_motion_mailbox_axis(self, axis: str) -> None:
        ax = _norm_axis(axis)
        if not ax:
            self._latest_motion_payloads.clear()
            return
        self._latest_motion_payloads = {
            queued_axis: queued_payload
            for queued_axis, queued_payload in self._latest_motion_payloads.items()
            if not _axes_overlap(ax, queued_axis)
        }

    def _store_latest_motion_payload(self, axis: str, payload: Dict[str, Any]) -> None:
        ax = _norm_axis(axis)
        if not ax:
            ax = (_coalesce_key(payload, _priority_kind(payload)) or ("", "BOTH"))[1] or "BOTH"
        self._drop_motion_mailbox_axis(ax)
        self._latest_motion_payloads[ax] = payload

    def _close_sock(self) -> None:
        try:
            if self._sock:
                self._sock.close()
        except Exception:
            pass
        self._sock = None

    def _connect(self) -> bool:
        dest = (self._cfg.command_tcp.lcu_ip, int(self._cfg.command_tcp.lcu_port))
        timeout_s = max(0.2, float(self._cfg.command_tcp.connect_timeout_ms) / 1000.0)

        def fresh_sock() -> socket.socket:
            s2 = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s2.settimeout(timeout_s)
            return s2

        s = fresh_sock()
        try:
            if self._cfg.command_tcp.bind_ip:
                try:
                    s.bind((self._cfg.command_tcp.bind_ip, 0))
                except OSError as e:
                    self._event_log.warn(f"Command TCP bind_ip={self._cfg.command_tcp.bind_ip} failed: {e}; retrying without bind_ip")
                    try:
                        s.close()
                    except Exception:
                        pass
                    s = fresh_sock()
            s.connect(dest)
            # Keep a bounded send timeout so TX can't hang forever on a half-dead link.
            s.settimeout(0.5)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            except OSError:
                pass
            try:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
        except Exception as e:
            try:
                s.close()
            except Exception:
                pass
            self._event_log.warn(f"Command TCP connect failed to {dest[0]}:{dest[1]}: {e}")
            return False

        self._sock = s
        self._event_log.info(f"Command TCP connected to {dest[0]}:{dest[1]}")
        return True

    def _encode_frame(self, payload: Dict[str, Any]) -> bytes:
        raw = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        return struct.pack(">I", len(raw) & 0xFFFFFFFF) + raw

    def _sendall(self, data: bytes) -> None:
        if not self._sock:
            raise OSError("not connected")
        view = memoryview(data)
        while view:
            sent = self._sock.send(view)
            if sent <= 0:
                raise OSError("send failed")
            view = view[sent:]

    def _next_payload(self, timeout_s: float) -> Optional[Dict[str, Any]]:
        deadline = time.time() + max(0.0, float(timeout_s))
        with self._cv:
            while not self._stop.is_set():
                while self._heap:
                    pri, seq, token, payload = heapq.heappop(self._heap)
                    if token in self._cancelled:
                        continue
                    kind = _priority_kind(payload)
                    ck = _coalesce_key(payload, kind)
                    if ck is not None:
                        latest = self._latest_by_key.get(ck)
                        if latest is not None and latest != token:
                            continue
                    return payload

                if self._latest_motion_payloads:
                    # Motion commands are true latest-wins mailboxes, not a queue.
                    # If multiple axes are pending, emit one deterministically and
                    # keep the other for the next cycle.
                    for axis_name in ("PAN", "TILT", "BOTH"):
                        payload = self._latest_motion_payloads.pop(axis_name, None)
                        if payload is not None:
                            return payload
                    _, payload = self._latest_motion_payloads.popitem()
                    return payload

                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                self._cv.wait(timeout=remaining)
        return None

    def _loop(self) -> None:
        while not self._stop.is_set():
            if self._sock is None:
                if not self._connect():
                    time.sleep(max(0.05, float(self._cfg.command_tcp.reconnect_delay_ms) / 1000.0))
                    continue

            try:
                payload = self._next_payload(timeout_s=0.25)
                if payload is None:
                    continue
            except Exception:
                continue

            try:
                frame = self._encode_frame(payload)
                self._sendall(frame)
                self._log_command_sent(payload, len(frame))
            except Exception as e:
                if isinstance(e, OSError):
                    log.warning("Command TX failed: %s", e)
                else:
                    log.exception("Command TX failed")
                self._event_log.warn(f"Command TX failed; reconnecting: {e}")
                self._close_sock()
                try:
                    kind = _priority_kind(payload)
                    pri = _priority_rank(kind)
                    if _is_motion_kind(kind):
                        with self._cv:
                            self._store_latest_motion_payload((_coalesce_key(payload, kind) or ("", ""))[1], payload)
                            self._cv.notify()
                    else:
                        self._enqueue(payload, pri, kind)
                except Exception:
                    pass

    def _log_command_sent(self, payload: Dict[str, Any], frame_len: int) -> None:
        try:
            meta = payload.get("meta") if isinstance(payload.get("meta"), dict) else {}
            kind = str(meta.get("pri_kind") or _priority_kind(payload) or "OTHER").upper()
            enqueue_us = meta.get("_enqueue_monotonic_us")
            queue_delay_ms = None
            if enqueue_us is not None:
                try:
                    queue_delay_ms = max(0.0, (int(time.monotonic_ns() // 1000) - int(enqueue_us)) / 1000.0)
                except Exception:
                    queue_delay_ms = None
            if queue_delay_ms is not None:
                with self._lock:
                    self._last_queue_delay_ms = float(queue_delay_ms)
                    if kind == "TRACK":
                        self._last_track_queue_delay_ms = float(queue_delay_ms)
                        self._track_queue_delays_ms.append(float(queue_delay_ms))
            name = str(payload.get("name") or "?")
            body = payload.get("body") if isinstance(payload.get("body"), dict) else {}
            cmd_id = str(payload.get("id") or "-")
            axis = _norm_axis(meta.get("axis") if meta.get("axis") is not None else body.get("axis")) or "-"
            self._event_log.info(
                f"Command TX sent: id={cmd_id} kind={kind} name={name} axis={axis} body={json.dumps(body, ensure_ascii=False, sort_keys=True)} bytes={int(frame_len)}"
            )
        except Exception:
            self._event_log.info("Command TX sent")
