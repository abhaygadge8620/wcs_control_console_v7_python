from __future__ import annotations

import json
import logging
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from PyQt6.QtCore import QObject, pyqtSignal

from wcs_hmi.config import AppConfig
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.framing import TransportHeader, decode_datagram, encode_datagram
from wcs_hmi.transport.tcp_command import TcpCommandClient, TxStats
from wcs_hmi.wcs_log.event_log import EventLog

log = logging.getLogger("wcs_hmi.transport")


@dataclass(frozen=True)
class RxMeta:
    topic_id: int
    seq: int
    timestamp_ms: int
    rx_time_ms: int


@dataclass(frozen=True)
class RxStats:
    rx_packets: int
    seq_lost: int
    dropped_out_of_order: int
    dropped_stale: int
    dropped_decode: int
    dropped_bad_json: int
    last_rx_time_ms: Optional[int]
    last_raw_delay_ms: Optional[int]  # rx_ms - tx_ms (includes clock skew)
    clock_skew_est_ms: Optional[int]  # estimated (local_ms - lcs_ms)
    last_latency_ms: Optional[int]  # max(0, (rx_ms - tx_ms) - clock_skew_est_ms)


class MulticastTransport(QObject):
    telemetry_received = pyqtSignal(object, object)  # RxMeta, payload(dict)
    rx_link_state_changed = pyqtSignal(str)  # OK|STALE|LOST

    def __init__(self, cfg: AppConfig, structs: TelemetryStructs, event_log: EventLog) -> None:
        super().__init__()
        self._cfg = cfg
        self._structs = structs
        self._event_log = event_log
        self._rx_thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._rx_sock: Optional[socket.socket] = None
        self._last_seq_by_topic: Dict[int, int] = {}
        self._last_ts_by_topic: Dict[int, int] = {}
        self._last_rx_time_by_topic: Dict[int, int] = {}
        self._last_rx_time_ms: Optional[int] = None
        self._last_link_state: str = "LOST"
        self._last_clock_skew_warn_ms: int = 0
        self._rx_packets: int = 0
        self._seq_lost: int = 0
        self._dropped_out_of_order: int = 0
        self._dropped_stale: int = 0
        self._dropped_decode: int = 0
        self._dropped_bad_json: int = 0
        self._last_raw_delay_ms: Optional[int] = None
        self._last_latency_ms: Optional[int] = None
        self._clock_skew_est_ms: Optional[int] = None
        self._clock_skew_samples: list[int] = []
        self._clock_skew_start_ms: Optional[int] = None
        self._last_no_rx_warn_ms: int = 0
        self._stats_lock = threading.Lock()
        self._cmd = TcpCommandClient(cfg, event_log)

    def rx_stats(self) -> RxStats:
        with self._stats_lock:
            return RxStats(
                rx_packets=int(self._rx_packets),
                seq_lost=int(self._seq_lost),
                dropped_out_of_order=int(self._dropped_out_of_order),
                dropped_stale=int(self._dropped_stale),
                dropped_decode=int(self._dropped_decode),
                dropped_bad_json=int(self._dropped_bad_json),
                last_rx_time_ms=int(self._last_rx_time_ms) if self._last_rx_time_ms is not None else None,
                last_raw_delay_ms=int(self._last_raw_delay_ms) if self._last_raw_delay_ms is not None else None,
                clock_skew_est_ms=int(self._clock_skew_est_ms) if self._clock_skew_est_ms is not None else None,
                last_latency_ms=int(self._last_latency_ms) if self._last_latency_ms is not None else None,
            )

    def start(self) -> None:
        self._stop.clear()
        try:
            self._setup_sockets()
        except Exception as e:
            self._event_log.error(f"Multicast RX setup failed: {e}")
            self._event_log.error(
                f"Check UDP port {self._cfg.transport.port} is free, and iface={self._cfg.transport.iface or '0.0.0.0'} is correct"
            )
            log.exception("Multicast RX setup failed")
            return
        try:
            local = self._rx_sock.getsockname() if self._rx_sock else None
        except Exception:
            local = None
        self._event_log.info(
            f"Multicast RX configured: group={self._cfg.transport.group_addr}:{self._cfg.transport.port} "
            f"iface={self._cfg.transport.iface or 'default'} local={local}"
        )
        self._rx_thread = threading.Thread(target=self._rx_loop, name="multicast-rx", daemon=True)
        self._rx_thread.start()
        self._event_log.info(f"Multicast RX started on {self._cfg.transport.group_addr}:{self._cfg.transport.port}")
        self._cmd.start()

    def stop(self) -> None:
        self._stop.set()
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        self._rx_thread = None
        self._cmd.stop()
        try:
            if self._rx_sock:
                self._rx_sock.close()
        except Exception:
            pass
        self._rx_sock = None

    def send_command(self, payload: Dict[str, Any]) -> None:
        self._cmd.send(payload)

    def flush_pending_motion(self, axis: str) -> None:
        self._cmd.flush_pending_motion(axis)

    def command_tx_stats(self) -> TxStats:
        return self._cmd.tx_stats()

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
                self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self._cfg.transport.recvbuf_bytes)
            except OSError:
                pass
            try:
                self._rx_sock.setsockopt(
                    socket.IPPROTO_IP,
                    socket.IP_MULTICAST_LOOP,
                    1 if bool(self._cfg.transport.loopback) else 0,
                )
            except OSError:
                pass
            try:
                self._rx_sock.bind(("", self._cfg.transport.port))
            except OSError as e:
                try:
                    self._rx_sock.bind((self._cfg.transport.group_addr, self._cfg.transport.port))
                except OSError:
                    raise e

            try:
                self._event_log.info(f"UDP RX bound: {self._rx_sock.getsockname()}")
            except Exception:
                pass

            group = socket.inet_aton(self._cfg.transport.group_addr)

            def mreq_for(iface_ip: str) -> bytes:
                if iface_ip:
                    return group + socket.inet_aton(iface_ip)
                return group + struct.pack("=I", socket.INADDR_ANY)

            try:
                self._rx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq_for(self._cfg.transport.iface))
                self._event_log.info(f"Joined multicast group on iface={self._cfg.transport.iface or 'default'}")
            except OSError as e:
                if self._cfg.transport.iface:
                    self._event_log.warn(f"IP_ADD_MEMBERSHIP({self._cfg.transport.iface}) failed: {e}; retrying default iface")
                    self._rx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq_for(""))
                    self._event_log.info("Joined multicast group on default iface")
                else:
                    raise
            self._rx_sock.settimeout(0.25)

    def _rx_loop(self) -> None:
        assert self._rx_sock is not None
        while not self._stop.is_set():
            try:
                data, _addr = self._rx_sock.recvfrom(65535)
                rx_time_ms = int(time.time() * 1000)
                self._handle_datagram(data, rx_time_ms)
            except socket.timeout:
                self._update_link_state_on_timeout()
            except Exception as e:
                self._event_log.error(f"RX error: {e}")
                log.exception("RX error")

    def _update_link_state_on_timeout(self) -> None:
        now_ms = int(time.time() * 1000)
        if self._last_rx_time_ms is None:
            self._set_link_state("LOST")
            if now_ms - self._last_no_rx_warn_ms > 5000:
                self._last_no_rx_warn_ms = now_ms
                self._event_log.warn(
                    f"No telemetry received yet. Verify multicast {self._cfg.transport.group_addr}:{self._cfg.transport.port} "
                    f"arrives on iface={self._cfg.transport.iface or 'default'} (firewall/IGMP/switch settings)."
                )
            return
        age = now_ms - self._last_rx_time_ms
        if age > (self._cfg.transport.staleness_ms * 3):
            self._set_link_state("LOST")
        elif age > self._cfg.transport.staleness_ms:
            self._set_link_state("STALE")
        else:
            self._set_link_state("OK")

    def _set_link_state(self, state: str) -> None:
        if state != self._last_link_state:
            prev = self._last_link_state
            self._last_link_state = state
            if state == "LOST":
                # Allow a sender restart / seq reset after an outage.
                self._last_seq_by_topic.clear()
                self._last_ts_by_topic.clear()
                self._last_rx_time_by_topic.clear()
                with self._stats_lock:
                    # Re-estimate skew after an outage, since sender/receiver clocks may jump.
                    self._last_raw_delay_ms = None
                    self._last_latency_ms = None
                    self._clock_skew_est_ms = None
                    self._clock_skew_samples.clear()
                    self._clock_skew_start_ms = None
                if self._last_rx_time_ms is None:
                    self._event_log.warn(
                        f"Telemetry link LOST (no packets). Check sender is transmitting UDP multicast "
                        f"{self._cfg.transport.group_addr}:{self._cfg.transport.port} and Windows firewall allows UDP {self._cfg.transport.port}."
                    )
                else:
                    age = int(time.time() * 1000) - int(self._last_rx_time_ms)
                    self._event_log.warn(f"Telemetry link LOST (last packet {age} ms ago)")
            elif state == "STALE" and prev != "STALE":
                self._event_log.warn("Telemetry link STALE")
            elif state == "OK" and prev != "OK":
                self._event_log.info("Telemetry link OK")
            self.rx_link_state_changed.emit(state)

    @staticmethod
    def _is_newer_u32(new: int, old: int) -> bool:
        """Return True if new is a strictly newer u32 sequence than old (handles wrap-around)."""
        diff = (int(new) - int(old)) & 0xFFFFFFFF
        return diff != 0 and diff < 0x80000000

    def _handle_datagram(self, data: bytes, rx_time_ms: int) -> None:
        try:
            header, payload_bytes = decode_datagram(data, self._structs)
        except Exception as e:
            with self._stats_lock:
                self._dropped_decode += 1
            self._event_log.warn(f"Dropped datagram: {e}")
            return
        raw_delay_ms: Optional[int]
        skew_est_ms: Optional[int] = None
        latency_ms: Optional[int] = None
        skew_estimated_now: Optional[int] = None

        try:
            raw_delay_ms = int(rx_time_ms) - int(header.timestamp_ms)
        except Exception:
            raw_delay_ms = None

        if raw_delay_ms is not None:
            with self._stats_lock:
                self._last_raw_delay_ms = int(raw_delay_ms)
                skew_estimated_now = self._maybe_estimate_clock_skew_locked(int(raw_delay_ms), int(rx_time_ms))
                skew_est_ms = self._clock_skew_est_ms
                if skew_est_ms is not None:
                    latency_ms = int(raw_delay_ms) - int(skew_est_ms)
                    if latency_ms < 0:
                        latency_ms = 0
                self._last_latency_ms = int(latency_ms) if latency_ms is not None else None
        else:
            with self._stats_lock:
                self._last_raw_delay_ms = None
                self._last_latency_ms = None
                skew_est_ms = self._clock_skew_est_ms

        if skew_estimated_now is not None:
            # Log outside the stats lock.
            self._event_log.info(f"Estimated LCS clock skew: {int(skew_estimated_now)} ms (rx_ms - tx_ms baseline)")

        self._last_rx_time_ms = rx_time_ms
        self._set_link_state("OK")
        with self._stats_lock:
            self._rx_packets += 1
        if self._rx_packets == 1:
            self._event_log.info(f"First telemetry packet received (topic_id={header.topic_id})")

        if self._cfg.transport.drop_stale:
            age_raw = (raw_delay_ms if raw_delay_ms is not None else (rx_time_ms - int(header.timestamp_ms)))
            skew = abs(int(age_raw))
            if skew > max(5000, self._cfg.transport.staleness_ms * 10):
                now_ms = int(time.time() * 1000)
                if now_ms - self._last_clock_skew_warn_ms > 5000:
                    self._last_clock_skew_warn_ms = now_ms
                    self._event_log.warn(
                        f"Clock skew detected (rx_ms - tx_ms={int(age_raw)}); ignoring stale-drop. "
                        f"Set drop_stale=0 or sync clocks (NTP) to re-enable."
                    )
            else:
                age = int(age_raw)
                if skew_est_ms is not None:
                    # Convert sender timestamp into local-time frame before deciding staleness.
                    age = int(age) - int(skew_est_ms)
                    if age < 0:
                        age = 0
                if age > self._cfg.transport.staleness_ms:
                    with self._stats_lock:
                        self._dropped_stale += 1
                    self._event_log.warn(f"Dropped stale topic_id={header.topic_id} age_ms={age}")
                    return

        if self._cfg.transport.drop_out_of_order:
            last_seq = self._last_seq_by_topic.get(header.topic_id)
            if last_seq is not None and not self._is_newer_u32(header.seq, last_seq):
                last_ts = self._last_ts_by_topic.get(header.topic_id)
                last_rx = self._last_rx_time_by_topic.get(header.topic_id)
                rx_gap_ms = (rx_time_ms - int(last_rx)) if last_rx is not None else None
                backward = (int(last_seq) - int(header.seq)) & 0xFFFFFFFF
                # If seq went backwards but timestamp moved forward by a lot, treat as a sender restart
                # and re-sync instead of permanently dropping all future packets.
                if (rx_gap_ms is not None and rx_gap_ms > 1000) or (
                    last_ts is not None and int(header.timestamp_ms) > int(last_ts) + 750
                ) or backward > 1000:
                    if backward > 1000 and rx_gap_ms is None:
                        self._event_log.warn(
                            f"Detected seq jump-back topic_id={header.topic_id} new_seq={header.seq} old_seq={last_seq}; resyncing"
                        )
                    else:
                        self._event_log.warn(
                            f"Detected seq reset topic_id={header.topic_id} new_seq={header.seq} old_seq={last_seq}; resyncing"
                        )
                else:
                    with self._stats_lock:
                        self._dropped_out_of_order += 1
                    self._event_log.warn(f"Dropped out-of-order topic_id={header.topic_id} seq={header.seq} last={last_seq}")
                    return

        last_seq = self._last_seq_by_topic.get(header.topic_id)
        if last_seq is not None and self._is_newer_u32(header.seq, last_seq):
            gap = (int(header.seq) - int(last_seq)) & 0xFFFFFFFF
            if gap > 1 and gap < 0x80000000:
                with self._stats_lock:
                    self._seq_lost += int(gap - 1)

        self._last_seq_by_topic[header.topic_id] = int(header.seq) & 0xFFFFFFFF
        self._last_ts_by_topic[header.topic_id] = int(header.timestamp_ms)
        self._last_rx_time_by_topic[header.topic_id] = int(rx_time_ms)

        try:
            payload = json.loads(payload_bytes.decode("utf-8"))
        except Exception as e:
            with self._stats_lock:
                self._dropped_bad_json += 1
            self._event_log.warn(f"Bad JSON payload topic_id={header.topic_id}: {e}")
            return

        meta = RxMeta(topic_id=header.topic_id, seq=header.seq, timestamp_ms=header.timestamp_ms, rx_time_ms=rx_time_ms)
        self.telemetry_received.emit(meta, payload)

    def _maybe_estimate_clock_skew_locked(self, raw_delay_ms: int, rx_time_ms: int) -> Optional[int]:
        """Estimate (local_ms - lcs_ms) from initial packets.

        We only observe (rx_ms - tx_ms) which equals clock_skew + one_way_latency.
        Using a low percentile of early samples approximates clock_skew (plus minimal latency)
        and is sufficient to de-bias latency displays/graphs from large clock offsets.
        """
        if self._clock_skew_est_ms is not None:
            return None

        if self._clock_skew_start_ms is None:
            self._clock_skew_start_ms = int(rx_time_ms)

        self._clock_skew_samples.append(int(raw_delay_ms))
        if len(self._clock_skew_samples) > 64:
            self._clock_skew_samples = self._clock_skew_samples[-64:]

        elapsed = int(rx_time_ms) - int(self._clock_skew_start_ms)
        if len(self._clock_skew_samples) < 8 and elapsed < 1200:
            return None

        samples = sorted(self._clock_skew_samples)
        # Use ~20th percentile to avoid rare low outliers while still tracking the "baseline".
        idx = int(round(0.20 * float(max(0, len(samples) - 1))))
        idx = max(0, min(len(samples) - 1, idx))
        self._clock_skew_est_ms = int(samples[idx])
        return int(self._clock_skew_est_ms)
