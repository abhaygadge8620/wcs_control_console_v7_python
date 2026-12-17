from __future__ import annotations

import argparse
import json
import socket
import statistics
import struct
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.framing import decode_datagram


DEFAULT_CONFIG = ROOT / "config.ini"
DEFAULT_STRUCTS = ROOT / "multicast_telemetry_structs.json"


def _load_json(payload: bytes) -> Optional[Dict[str, Any]]:
    try:
        obj = json.loads(payload.decode("utf-8"))
    except Exception:
        return None
    return obj if isinstance(obj, dict) else None


def _stats(samples_ms: List[float]) -> Dict[str, float]:
    if not samples_ms:
        return {}
    ordered = sorted(samples_ms)
    idx95 = min(len(ordered) - 1, max(0, int(round(0.95 * (len(ordered) - 1)))))
    return {
        "mean_ms": statistics.fmean(samples_ms),
        "median_ms": statistics.median(samples_ms),
        "min_ms": ordered[0],
        "max_ms": ordered[-1],
        "p95_ms": ordered[idx95],
    }


def _extract_axis_samples(payload: Dict[str, Any]) -> List[Tuple[str, str]]:
    samples: List[Tuple[str, str]] = []

    axis = payload.get("axis")
    axis_name = None
    if isinstance(axis, str):
        axis_name = axis.strip().upper()
    elif isinstance(axis, (int, float)):
        axis_name = {1: "PAN", 2: "TILT", 3: "BOTH"}.get(int(axis))
    if axis_name and "angle_feedback" in payload:
        if axis_name in {"PAN", "TILT"}:
            samples.append((axis_name, "continuous"))

    if str(payload.get("type")).strip().lower() == "reply":
        body = payload.get("body")
        if isinstance(body, dict):
            feedback_state = body.get("feedback_state")
            if isinstance(feedback_state, dict):
                if "pan" in feedback_state:
                    samples.append(("PAN", "reply"))
                if "tilt" in feedback_state:
                    samples.append(("TILT", "reply"))

    return samples


def _build_socket(group: str, port: int, iface: str, loopback: bool, recvbuf_bytes: int) -> Tuple[socket.socket, str]:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, max(65536, int(recvbuf_bytes)))
    except OSError:
        pass

    sock.bind(("", int(port)))
    candidates = [iface] if iface else []
    if "0.0.0.0" not in candidates:
        candidates.append("0.0.0.0")
    last_error: Optional[OSError] = None
    joined_iface = ""
    for candidate in candidates:
        try:
            local_iface = socket.inet_aton(candidate)
            membership = struct.pack("=4s4s", socket.inet_aton(group), local_iface)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, membership)
            joined_iface = candidate
            break
        except OSError as exc:
            last_error = exc
    if not joined_iface:
        sock.close()
        assert last_error is not None
        raise last_error
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if loopback else 0)
    sock.settimeout(0.25)
    return sock, joined_iface


def main() -> int:
    parser = argparse.ArgumentParser(description="Probe actual multicast cadence of LCU feedback.")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="Path to config.ini")
    parser.add_argument("--structs", default=str(DEFAULT_STRUCTS), help="Path to multicast_telemetry_structs.json")
    parser.add_argument("--group", help="Override multicast group")
    parser.add_argument("--port", type=int, help="Override multicast port")
    parser.add_argument("--iface", help="Override multicast interface IP")
    parser.add_argument("--loopback", action="store_true", help="Force multicast loopback on")
    parser.add_argument("--seconds", type=float, default=10.0, help="Capture duration in seconds")
    parser.add_argument("--warmup", type=float, default=0.5, help="Ignore first N seconds of capture")
    args = parser.parse_args()

    cfg = AppConfig.load(str(Path(args.config).resolve()))
    structs = TelemetryStructs.load_from_file(str(Path(args.structs).resolve()))
    group = args.group or cfg.transport.group_addr
    port = args.port or cfg.transport.port
    iface = args.iface if args.iface is not None else cfg.transport.iface
    loopback = True if args.loopback else cfg.transport.loopback

    samples_by_key: Dict[Tuple[str, str], List[float]] = {}
    counts_by_key: Dict[Tuple[str, str], int] = {}
    latencies_ms: List[float] = []
    last_rx_ms_by_key: Dict[Tuple[str, str], float] = {}
    malformed = 0
    non_feedback = 0
    total_datagrams = 0

    sock, joined_iface = _build_socket(group, port, iface, loopback, cfg.transport.recvbuf_bytes)
    start = time.monotonic()
    capture_deadline = start + max(0.1, args.seconds)
    warmup_deadline = start + max(0.0, args.warmup)

    print(f"Listening on {group}:{port} iface={joined_iface or '0.0.0.0'} for {args.seconds:.1f}s")
    if iface and joined_iface != iface:
        print(f"Configured iface {iface} was unavailable; fell back to {joined_iface}.")
    print("Tracking cadence for PAN/TILT continuous angle feedback and reply feedback.")

    try:
        while time.monotonic() < capture_deadline:
            try:
                data, _addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            rx_time_ms = time.time() * 1000.0
            total_datagrams += 1
            try:
                header, payload_bytes = decode_datagram(data, structs)
                payload = _load_json(payload_bytes)
                if payload is None:
                    malformed += 1
                    continue
            except Exception:
                malformed += 1
                continue

            if time.monotonic() >= warmup_deadline:
                latencies_ms.append(max(0.0, rx_time_ms - float(header.timestamp_ms)))

            sample_keys = _extract_axis_samples(payload)
            if not sample_keys:
                non_feedback += 1
                continue

            for key in sample_keys:
                counts_by_key[key] = counts_by_key.get(key, 0) + 1
                if time.monotonic() < warmup_deadline:
                    last_rx_ms_by_key[key] = rx_time_ms
                    continue
                prev = last_rx_ms_by_key.get(key)
                if prev is not None:
                    samples_by_key.setdefault(key, []).append(rx_time_ms - prev)
                last_rx_ms_by_key[key] = rx_time_ms
    finally:
        sock.close()

    print()
    print(f"Total datagrams: {total_datagrams}")
    print(f"Malformed/unparsed: {malformed}")
    print(f"Non-feedback payloads: {non_feedback}")
    if latencies_ms:
        latency = _stats(latencies_ms)
        print(
            "Transport latency estimate: "
            f"mean={latency['mean_ms']:.2f} ms "
            f"median={latency['median_ms']:.2f} ms "
            f"p95={latency['p95_ms']:.2f} ms "
            f"max={latency['max_ms']:.2f} ms"
        )

    print()
    for axis in ("PAN", "TILT"):
        for kind in ("continuous", "reply"):
            key = (axis, kind)
            deltas = samples_by_key.get(key, [])
            count = counts_by_key.get(key, 0)
            if count == 0:
                continue
            if not deltas:
                print(f"{axis:>4} {kind:<10} count={count:4d} cadence=insufficient samples")
                continue
            stats = _stats(deltas)
            hz = 1000.0 / stats["mean_ms"] if stats["mean_ms"] > 0.0 else 0.0
            print(
                f"{axis:>4} {kind:<10} count={count:4d} "
                f"mean={stats['mean_ms']:.2f} ms ({hz:.2f} Hz) "
                f"median={stats['median_ms']:.2f} ms "
                f"p95={stats['p95_ms']:.2f} ms "
                f"min={stats['min_ms']:.2f} ms "
                f"max={stats['max_ms']:.2f} ms"
            )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
