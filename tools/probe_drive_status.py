from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig  # noqa: E402
from wcs_hmi.telemetry.structs import TelemetryStructs  # noqa: E402
from wcs_hmi.transport.framing import decode_datagram  # noqa: E402


@dataclass(frozen=True)
class AxisStatusEvent:
    axis: str
    source_kind: str
    drive_disabled: bool | None
    motion_complete: bool | None
    fault_raw: int | None
    status_raw: int | None
    drive_fault_state: int | None
    topic_id: int
    seq: int
    timestamp_ms: int
    rx_time_ms: int
    payload_name: str
    payload_type: str
    payload_body: dict[str, Any]


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Passively probe live drive multicast status and report drive_disable / motion_complete transitions."
    )
    parser.add_argument("--config", default=str(REPO_ROOT / "config.ini"), help="Path to config.ini")
    parser.add_argument(
        "--structs",
        default=str(REPO_ROOT / "multicast_telemetry_structs.json"),
        help="Path to multicast_telemetry_structs.json",
    )
    parser.add_argument("--duration", type=float, default=15.0, help="How long to listen, in seconds")
    parser.add_argument("--sample-limit", type=int, default=8, help="How many decoded samples to print")
    parser.add_argument(
        "--show-all",
        action="store_true",
        help="Print every decoded TelemetryPeriodic sample, not only transitions and the first few samples",
    )
    parser.add_argument(
        "--topic-id",
        type=int,
        action="append",
        default=[],
        help="Optional topic id filter. Repeat to allow multiple ids.",
    )
    return parser.parse_args()


def _make_socket(group_addr: str, port: int, iface: str, loopback: bool, recvbuf_bytes: int) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, int(recvbuf_bytes))
    except OSError:
        pass
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(loopback) else 0)
    except OSError:
        pass
    try:
        sock.bind((str(group_addr), int(port)))
    except OSError:
        sock.bind(("", int(port)))

    group = socket.inet_aton(str(group_addr))
    iface_ip = str(iface or "").strip()
    if iface_ip:
        mreq = group + socket.inet_aton(iface_ip)
    else:
        mreq = group + struct.pack("=I", socket.INADDR_ANY)
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    except OSError:
        if iface_ip:
            fallback_mreq = group + struct.pack("=I", socket.INADDR_ANY)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, fallback_mreq)
        else:
            raise
    sock.settimeout(0.25)
    return sock


def _axis_name_from_axis_id(value: Any) -> str | None:
    try:
        axis_id = int(value)
    except Exception:
        return None
    if axis_id == 2:
        return "PAN"
    if axis_id == 1:
        return "TILT"
    return None


def _to_int_or_none(value: Any) -> int | None:
    try:
        return int(value)
    except Exception:
        return None


def extract_axis_status_event(payload: dict[str, Any], *, topic_id: int, seq: int, timestamp_ms: int, rx_time_ms: int) -> AxisStatusEvent | None:
    if not isinstance(payload, dict):
        return None
    payload_name = str(payload.get("name") or "").strip()
    payload_type = str(payload.get("type") or "").strip()

    if payload_name == "TelemetryPeriodic":
        body = payload.get("body")
        if not isinstance(body, dict):
            return None
        axis = _axis_name_from_axis_id(body.get("axis"))
        if axis is None:
            return None
        fault_bits = body.get("fault_bits")
        if not isinstance(fault_bits, dict):
            return None
        drive_disabled = bool(int(fault_bits.get("drive_disable") or 0) != 0)
        motion_complete = bool(int(fault_bits.get("motion_complete") or 0) != 0)
        return AxisStatusEvent(
            axis=axis,
            source_kind="periodic",
            drive_disabled=drive_disabled,
            motion_complete=motion_complete,
            fault_raw=_to_int_or_none(body.get("fault_raw")),
            status_raw=None,
            drive_fault_state=None,
            topic_id=int(topic_id),
            seq=int(seq),
            timestamp_ms=int(timestamp_ms),
            rx_time_ms=int(rx_time_ms),
            payload_name=payload_name,
            payload_type=payload_type,
            payload_body=body,
        )

    if payload_type == "continuous":
        axis = _axis_name_from_axis_id(payload.get("axis"))
        if axis is None:
            return None
        return AxisStatusEvent(
            axis=axis,
            source_kind="continuous",
            drive_disabled=None,
            motion_complete=None,
            fault_raw=None,
            status_raw=_to_int_or_none(payload.get("status_raw")),
            drive_fault_state=_to_int_or_none(payload.get("drive_fault_state")),
            topic_id=int(topic_id),
            seq=int(seq),
            timestamp_ms=int(timestamp_ms),
            rx_time_ms=int(rx_time_ms),
            payload_name=payload_name,
            payload_type=payload_type,
            payload_body=payload,
        )

    if payload_type == "Reply":
        body = payload.get("body")
        if not isinstance(body, dict):
            return None
        feedback_state = body.get("feedback_state")
        if not isinstance(feedback_state, dict):
            return None
        out_event: AxisStatusEvent | None = None
        for axis_name, key in (("PAN", "pan"), ("TILT", "tilt")):
            axis_state = feedback_state.get(key)
            if not isinstance(axis_state, dict):
                continue
            out_event = AxisStatusEvent(
                axis=axis_name,
                source_kind="reply",
                drive_disabled=None,
                motion_complete=None,
                fault_raw=None,
                status_raw=_to_int_or_none(axis_state.get("status_raw")),
                drive_fault_state=_to_int_or_none(axis_state.get("drive_fault_state")),
                topic_id=int(topic_id),
                seq=int(seq),
                timestamp_ms=int(timestamp_ms),
                rx_time_ms=int(rx_time_ms),
                payload_name=payload_name,
                payload_type=payload_type,
                payload_body=axis_state,
            )
            break
        return out_event

    return None


def _fmt_transition(prev: AxisStatusEvent | None, cur: AxisStatusEvent) -> str:
    if prev is None:
        change = "initial"
    else:
        parts: list[str] = []
        if prev.drive_disabled != cur.drive_disabled:
            parts.append(f"drive_disabled {int(prev.drive_disabled)}->{int(cur.drive_disabled)}")
        if prev.motion_complete != cur.motion_complete:
            parts.append(f"motion_complete {int(prev.motion_complete)}->{int(cur.motion_complete)}")
        if prev.fault_raw != cur.fault_raw:
            parts.append(f"fault_raw {prev.fault_raw}->{cur.fault_raw}")
        if prev.status_raw != cur.status_raw:
            parts.append(f"status_raw {prev.status_raw}->{cur.status_raw}")
        if prev.drive_fault_state != cur.drive_fault_state:
            parts.append(f"drive_fault_state {prev.drive_fault_state}->{cur.drive_fault_state}")
        change = ", ".join(parts) if parts else "no state change"
    age_ms = max(0, int(cur.rx_time_ms) - int(cur.timestamp_ms))
    return (
        f"axis={cur.axis} source={cur.source_kind} seq={cur.seq} topic_id={cur.topic_id} "
        f"drive_disabled={cur.drive_disabled} motion_complete={cur.motion_complete} "
        f"fault_raw={cur.fault_raw} status_raw={cur.status_raw} drive_fault_state={cur.drive_fault_state} "
        f"age_ms={age_ms} change={change}"
    )


def main() -> int:
    args = _parse_args()
    cfg = AppConfig.load(str(args.config))
    structs = TelemetryStructs.load_from_file(str(args.structs))
    allowed_topics = {int(v) for v in args.topic_id} if args.topic_id else {int(v) for v in cfg.topics.telemetry_topic_ids}

    print(f"group={cfg.transport.group_addr}:{cfg.transport.port}")
    print(f"iface={cfg.transport.iface or '<any>'}")
    print(f"loopback={bool(cfg.transport.loopback)}")
    print(f"duration_sec={float(args.duration):.1f}")
    print("topic_filter=" + ",".join(str(v) for v in sorted(allowed_topics)))

    sock = _make_socket(
        group_addr=str(cfg.transport.group_addr),
        port=int(cfg.transport.port),
        iface=str(cfg.transport.iface).strip(),
        loopback=bool(cfg.transport.loopback),
        recvbuf_bytes=int(cfg.transport.recvbuf_bytes),
    )

    datagrams = 0
    decoded = 0
    axis_events = 0
    decode_errors = 0
    json_errors = 0
    topic_filtered = 0
    non_status = 0
    transitions = 0
    sample_prints = 0
    last_event_by_axis: dict[str, AxisStatusEvent] = {}
    active_counts = {
        "PAN.drive_disabled": 0,
        "PAN.motion_complete": 0,
        "TILT.drive_disabled": 0,
        "TILT.motion_complete": 0,
    }
    source_counts = {"periodic": 0, "continuous": 0, "reply": 0}

    deadline = time.monotonic() + max(0.1, float(args.duration))
    try:
        while time.monotonic() < deadline:
            try:
                data, _addr = sock.recvfrom(65535)
            except socket.timeout:
                continue

            datagrams += 1
            rx_time_ms = int(time.time() * 1000)
            try:
                header, payload_bytes = decode_datagram(data, structs)
            except Exception as exc:
                decode_errors += 1
                if sample_prints < max(0, int(args.sample_limit)):
                    print(f"decode_error_{decode_errors}={exc}")
                    sample_prints += 1
                continue

            decoded += 1
            if allowed_topics and int(header.topic_id) not in allowed_topics:
                topic_filtered += 1
                continue

            try:
                payload = json.loads(payload_bytes.decode("utf-8"))
            except Exception as exc:
                json_errors += 1
                if sample_prints < max(0, int(args.sample_limit)):
                    print(f"json_error_{json_errors}=topic_id={header.topic_id} seq={header.seq} error={exc}")
                    sample_prints += 1
                continue

            event = extract_axis_status_event(
                payload,
                topic_id=header.topic_id,
                seq=header.seq,
                timestamp_ms=header.timestamp_ms,
                rx_time_ms=rx_time_ms,
            )
            if event is None:
                non_status += 1
                continue

            axis_events += 1
            source_counts[event.source_kind] = source_counts.get(event.source_kind, 0) + 1
            prev = last_event_by_axis.get(event.axis)
            changed = prev is None or (
                prev.drive_disabled != event.drive_disabled
                or prev.motion_complete != event.motion_complete
                or prev.fault_raw != event.fault_raw
                or prev.status_raw != event.status_raw
                or prev.drive_fault_state != event.drive_fault_state
            )
            last_event_by_axis[event.axis] = event
            if event.drive_disabled:
                active_counts[f"{event.axis}.drive_disabled"] += 1
            if event.motion_complete:
                active_counts[f"{event.axis}.motion_complete"] += 1

            should_print = bool(args.show_all) or sample_prints < max(0, int(args.sample_limit)) or changed
            if should_print:
                prefix = "transition" if changed else "sample"
                print(f"{prefix} {_fmt_transition(prev, event)}")
                if changed:
                    print("raw_body=" + json.dumps(event.payload_body, separators=(",", ":"), sort_keys=True))
                sample_prints += 1
            if changed:
                transitions += 1
    finally:
        sock.close()

    print("")
    print("summary")
    print(f"datagrams={datagrams}")
    print(f"decoded_datagrams={decoded}")
    print(f"axis_events={axis_events}")
    print(f"transitions={transitions}")
    print(f"decode_errors={decode_errors}")
    print(f"json_errors={json_errors}")
    print(f"topic_filtered={topic_filtered}")
    print(f"non_status_payloads={non_status}")
    for key in sorted(source_counts):
        print(f"{key}_events={source_counts[key]}")
    for key in sorted(active_counts):
        print(f"{key}_samples={active_counts[key]}")

    if axis_events <= 0:
        print("")
        print("result=NO_AXIS_STATUS_VISIBLE")
        print("detail=No periodic, continuous, or reply axis status payloads were decoded on the configured multicast socket.")
        return 2

    print("")
    print("result=AXIS_STATUS_OBSERVED")
    print("detail=Axis status payloads were decoded; inspect transition lines for unexpected assertions or nonzero raw status fields.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
