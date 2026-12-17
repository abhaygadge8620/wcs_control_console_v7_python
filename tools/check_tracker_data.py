from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
from pathlib import Path
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig  # noqa: E402


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Probe tracker/camera multicast telemetry and report whether usable track data is arriving."
    )
    parser.add_argument(
        "--config",
        default=str(REPO_ROOT / "config.ini"),
        help="Path to config.ini",
    )
    parser.add_argument(
        "--section",
        choices=("tracker_telemetry", "camera_telemetry"),
        default="tracker_telemetry",
        help="Telemetry section to probe",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="How long to listen, in seconds",
    )
    parser.add_argument(
        "--sample-limit",
        type=int,
        default=3,
        help="How many decoded sample summaries to print",
    )
    return parser.parse_args()


def _make_socket(group_addr: str, port: int, iface: str, loopback: bool) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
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


def _fmt_value(value: Any) -> str:
    if value is None:
        return "-"
    if isinstance(value, float):
        return f"{value:.4f}"
    return str(value)


def _sample_summary(payload: dict[str, Any]) -> str:
    return (
        "seq={seq} valid={valid} pan_off={pan} tilt_off={tilt} "
        "state={state} status={status} age_ms={age} cam_id={cam}"
    ).format(
        seq=_fmt_value(payload.get("seq")),
        valid=_fmt_value(payload.get("tracker_valid")),
        pan=_fmt_value(payload.get("tracker_pan_offset_deg")),
        tilt=_fmt_value(payload.get("tracker_tilt_offset_deg")),
        state=_fmt_value(payload.get("tracker_state")),
        status=_fmt_value(payload.get("tracker_status")),
        age=_fmt_value(
            payload.get("tracker_age_ms")
            if payload.get("tracker_age_ms") is not None
            else payload.get("timestamp_ms")
        ),
        cam=_fmt_value(payload.get("tracker_camera_id") or payload.get("camera_id")),
    )


def _camera_sample_summary(payload: dict[str, Any]) -> str:
    return (
        "seq={seq} cam_id={cam} mode={mode} trk_mode={trk_mode} "
        "cam_latency={latency} lrf={lrf} temp={temp}"
    ).format(
        seq=_fmt_value(payload.get("seq")),
        cam=_fmt_value(payload.get("camera_id")),
        mode=_fmt_value(payload.get("mode")),
        trk_mode=_fmt_value(payload.get("tracker_mode")),
        latency=_fmt_value(payload.get("camera_latency_us")),
        lrf=_fmt_value(payload.get("lrf_range")),
        temp=_fmt_value(payload.get("sys_temp")),
    )


def main() -> int:
    args = _parse_args()
    cfg = AppConfig.load(str(args.config))
    section = getattr(cfg, str(args.section))
    expected_type = "camera_telem" if str(args.section) == "camera_telemetry" else "tracker_telemetry"
    if expected_type == "camera_telem":
        required_fields = ("camera_id", "camera_timestamp_us", "camera_latency_us")
        sample_summary = _camera_sample_summary
    else:
        required_fields = ("tracker_pan_offset_deg", "tracker_tilt_offset_deg")
        sample_summary = _sample_summary

    print(f"probe_section={args.section}")
    print(f"group={section.group_addr}:{section.port}")
    print(f"iface={section.iface or cfg.transport.iface or '<any>'}")
    print(f"loopback={bool(section.loopback)}")
    print(f"duration_sec={float(args.duration):.1f}")

    sock = _make_socket(
        group_addr=str(section.group_addr),
        port=int(section.port),
        iface=str(section.iface).strip() or str(cfg.transport.iface).strip(),
        loopback=bool(section.loopback),
    )

    packet_count = 0
    matching_count = 0
    usable_count = 0
    invalid_json = 0
    wrong_type = 0
    last_rx_monotonic = None
    missing_required: dict[str, int] = {key: 0 for key in required_fields}
    sample_prints = 0
    first_keys: set[str] = set()
    valid_true = 0
    valid_false = 0
    states: dict[str, int] = {}

    deadline = time.monotonic() + max(0.1, float(args.duration))
    try:
        while time.monotonic() < deadline:
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            packet_count += 1
            last_rx_monotonic = time.monotonic()
            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                invalid_json += 1
                continue
            if not isinstance(payload, dict):
                wrong_type += 1
                continue
            if str(payload.get("type") or "").strip() != expected_type:
                wrong_type += 1
                continue

            matching_count += 1
            first_keys.update(str(key) for key in payload.keys())

            if expected_type == "tracker_telemetry":
                tracker_valid = payload.get("tracker_valid")
                if tracker_valid is True:
                    valid_true += 1
                elif tracker_valid is False:
                    valid_false += 1

                state_value = str(payload.get("tracker_state") or payload.get("tracker_status") or "").strip()
                if state_value:
                    states[state_value] = states.get(state_value, 0) + 1

            missing_any = False
            for field_name in required_fields:
                if payload.get(field_name) is None:
                    missing_required[field_name] += 1
                    missing_any = True
            if not missing_any:
                usable_count += 1

            if sample_prints < max(0, int(args.sample_limit)):
                print(f"sample_{sample_prints + 1}_from={addr[0]}:{addr[1]} {sample_summary(payload)}")
                sample_prints += 1
    finally:
        sock.close()

    print("")
    print("summary")
    print(f"udp_packets={packet_count}")
    print(f"{expected_type}_packets={matching_count}")
    print(f"usable_packets={usable_count}")
    print(f"invalid_json_packets={invalid_json}")
    print(f"non_matching_packets={wrong_type}")
    if last_rx_monotonic is None:
        print("last_packet_age_ms=never")
    else:
        print(f"last_packet_age_ms={int(max(0.0, (time.monotonic() - last_rx_monotonic) * 1000.0))}")
    if expected_type == "tracker_telemetry":
        print(f"tracker_valid_true={valid_true}")
        print(f"tracker_valid_false={valid_false}")
    for field_name in required_fields:
        print(f"missing_{field_name}={missing_required[field_name]}")
    if first_keys:
        print("observed_keys=" + ",".join(sorted(first_keys)))
    if states:
        state_parts = [f"{name}:{count}" for name, count in sorted(states.items())]
        print("observed_states=" + ",".join(state_parts))

    if matching_count <= 0:
        print("")
        print(f"result=NO_{expected_type.upper()}")
        print(f"detail=No JSON packets with type={expected_type} were seen on the configured multicast socket.")
        return 2
    if usable_count <= 0:
        print("")
        print(f"result={expected_type.upper()}_PRESENT_BUT_UNUSABLE")
        print(
            "detail=Packets arrived, but required fields were absent: "
            + ",".join(required_fields)
            + "."
        )
        return 3

    print("")
    print(f"result={expected_type.upper()}_OK")
    print(f"detail=Usable {expected_type} packets were observed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
