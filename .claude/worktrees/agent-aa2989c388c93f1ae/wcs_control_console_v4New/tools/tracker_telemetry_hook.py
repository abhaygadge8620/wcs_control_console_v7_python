from __future__ import annotations

import argparse
import json
import math
import socket
import struct
import sys
import time
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.controller import TrackingController
from wcs_hmi.tracking.types import TrackingInputSample


def _setup_socket(group_addr: str, port: int, iface_ip: str, loopback: bool) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if loopback else 0)
    except OSError:
        pass
    try:
        sock.bind((group_addr, port))
    except OSError:
        sock.bind(("", port))
    group = socket.inet_aton(group_addr)
    if iface_ip:
        mreq = group + socket.inet_aton(iface_ip)
    else:
        mreq = group + struct.pack("=I", socket.INADDR_ANY)
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    except OSError:
        if iface_ip:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + struct.pack("=I", socket.INADDR_ANY))
        else:
            raise
    sock.settimeout(0.5)
    return sock


def _to_int(value):
    try:
        if value is None or value == "":
            return None
        return int(value)
    except Exception:
        return None


def _to_float(value):
    try:
        if value is None or value == "":
            return None
        return float(value)
    except Exception:
        return None


def _to_bool(value):
    if isinstance(value, bool):
        return value
    if value is None:
        return None
    text = str(value).strip().lower()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off"}:
        return False
    return None


def _apply_tracker_payload(state: SimpleNamespace, payload: dict, now_ms: int) -> None:
    state.last_rx_time_ms = now_ms
    state.stale = False
    field_map = {
        "seq": _to_int,
        "camera_id": _to_int,
        "version": _to_int,
        "tracker_enable_mode": _to_int,
        "tracker_bb_w": _to_int,
        "tracker_bb_h": _to_int,
        "tracker_pan_err": _to_float,
        "tracker_tilt_err": _to_float,
        "pan_deg": _to_float,
        "tilt_deg": _to_float,
        "tracker_pan_offset_deg": _to_float,
        "tracker_tilt_offset_deg": _to_float,
        "owl_timestamp_us": _to_int,
        "tracker_time_us": _to_int,
        "trk_latency_us": _to_int,
        "tracker_valid": _to_bool,
        "tracker_confidence": _to_float,
        "tracker_status": str,
        "tracker_state": str,
        "tracker_age_ms": _to_int,
        "tracker_frame_id": _to_int,
        "tracker_camera_id": _to_int,
        "pixel_error_x": _to_float,
        "pixel_error_y": _to_float,
        "tracker_hfov_deg": _to_float,
        "tracker_vfov_deg": _to_float,
    }
    for key, conv in field_map.items():
        if key in payload:
            try:
                setattr(state, key, conv(payload.get(key)))
            except Exception:
                setattr(state, key, None)
    state.tracker_timestamp_ms = (
        _to_int(payload.get("timestamp_ms"))
        or _to_int(payload.get("timestamp"))
        or _to_int(payload.get("tracker_timestamp_ms"))
        or state.last_rx_time_ms
    )


def _build_sample(cfg: AppConfig, tracker: object, now_ms: int) -> TrackingInputSample | None:
    pan_error = getattr(tracker, "tracker_pan_offset_deg", None)
    tilt_error = getattr(tracker, "tracker_tilt_offset_deg", None)
    if pan_error is None or tilt_error is None:
        return None
    try:
        pan_error = float(pan_error)
        tilt_error = float(tilt_error)
    except Exception:
        return None
    if not (math.isfinite(pan_error) and math.isfinite(tilt_error)):
        return None

    consume_monotonic_us = int(time.monotonic_ns() // 1000)
    owl_timestamp_us = getattr(tracker, "owl_timestamp_us", None)
    tracker_time_us = getattr(tracker, "tracker_time_us", None)

    sample_age_sec = None
    if owl_timestamp_us is not None:
        try:
            sample_age_sec = max(0.0, float(consume_monotonic_us - int(owl_timestamp_us)) / 1_000_000.0)
        except Exception:
            sample_age_sec = None

    tracker_processing_latency_sec = None
    if owl_timestamp_us is not None and tracker_time_us is not None:
        try:
            tracker_processing_latency_sec = max(
                0.0,
                float(int(tracker_time_us) - int(owl_timestamp_us)) / 1_000_000.0,
            )
        except Exception:
            tracker_processing_latency_sec = None

    tracker_timestamp_ms = getattr(tracker, "tracker_timestamp_ms", None)
    last_rx_time_ms = getattr(tracker, "last_rx_time_ms", None)
    stale_tracker_window_ms = int(max(1.0, float(cfg.tracking_input.stale_tracker_timeout_sec)) * 1000.0)
    timestamp_ms = tracker_timestamp_ms
    if timestamp_ms is not None:
        tracker_age_from_timestamp_ms = int(now_ms) - int(timestamp_ms)
        if tracker_age_from_timestamp_ms < -1000 or tracker_age_from_timestamp_ms > max(stale_tracker_window_ms, 250):
            timestamp_ms = last_rx_time_ms
    else:
        timestamp_ms = last_rx_time_ms

    if timestamp_ms is None and bool(cfg.tracking_input.require_tracker_timestamp):
        return None

    sample_time_sec = float((timestamp_ms or now_ms)) / 1000.0
    pan_sign = float(getattr(cfg.tracking_input, "pan_error_sign", 1.0) or 1.0)
    tilt_sign = float(getattr(cfg.tracking_input, "tilt_error_sign", 1.0) or 1.0)
    target_valid = bool(getattr(tracker, "tracker_valid", True))
    tracker_confidence = getattr(tracker, "tracker_confidence", None)

    if tracker_confidence is not None:
        try:
            if not math.isfinite(float(tracker_confidence)):
                tracker_confidence = None
        except Exception:
            tracker_confidence = None

    if target_valid:
        fallback_confidence = max(
            0.0,
            min(1.0, float(getattr(cfg.tracker_control, "default_tracker_confidence", 1.0) or 1.0)),
        )
        try:
            tracker_confidence_value = None if tracker_confidence is None else float(tracker_confidence)
        except Exception:
            tracker_confidence_value = None
        if tracker_confidence_value is None or tracker_confidence_value <= 0.0:
            tracker_confidence = fallback_confidence

    return TrackingInputSample(
        timestamp_sec=sample_time_sec,
        pan_camera_error_deg=pan_error * pan_sign,
        tilt_camera_error_deg=tilt_error * tilt_sign,
        target_valid=target_valid,
        tracker_confidence=tracker_confidence,
        pixel_error_x=getattr(tracker, "pixel_error_x", None),
        pixel_error_y=getattr(tracker, "pixel_error_y", None),
        camera_id=getattr(tracker, "tracker_camera_id", None) or getattr(tracker, "camera_id", None),
        tracker_state=getattr(tracker, "tracker_state", None) or getattr(tracker, "tracker_status", None),
        tracker_age_ms=getattr(tracker, "tracker_age_ms", None),
        bb_width_px=getattr(tracker, "tracker_bb_w", None),
        bb_height_px=getattr(tracker, "tracker_bb_h", None),
        hfov_deg=getattr(tracker, "tracker_hfov_deg", None),
        vfov_deg=getattr(tracker, "tracker_vfov_deg", None),
        owl_timestamp_us=owl_timestamp_us,
        tracker_time_us=tracker_time_us,
        consume_monotonic_us=consume_monotonic_us,
        sample_age_sec=sample_age_sec,
        tracker_processing_latency_sec=tracker_processing_latency_sec,
        raw={
            "seq": getattr(tracker, "seq", None),
            "frame_id": getattr(tracker, "tracker_frame_id", None),
            "tracker_timestamp_ms": tracker_timestamp_ms,
            "last_rx_time_ms": last_rx_time_ms,
        },
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Live tracker telemetry validity hook.")
    parser.add_argument("--duration-sec", type=float, default=120.0)
    parser.add_argument("--max-packets", type=int, default=1000000)
    parser.add_argument("--verbose", action="store_true", help="Print every packet instead of summary-only output.")
    args = parser.parse_args()

    base_dir = REPO_ROOT
    defaults_path = base_dir / "config.ultra_conservative.in"
    cfg = AppConfig.load(str(base_dir / "config.ini"), defaults_path=str(defaults_path) if defaults_path.exists() else None)
    controller = TrackingController(cfg)
    tracker = SimpleNamespace(last_rx_time_ms=None, stale=True)

    sock = _setup_socket(
        group_addr=str(cfg.tracker_telemetry.group_addr),
        port=int(cfg.tracker_telemetry.port),
        iface_ip=str(cfg.tracker_telemetry.iface).strip() or str(cfg.transport.iface).strip(),
        loopback=bool(cfg.tracker_telemetry.loopback),
    )

    print(
        f"Listening tracker telemetry on {cfg.tracker_telemetry.group_addr}:{cfg.tracker_telemetry.port} "
        f"for {args.duration_sec:.1f}s, max {args.max_packets} packets"
    )

    deadline = time.time() + max(0.1, float(args.duration_sec))
    packets = 0
    invalid = 0
    valid = 0
    sample_none = 0
    reason_counts: dict[str, int] = {}
    status_counts: dict[str, int] = {}
    sample_age_ms_values: list[int] = []
    tracker_age_ms_values: list[int] = []
    first_seq = None
    last_seq = None

    def _bump(counter: dict[str, int], key: str) -> None:
        counter[key] = counter.get(key, 0) + 1

    try:
        while time.time() < deadline and packets < int(args.max_packets):
            try:
                data, _addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            if str(payload.get("type") or "").strip() != "tracker_telemetry":
                continue

            packets += 1
            now_ms = int(time.time() * 1000)
            _apply_tracker_payload(tracker, payload, now_ms)
            seq = getattr(tracker, "seq", None)
            if first_seq is None:
                first_seq = seq
            last_seq = seq
            now_sec = float(now_ms) / 1000.0
            sample = _build_sample(cfg, tracker, now_ms)
            if sample is None:
                invalid += 1
                sample_none += 1
                _bump(reason_counts, "sample_none")
                if args.verbose:
                    print(
                        f"pkt={packets:03d} seq={seq} sample=None "
                        f"target_valid={getattr(tracker, 'tracker_valid', None)} "
                        f"pan_off={getattr(tracker, 'tracker_pan_offset_deg', None)} "
                        f"tilt_off={getattr(tracker, 'tracker_tilt_offset_deg', None)}"
                    )
                continue

            stale_tracker = controller._is_stale_tracker(sample, now_sec)
            finite_ok = controller._sample_input_finite(sample)
            bbox_ok = controller._bbox_valid(sample)
            jump_pan = controller._reject_jump("PAN", float(sample.pan_camera_error_deg))
            jump_tilt = controller._reject_jump("TILT", float(sample.tilt_camera_error_deg))
            measurement_valid = bool(sample.target_valid) and (not stale_tracker) and finite_ok and bbox_ok and (not jump_pan) and (not jump_tilt)
            if sample.sample_age_sec is not None:
                sample_age_ms_values.append(int(round(sample.sample_age_sec * 1000.0)))
            if sample.tracker_age_ms is not None:
                tracker_age_ms_values.append(int(sample.tracker_age_ms))
            status = str(sample.tracker_state or "")
            _bump(status_counts, status)

            reasons: list[str] = []
            if not bool(sample.target_valid):
                reasons.append("tracker_valid_false")
            if stale_tracker:
                reasons.append("stale_tracker")
            if not finite_ok:
                reasons.append("nonfinite")
            if not bbox_ok:
                reasons.append("bbox_invalid")
            if jump_pan:
                reasons.append("jump_pan")
            if jump_tilt:
                reasons.append("jump_tilt")
            if not reasons:
                reasons.append("ok")
            if not measurement_valid:
                invalid += 1
            else:
                valid += 1
            for reason in reasons:
                _bump(reason_counts, reason)

            if args.verbose:
                print(
                    " ".join(
                        [
                            f"pkt={packets:03d}",
                            f"seq={seq}",
                            f"frame={getattr(tracker, 'tracker_frame_id', None)}",
                            f"meas_valid={measurement_valid}",
                            f"reasons={','.join(reasons)}",
                            f"target_valid={sample.target_valid}",
                            f"tracker_age_ms={sample.tracker_age_ms}",
                            f"sample_age_ms={None if sample.sample_age_sec is None else int(round(sample.sample_age_sec * 1000.0))}",
                            f"conf={sample.tracker_confidence}",
                            f"pan_off={sample.pan_camera_error_deg:.4f}",
                            f"tilt_off={sample.tilt_camera_error_deg:.4f}",
                            f"bb={sample.bb_width_px}x{sample.bb_height_px}",
                            f"status={sample.tracker_state}",
                        ]
                    )
                )
    finally:
        sock.close()

    def _fmt_stats(values: list[int]) -> str:
        if not values:
            return "n/a"
        return f"min={min(values)} avg={sum(values)/len(values):.1f} max={max(values)}"

    reason_summary = ", ".join(
        f"{k}={v}" for k, v in sorted(reason_counts.items(), key=lambda item: (-item[1], item[0]))
    ) or "none"
    status_summary = ", ".join(
        f"{(k or '<empty>')}={v}" for k, v in sorted(status_counts.items(), key=lambda item: (-item[1], item[0]))
    ) or "none"

    print("\nSummary")
    print(f"packets={packets} valid={valid} invalid={invalid} sample_none={sample_none}")
    print(f"seq_range={first_seq}->{last_seq}")
    print(f"sample_age_ms: {_fmt_stats(sample_age_ms_values)}")
    print(f"tracker_age_ms: {_fmt_stats(tracker_age_ms_values)}")
    print(f"reasons: {reason_summary}")
    print(f"statuses: {status_summary}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
