from __future__ import annotations

import copy
import json
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Optional


PUBLISH_SOURCE = "main_display_tracker_tx"


def _normalize_signed_angle_deg(value: float) -> float:
    angle = float(value)
    while angle >= 360.0:
        angle -= 360.0
    while angle < -360.0:
        angle += 360.0
    while angle >= 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def _normalize_publish_mode(mode: str) -> str:
    normalized = str(mode or "").strip().lower().replace("-", "_")
    if normalized in {"cadence", "cadenced", "interpolate", "interpolated", "fixed", "fixed_rate"}:
        return "cadence"
    return "free_run"


def _snapshot_signature(tracker_snapshot) -> tuple[object, ...]:
    return (
        bool(getattr(tracker_snapshot, "active", False)),
        int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
        int(getattr(tracker_snapshot, "tracker_ret_x", 0) or 0),
        int(getattr(tracker_snapshot, "tracker_ret_y", 0) or 0),
        int(getattr(tracker_snapshot, "tracker_bb_w", 0) or 0),
        int(getattr(tracker_snapshot, "tracker_bb_h", 0) or 0),
        round(float(getattr(tracker_snapshot, "tracker_pan_offset_deg", 0.0) or 0.0), 6),
        round(float(getattr(tracker_snapshot, "tracker_tilt_offset_deg", 0.0) or 0.0), 6),
        getattr(tracker_snapshot, "tracker_valid", None),
        getattr(tracker_snapshot, "tracker_status", None),
        getattr(tracker_snapshot, "tracker_frame_id", None),
        int(getattr(tracker_snapshot, "camera_timestamp_us", 0) or getattr(tracker_snapshot, "owl_timestamp_us", 0) or 0),
    )


@dataclass
class TrackerTelemetryPublisher:
    group_ip: str
    port: int
    ttl: int = 1
    iface: str = ""
    loopback: bool = True
    enabled: bool = True
    publish_mode: str = "free_run"
    publish_cadence_hz: float = 50.0

    def __post_init__(self) -> None:
        self.ttl = min(max(0, int(self.ttl)), 255)
        self.publish_mode = _normalize_publish_mode(self.publish_mode)
        self.publish_cadence_hz = max(0.5, float(self.publish_cadence_hz))
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, self.ttl)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(self.loopback) else 0)
        iface = str(self.iface or "").strip()
        if iface:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface))
        self._sock = sock
        self._seq = 1
        self._camera_skew_samples_us = deque(maxlen=120)
        self._camera_skew_estimate_us = 0
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._latest_snapshot = None
        self._latest_snapshot_monotonic = 0.0
        self._last_submit_signature = None
        self._last_emitted_signature = None
        self._interp_from_pan_deg = 0.0
        self._interp_from_tilt_deg = 0.0
        self._interp_to_pan_deg = 0.0
        self._interp_to_tilt_deg = 0.0
        self._interp_start_monotonic = 0.0
        self._interp_duration_sec = 0.0
        self._last_emitted_pan_deg: Optional[float] = None
        self._last_emitted_tilt_deg: Optional[float] = None
        self._worker_thread = None
        if self.publish_mode == "cadence":
            self._worker_thread = threading.Thread(target=self._worker_loop, daemon=True)
            self._worker_thread.start()

    def close(self) -> None:
        self._stop_event.set()
        self._wake_event.set()
        if self._worker_thread is not None:
            self._worker_thread.join(timeout=1.0)
            self._worker_thread = None
        try:
            self._sock.close()
        except Exception:
            pass

    def _clone_snapshot(self, tracker_snapshot):
        return copy.deepcopy(tracker_snapshot)

    def _prepare_for_send(self, tracker_snapshot) -> tuple[dict, int]:
        if not self.enabled:
            return {}, 0
        camera_timestamp_us = int(
            getattr(tracker_snapshot, "camera_timestamp_us", 0)
            or getattr(tracker_snapshot, "owl_timestamp_us", 0)
            or 0
        )
        tracker_time_us = time.monotonic_ns() // 1000
        if camera_timestamp_us > 0:
            observed_skew_us = int(tracker_time_us) - int(camera_timestamp_us)
            self._camera_skew_samples_us.append(int(observed_skew_us))
            camera_skew_estimate_us = min(self._camera_skew_samples_us)
            object.__setattr__(self, "_camera_skew_estimate_us", int(camera_skew_estimate_us))
            aligned_camera_time_us = int(camera_timestamp_us) + int(camera_skew_estimate_us)
            trk_latency_us = max(0, int(tracker_time_us) - int(aligned_camera_time_us))
        else:
            camera_skew_estimate_us = int(getattr(self, "_camera_skew_estimate_us", 0) or 0)
            trk_latency_us = 0
        try:
            setattr(tracker_snapshot, "owl_timestamp_us", int(camera_timestamp_us))
            setattr(tracker_snapshot, "camera_timestamp_us", int(camera_timestamp_us))
            setattr(tracker_snapshot, "tracker_time_us", int(tracker_time_us))
            setattr(tracker_snapshot, "trk_latency_us", int(trk_latency_us))
        except Exception:
            pass

        payload = {
            "type": "tracker_telemetry",
            "seq": int(self._seq),
            "camera_id": int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
            "source": PUBLISH_SOURCE,
            "owl_timestamp_us": int(camera_timestamp_us),
            "tracker_time_us": int(tracker_time_us),
            "trk_latency_us": int(trk_latency_us),
            "tracker_enable_mode": 1 if bool(getattr(tracker_snapshot, "active", False)) else 0,
            "tracker_ret_x": int(getattr(tracker_snapshot, "tracker_ret_x", 0) or 0),
            "tracker_ret_y": int(getattr(tracker_snapshot, "tracker_ret_y", 0) or 0),
            "tracker_bb_w": int(getattr(tracker_snapshot, "tracker_bb_w", 0) or 0),
            "tracker_bb_h": int(getattr(tracker_snapshot, "tracker_bb_h", 0) or 0),
            "tracker_pan_err": int(getattr(tracker_snapshot, "tracker_pan_err", 0) or 0),
            "tracker_tilt_err": int(getattr(tracker_snapshot, "tracker_tilt_err", 0) or 0),
            "track_cam_id": int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
            "track_mode": 1 if bool(getattr(tracker_snapshot, "active", False)) else 0,
            "track_type": 0,
            "detection_mode": 0,
            "pan_deg": _normalize_signed_angle_deg(float(getattr(tracker_snapshot, "pan_deg", 0.0) or 0.0)),
            "tilt_deg": _normalize_signed_angle_deg(float(getattr(tracker_snapshot, "tilt_deg", 0.0) or 0.0)),
            "tracker_pan_offset_deg": float(getattr(tracker_snapshot, "tracker_pan_offset_deg", 0.0) or 0.0),
            "tracker_tilt_offset_deg": float(getattr(tracker_snapshot, "tracker_tilt_offset_deg", 0.0) or 0.0),
            "thermal_ret_x": int(getattr(tracker_snapshot, "thermal_ret_x", 0) or 0),
            "thermal_ret_y": int(getattr(tracker_snapshot, "thermal_ret_y", 0) or 0),
            "thermal_fov_deg": float(getattr(tracker_snapshot, "thermal_fov_deg", 0.0) or 0.0),
            "low_light_ret_x": int(getattr(tracker_snapshot, "low_light_ret_x", 0) or 0),
            "low_light_ret_y": int(getattr(tracker_snapshot, "low_light_ret_y", 0) or 0),
            "low_light_fov_deg": float(getattr(tracker_snapshot, "low_light_fov_deg", 0.0) or 0.0),
            "day_ret_x": int(getattr(tracker_snapshot, "day_ret_x", 0) or 0),
            "day_ret_y": int(getattr(tracker_snapshot, "day_ret_y", 0) or 0),
            "day_fov_deg": float(getattr(tracker_snapshot, "day_fov_deg", 0.0) or 0.0),
        }
        optional_fields = {
            "camera_timestamp_us": int(camera_timestamp_us) if camera_timestamp_us > 0 else None,
            "camera_skew_estimate_us": int(camera_skew_estimate_us) if camera_timestamp_us > 0 else None,
            "tracker_valid": getattr(tracker_snapshot, "tracker_valid", None),
            "tracker_status": getattr(tracker_snapshot, "tracker_status", None),
            "tracker_age_ms": getattr(tracker_snapshot, "tracker_age_ms", None),
            "tracker_frame_id": getattr(tracker_snapshot, "tracker_frame_id", None),
            "tracker_confidence": getattr(tracker_snapshot, "tracker_confidence", None),
            "tracker_camera_id": getattr(tracker_snapshot, "tracker_camera_id", None),
            "tracker_camera_key": getattr(tracker_snapshot, "tracker_camera_key", None),
            "tracker_hfov_deg": getattr(tracker_snapshot, "tracker_hfov_deg", None),
            "tracker_vfov_deg": getattr(tracker_snapshot, "tracker_vfov_deg", None),
            "tracker_pixel_dx": getattr(tracker_snapshot, "tracker_pixel_dx", None),
            "tracker_pixel_dy": getattr(tracker_snapshot, "tracker_pixel_dy", None),
            "tracker_raw_pan_offset_deg": getattr(tracker_snapshot, "tracker_raw_pan_offset_deg", None),
            "tracker_raw_tilt_offset_deg": getattr(tracker_snapshot, "tracker_raw_tilt_offset_deg", None),
            "tracker_publish_reason": getattr(tracker_snapshot, "tracker_publish_reason", None),
        }
        for key, value in optional_fields.items():
            if value is not None:
                payload[key] = value
        return payload, int(tracker_time_us)

    def _send_snapshot(self, tracker_snapshot) -> bool:
        payload, _tracker_time_us = self._prepare_for_send(tracker_snapshot)
        if not payload:
            return False

        try:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(data, (self.group_ip, int(self.port)))
            self._seq = int(self._seq) + 1
            return True
        except OSError:
            return False

    def _update_interpolation_locked(self, tracker_snapshot, now_monotonic: float, signature: tuple[object, ...]) -> None:
        pan_target = float(getattr(tracker_snapshot, "tracker_pan_offset_deg", 0.0) or 0.0)
        tilt_target = float(getattr(tracker_snapshot, "tracker_tilt_offset_deg", 0.0) or 0.0)

        if self._last_emitted_pan_deg is not None and self._last_emitted_tilt_deg is not None:
            from_pan = float(self._last_emitted_pan_deg)
            from_tilt = float(self._last_emitted_tilt_deg)
        elif self._latest_snapshot is not None:
            from_pan = float(getattr(self._latest_snapshot, "tracker_pan_offset_deg", 0.0) or 0.0)
            from_tilt = float(getattr(self._latest_snapshot, "tracker_tilt_offset_deg", 0.0) or 0.0)
        else:
            from_pan = pan_target
            from_tilt = tilt_target

        duration_sec = 1.0 / max(0.5, float(self.publish_cadence_hz))
        if self._latest_snapshot_monotonic > 0.0 and self._last_submit_signature is not None and signature != self._last_submit_signature:
            duration_sec = max(duration_sec, max(0.0, now_monotonic - float(self._latest_snapshot_monotonic)))

        self._interp_from_pan_deg = from_pan
        self._interp_from_tilt_deg = from_tilt
        self._interp_to_pan_deg = pan_target
        self._interp_to_tilt_deg = tilt_target
        self._interp_start_monotonic = now_monotonic
        self._interp_duration_sec = max(0.0, duration_sec)

    def _build_cadence_snapshot(self, now_monotonic: float):
        with self._lock:
            if self._latest_snapshot is None:
                return None
            snapshot = self._clone_snapshot(self._latest_snapshot)
            submit_age_ms = max(0, int(round((now_monotonic - float(self._latest_snapshot_monotonic)) * 1000.0)))
            if getattr(snapshot, "tracker_age_ms", None) is not None:
                try:
                    snapshot.tracker_age_ms = int(max(0, int(snapshot.tracker_age_ms) + submit_age_ms))
                except Exception:
                    pass
            if self._interp_duration_sec <= 1e-6:
                alpha = 1.0
            else:
                alpha = min(1.0, max(0.0, (now_monotonic - float(self._interp_start_monotonic)) / float(self._interp_duration_sec)))
            snapshot.tracker_pan_offset_deg = float(self._interp_from_pan_deg) + (
                float(self._interp_to_pan_deg) - float(self._interp_from_pan_deg)
            ) * alpha
            snapshot.tracker_tilt_offset_deg = float(self._interp_from_tilt_deg) + (
                float(self._interp_to_tilt_deg) - float(self._interp_from_tilt_deg)
            ) * alpha
            self._last_emitted_pan_deg = float(snapshot.tracker_pan_offset_deg)
            self._last_emitted_tilt_deg = float(snapshot.tracker_tilt_offset_deg)
            return snapshot

    def _worker_loop(self) -> None:
        period_sec = 1.0 / max(0.5, float(self.publish_cadence_hz))
        while not self._stop_event.is_set():
            now_monotonic = time.monotonic()
            snapshot = self._build_cadence_snapshot(now_monotonic)
            if snapshot is not None:
                self._send_snapshot(snapshot)
            self._wake_event.wait(timeout=period_sec)
            self._wake_event.clear()

    def publish(self, tracker_snapshot) -> bool:
        if not self.enabled:
            return False
        submit_monotonic = time.monotonic()
        snapshot = self._clone_snapshot(tracker_snapshot)
        signature = _snapshot_signature(snapshot)

        if self.publish_mode == "free_run":
            with self._lock:
                self._latest_snapshot = snapshot
                self._latest_snapshot_monotonic = submit_monotonic
                if signature == self._last_emitted_signature:
                    return False
                self._last_emitted_signature = signature
                self._last_submit_signature = signature
            return self._send_snapshot(snapshot)

        with self._lock:
            self._update_interpolation_locked(snapshot, submit_monotonic, signature)
            self._latest_snapshot = snapshot
            self._latest_snapshot_monotonic = submit_monotonic
            self._last_submit_signature = signature
        self._wake_event.set()
        return True
