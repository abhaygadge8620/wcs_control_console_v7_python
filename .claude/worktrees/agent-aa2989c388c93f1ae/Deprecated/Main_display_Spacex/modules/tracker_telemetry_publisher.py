from __future__ import annotations

import json
import socket
from dataclasses import dataclass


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


@dataclass(frozen=True)
class TrackerTelemetryPublisher:
    group_ip: str
    port: int
    ttl: int = 1
    enabled: bool = True

    def __post_init__(self) -> None:
        ttl = min(max(0, int(self.ttl)), 255)
        object.__setattr__(self, "ttl", ttl)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, ttl)
        object.__setattr__(self, "_sock", sock)
        object.__setattr__(self, "_seq", 1)

    def close(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass

    def publish(self, tracker_snapshot) -> bool:
        if not self.enabled:
            return False

        payload = {
            "type": "tracker_telemetry",
            "seq": int(self._seq),
            "camera_id": int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
            "source": PUBLISH_SOURCE,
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

        try:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(data, (self.group_ip, int(self.port)))
            object.__setattr__(self, "_seq", int(self._seq) + 1)
            return True
        except OSError:
            return False
