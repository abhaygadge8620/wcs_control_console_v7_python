from __future__ import annotations

import logging

from wcs_hmi.tracking.types import TrackingAxisDiagnostics


class TrackingDiagnosticsLogger:
    """Emit one structured log line per axis per control update for tuning."""

    def __init__(self) -> None:
        self._log = logging.getLogger("wcs_hmi.tracking")

    def log_axis(self, diag: TrackingAxisDiagnostics) -> None:
        self._log.info(
            "tracking_update ts=%.3f axis=%s camera_error_deg=%.6f raw_pan_error_deg=%s raw_tilt_error_deg=%s "
            "pan_error_sign=%.3f tilt_error_sign=%.3f signed_pan_error_deg=%.6f signed_tilt_error_deg=%.6f "
            "pixel_error_x=%s pixel_error_y=%s tracker_state=%s tracker_confidence_missing=%s "
            "actual_mount_angle_deg=%.6f "
            "actual_mount_rate_deg_s=%.6f los_measured_deg=%.6f los_estimated_deg=%.6f "
            "los_rate_estimated_deg_s=%.6f los_accel_estimated_deg_s2=%.6f lead_time_sec=%.6f "
            "los_predicted_deg=%.6f predicted_error_deg=%.6f commanded_rate_deg_s=%.6f "
            "commanded_accel_deg_s2=%.6f command_position_deg=%.6f command_velocity_deg_s=%.6f "
            "command_accel_deg_s2=%.6f following_error_deg=%.6f tracker_confidence=%s target_valid=%s "
            "saturation_flags=%s target_loss_state=%s stale_tracker_input=%s stale_mount_feedback=%s",
            float(diag.timestamp_sec),
            diag.axis,
            float(diag.camera_error_deg),
            "-" if diag.raw_pan_error_deg is None else f"{float(diag.raw_pan_error_deg):.6f}",
            "-" if diag.raw_tilt_error_deg is None else f"{float(diag.raw_tilt_error_deg):.6f}",
            float(diag.pan_error_sign),
            float(diag.tilt_error_sign),
            float(diag.signed_pan_error_deg),
            float(diag.signed_tilt_error_deg),
            "-" if diag.pixel_error_x is None else f"{float(diag.pixel_error_x):.3f}",
            "-" if diag.pixel_error_y is None else f"{float(diag.pixel_error_y):.3f}",
            diag.tracker_state or "-",
            diag.tracker_confidence_missing,
            float(diag.actual_mount_angle_deg),
            float(diag.actual_mount_rate_deg_s),
            float(diag.los_measured_deg),
            float(diag.los_estimated_deg),
            float(diag.los_rate_estimated_deg_s),
            float(diag.los_accel_estimated_deg_s2),
            float(diag.lead_time_sec),
            float(diag.los_predicted_deg),
            float(diag.predicted_error_deg),
            float(diag.commanded_rate_deg_s),
            float(diag.commanded_accel_deg_s2),
            float(diag.command_position_deg),
            float(diag.command_velocity_deg_s),
            float(diag.command_accel_deg_s2),
            float(diag.following_error_deg),
            "-" if diag.tracker_confidence is None else f"{float(diag.tracker_confidence):.3f}",
            diag.target_valid,
            diag.saturation_flags,
            diag.target_loss_state,
            diag.stale_tracker_input,
            diag.stale_mount_feedback,
        )
