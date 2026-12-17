from __future__ import annotations

import logging

from wcs_hmi.tracking.types import TrackingAxisDiagnostics


class TrackingDiagnosticsLogger:
    """Rate-limited structured tracker diagnostics."""

    def __init__(self) -> None:
        self._log = logging.getLogger("wcs_hmi.tracking")
        self._last_diag_ts = 0.0

    def reset(self) -> None:
        self._last_diag_ts = 0.0

    def log_update(self, diag: TrackingAxisDiagnostics) -> None:
        ts = float(diag.timestamp_sec)
        if (ts - self._last_diag_ts) < 0.10:
            return
        self._last_diag_ts = ts
        self._log.info(
            "tracking_diag ts=%.3f tracker_valid=%s confidence=%.3f authority_alpha=%.3f "
            "measured_error_pan_deg=%.6f measured_error_tilt_deg=%.6f "
            "estimated_error_pan_deg=%.6f estimated_error_tilt_deg=%.6f "
            "estimated_error_rate_pan_deg_s=%.6f estimated_error_rate_tilt_deg_s=%.6f "
            "desired_rate_pan_deg_s=%.6f desired_rate_tilt_deg_s=%.6f "
            "shaped_rate_pan_deg_s=%.6f shaped_rate_tilt_deg_s=%.6f "
            "shaped_accel_pan_deg_s2=%.6f shaped_accel_tilt_deg_s2=%.6f "
            "shaped_jerk_pan_deg_s3=%.6f shaped_jerk_tilt_deg_s3=%.6f "
            "command_position_pan_deg=%.6f command_position_tilt_deg=%.6f "
            "actual_pan_deg=%.6f actual_tilt_deg=%.6f "
            "position_lead_pan_deg=%.6f position_lead_tilt_deg=%.6f "
            "hold_state_pan=%s hold_state_tilt=%s vector_rate=%.6f vector_accel=%.6f vector_jerk=%.6f "
            "target_loss_state=%s stale_tracker_input=%s stale_mount_feedback=%s "
            "command_reversal_count_per_sec=%.3f hold_entry_count=%d tracker_jump_reject_count=%d "
            "stale_tracker_count=%d safety_clamp_count=%d",
            ts,
            diag.tracker_valid,
            float(diag.confidence),
            float(diag.authority_alpha),
            float(diag.measured_error_pan_deg),
            float(diag.measured_error_tilt_deg),
            float(diag.estimated_error_pan_deg),
            float(diag.estimated_error_tilt_deg),
            float(diag.estimated_error_rate_pan_deg_s),
            float(diag.estimated_error_rate_tilt_deg_s),
            float(diag.desired_rate_pan_deg_s),
            float(diag.desired_rate_tilt_deg_s),
            float(diag.shaped_rate_pan_deg_s),
            float(diag.shaped_rate_tilt_deg_s),
            float(diag.shaped_accel_pan_deg_s2),
            float(diag.shaped_accel_tilt_deg_s2),
            float(diag.shaped_jerk_pan_deg_s3),
            float(diag.shaped_jerk_tilt_deg_s3),
            float(diag.command_position_pan_deg),
            float(diag.command_position_tilt_deg),
            float(diag.actual_pan_deg),
            float(diag.actual_tilt_deg),
            float(diag.position_lead_pan_deg),
            float(diag.position_lead_tilt_deg),
            diag.hold_state_pan,
            diag.hold_state_tilt,
            float(diag.vector_rate),
            float(diag.vector_accel),
            float(diag.vector_jerk),
            diag.target_loss_state or "-",
            diag.stale_tracker_input,
            diag.stale_mount_feedback,
            float(diag.command_reversal_count_per_sec),
            int(diag.hold_entry_count),
            int(diag.tracker_jump_reject_count),
            int(diag.stale_tracker_count),
            int(diag.safety_clamp_count),
        )
