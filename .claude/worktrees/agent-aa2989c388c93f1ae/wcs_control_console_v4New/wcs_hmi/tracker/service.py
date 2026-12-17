from __future__ import annotations

"""Legacy compatibility helpers for tracker state.

Automatic target tracking no longer uses this file's adaptive error-derivative
control path. The runtime now routes angular tracker errors through the
`wcs_hmi.tracking` package, where LOS is reconstructed from mount feedback plus
camera angular error before prediction and command generation.
"""

from dataclasses import dataclass, field
import logging
from typing import Optional

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.latency import LatencyPredictor

log = logging.getLogger("wcs_hmi.tracker.service")


CAMERA_DAY = "DAY"
CAMERA_LOW_LIGHT = "LOW_LIGHT"
CAMERA_THERMAL = "THERMAL"

TRACK_CAM_ID_TO_CAMERA = {
    1: CAMERA_THERMAL,
    2: CAMERA_LOW_LIGHT,
    3: CAMERA_DAY,
}

_INVALID_TRACKER_STATUSES = {
    "LOST",
    "INVALID",
    "STALE",
    "CAMERA_SWITCH",
    "CAMERA_CHANGED",
    "SWITCHING",
}


@dataclass
class TrackerCommand:
    pan_target_deg: Optional[float] = None
    tilt_target_deg: Optional[float] = None
    enabled: bool = False
    track_valid: bool = False
    hold_position: bool = False
    reason: str = ""


@dataclass
class _AxisRuntime:
    filtered_error_deg: float = 0.0
    filtered_velocity_deg_s: float = 0.0
    last_error_deg: Optional[float] = None
    last_error_time_ms: Optional[int] = None
    in_deadband: bool = True
    last_feedback_deg: Optional[float] = None
    last_feedback_ms: Optional[int] = None
    last_command_target_deg: Optional[float] = None
    last_command_ms: Optional[int] = None
    command_feedback_deg: Optional[float] = None
    command_feedback_ms: Optional[int] = None
    waiting_for_feedback: bool = False


@dataclass
class _TrackerRuntime:
    pan: _AxisRuntime = field(default_factory=_AxisRuntime)
    tilt: _AxisRuntime = field(default_factory=_AxisRuntime)


class TrackerController:
    TRACKER_TOGGLE_BUTTON_ID = 6

    def __init__(self, cfg: object | None = None) -> None:
        self._enabled = False
        self._last_reason = "TRACKER DISABLED"
        self._runtime = _TrackerRuntime()
        self.apply_settings_from_config(cfg)

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def last_reason(self) -> str:
        return str(self._last_reason or "")

    def apply_settings_from_config(self, cfg: object | None) -> None:
        tracker_cfg = getattr(cfg, "tracker_control", None) if cfg is not None else None
        tracker_tel_cfg = getattr(cfg, "tracker_telemetry", None) if cfg is not None else None
        self._deadband_pan_deg = max(0.0, _safe_float(getattr(tracker_cfg, "deadband_pan_deg", 0.05), 0.05))
        self._deadband_tilt_deg = max(0.0, _safe_float(getattr(tracker_cfg, "deadband_tilt_deg", 0.05), 0.05))
        self._release_deadband_pan_deg = max(
            self._deadband_pan_deg,
            _safe_float(getattr(tracker_cfg, "release_deadband_pan_deg", 0.10), 0.10),
        )
        self._release_deadband_tilt_deg = max(
            self._deadband_tilt_deg,
            _safe_float(getattr(tracker_cfg, "release_deadband_tilt_deg", 0.10), 0.10),
        )
        self._min_command_delta_deg = max(
            0.0,
            _safe_float(getattr(tracker_cfg, "min_command_delta_deg", 0.02), 0.02),
        )
        self._min_feedback_delta_deg = max(
            0.0,
            _safe_float(getattr(tracker_cfg, "min_feedback_delta_deg", 0.01), 0.01),
        )
        self._feedback_timeout_ms = max(0, _safe_int(getattr(tracker_cfg, "feedback_timeout_ms", 750), 750))
        self._max_step_pan_deg = max(0.01, _safe_float(getattr(tracker_cfg, "max_step_pan_deg", 1.5), 1.5))
        self._max_step_tilt_deg = max(0.01, _safe_float(getattr(tracker_cfg, "max_step_tilt_deg", 1.0), 1.0))
        self._max_rate_pan_deg_s = max(0.01, _safe_float(getattr(tracker_cfg, "max_rate_pan_deg_s", 12.0), 12.0))
        self._max_rate_tilt_deg_s = max(0.01, _safe_float(getattr(tracker_cfg, "max_rate_tilt_deg_s", 8.0), 8.0))
        self._ff_gain_pan = _safe_float(getattr(tracker_cfg, "ff_gain_pan", 1.0), 1.0)
        self._ff_gain_tilt = _safe_float(getattr(tracker_cfg, "ff_gain_tilt", 1.0), 1.0)
        self._velocity_filter_alpha = _clamp(_safe_float(getattr(tracker_cfg, "velocity_filter_alpha", 0.35), 0.35), 0.0, 1.0)
        self._error_filter_alpha = _clamp(_safe_float(getattr(tracker_cfg, "error_filter_alpha", 0.40), 0.40), 0.0, 1.0)
        configured_prediction_lookahead_s = (
            max(0, _safe_int(getattr(tracker_cfg, "prediction_lookahead_ms", 150), 150)) / 1000.0
        )
        unified_latency_lead_s = float(LatencyPredictor(cfg).lead_time_sec()) if cfg is not None else 0.0
        if unified_latency_lead_s > 0.0:
            self._prediction_lookahead_s = 0.0
            if configured_prediction_lookahead_s > 0.0:
                log.info(
                    "Legacy tracker prediction lookahead disabled (configured=%.1fms) because unified visual-rate latency lead is active at %.1fms.",
                    configured_prediction_lookahead_s * 1000.0,
                    unified_latency_lead_s * 1000.0,
                )
        else:
            self._prediction_lookahead_s = configured_prediction_lookahead_s
        self._require_feedback_advance = bool(getattr(tracker_cfg, "require_feedback_advance", True))
        self._tracker_max_age_ms = max(
            0,
            _safe_int(getattr(tracker_tel_cfg, "staleness_ms", 0), 0),
        )

    def set_toggle_button_state(self, pressed: bool) -> None:
        if not bool(pressed):
            return
        self._enabled = not self._enabled
        self._last_reason = "TRACKER WAIT" if self._enabled else "TRACKER SLEW DISABLED"
        if not self._enabled:
            self._reset_runtime()

    def disable(self, reason: str = "TRACKER SLEW DISABLED") -> None:
        self._enabled = False
        self._last_reason = str(reason or "TRACKER SLEW DISABLED")
        self._reset_runtime()

    def reset_motion_state(self, reason: str = "") -> None:
        if reason:
            self._last_reason = str(reason)
        self._reset_runtime()

    def note_command_sent(self, pan_cmd_deg: Optional[float], tilt_cmd_deg: Optional[float]) -> None:
        self._note_axis_command(self._runtime.pan, pan_cmd_deg)
        self._note_axis_command(self._runtime.tilt, tilt_cmd_deg)

    def preview_target(
        self,
        *,
        axis: str,
        tracker_state: object,
        actual_deg: Optional[float],
        actual_velocity_deg_s: Optional[float],
        drive_cfg: object,
    ) -> Optional[float]:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT") or actual_deg is None:
            return None
        error_deg = self._read_tracker_error_deg(axis_name, tracker_state)
        if error_deg is None:
            return None
        return self._desired_target_for_axis(
            axis_name=axis_name,
            actual_deg=float(actual_deg),
            error_deg=float(error_deg),
            actual_velocity_deg_s=actual_velocity_deg_s,
            drive_cfg=drive_cfg,
            runtime=self._axis_runtime(axis_name),
            now_ms=None,
            update_filters=False,
        )

    def update(
        self,
        *,
        now_ms: int,
        tracker_state: object,
        pan_actual_deg: Optional[float],
        tilt_actual_deg: Optional[float],
        pan_actual_velocity_deg_s: Optional[float],
        tilt_actual_velocity_deg_s: Optional[float],
        pan_feedback_ms: Optional[int],
        tilt_feedback_ms: Optional[int],
        pan_drive_cfg: object,
        tilt_drive_cfg: object,
    ) -> TrackerCommand:
        if not self._enabled:
            return TrackerCommand(enabled=False, track_valid=False, hold_position=False, reason="TRACKER SLEW DISABLED")
        if not self._has_valid_track(tracker_state):
            self._last_reason = "TRACK LOST"
            self._clear_feedback_wait()
            return TrackerCommand(enabled=True, track_valid=False, hold_position=True, reason="TRACK LOST")
        if pan_actual_deg is None or tilt_actual_deg is None:
            self._last_reason = "TRACKER FEEDBACK INVALID"
            return TrackerCommand(enabled=True, track_valid=False, hold_position=True, reason="TRACKER FEEDBACK INVALID")

        self._update_feedback_snapshot("PAN", pan_actual_deg, pan_feedback_ms)
        self._update_feedback_snapshot("TILT", tilt_actual_deg, tilt_feedback_ms)

        if self._require_feedback_advance and not self._feedback_ready_for_next_command(now_ms):
            self._last_reason = "TRACKER WAIT"
            return TrackerCommand(enabled=True, track_valid=False, hold_position=False, reason="TRACKER WAIT")

        pan_error_deg = self._read_tracker_error_deg("PAN", tracker_state)
        tilt_error_deg = self._read_tracker_error_deg("TILT", tracker_state)
        if pan_error_deg is None or tilt_error_deg is None:
            self._enabled = False
            self._last_reason = "TRACKER ANGLES INVALID"
            self._reset_runtime()
            return TrackerCommand(enabled=False, track_valid=False, hold_position=True, reason="TRACKER ANGLES INVALID")

        pan_target_deg = self._desired_target_for_axis(
            axis_name="PAN",
            actual_deg=float(pan_actual_deg),
            error_deg=float(pan_error_deg),
            actual_velocity_deg_s=pan_actual_velocity_deg_s,
            drive_cfg=pan_drive_cfg,
            runtime=self._runtime.pan,
            now_ms=now_ms,
            update_filters=True,
        )
        tilt_target_deg = self._desired_target_for_axis(
            axis_name="TILT",
            actual_deg=float(tilt_actual_deg),
            error_deg=float(tilt_error_deg),
            actual_velocity_deg_s=tilt_actual_velocity_deg_s,
            drive_cfg=tilt_drive_cfg,
            runtime=self._runtime.tilt,
            now_ms=now_ms,
            update_filters=True,
        )

        if self._targets_below_send_threshold(pan_target_deg, tilt_target_deg):
            self._last_reason = "TRACKER WAIT"
            return TrackerCommand(
                pan_target_deg=float(pan_target_deg),
                tilt_target_deg=float(tilt_target_deg),
                enabled=True,
                track_valid=False,
                hold_position=False,
                reason="TRACKER WAIT",
            )
        if self._targets_hold_current_position(
            pan_target_deg=pan_target_deg,
            tilt_target_deg=tilt_target_deg,
            pan_actual_deg=float(pan_actual_deg),
            tilt_actual_deg=float(tilt_actual_deg),
        ):
            self._last_reason = "TRACKER WAIT"
            return TrackerCommand(
                pan_target_deg=float(pan_target_deg),
                tilt_target_deg=float(tilt_target_deg),
                enabled=True,
                track_valid=False,
                hold_position=False,
                reason="TRACKER WAIT",
            )

        self._last_reason = "TRACKING"
        return TrackerCommand(
            pan_target_deg=float(pan_target_deg),
            tilt_target_deg=float(tilt_target_deg),
            enabled=True,
            track_valid=True,
            hold_position=False,
            reason="TRACKING",
        )

    def _has_valid_track(self, tracker_state: object) -> bool:
        if not self._enabled:
            return False
        if bool(getattr(tracker_state, "stale", True)):
            return False
        if getattr(tracker_state, "tracker_valid", None) is False:
            return False
        status = self._normalized_tracker_status(getattr(tracker_state, "tracker_status", None))
        if status in _INVALID_TRACKER_STATUSES:
            return False
        tracker_age_ms = _safe_int(getattr(tracker_state, "tracker_age_ms", None), None)
        if tracker_age_ms is not None and self._tracker_max_age_ms > 0 and int(tracker_age_ms) > int(self._tracker_max_age_ms):
            return False
        enable_mode = _safe_int(getattr(tracker_state, "tracker_enable_mode", None), 0) or 0
        if enable_mode == 0:
            return False
        return self._read_tracker_error_deg("PAN", tracker_state) is not None and self._read_tracker_error_deg(
            "TILT", tracker_state
        ) is not None

    def _normalized_tracker_status(self, value: object) -> str:
        raw = str(value or "").strip().upper()
        return raw.replace("-", "_").replace(" ", "_")

    def _feedback_ready_for_next_command(self, now_ms: int) -> bool:
        return self._feedback_ready_for_axis(self._runtime.pan, now_ms) and self._feedback_ready_for_axis(
            self._runtime.tilt, now_ms
        )

    def _feedback_ready_for_axis(self, runtime: _AxisRuntime, now_ms: int) -> bool:
        if not runtime.waiting_for_feedback:
            return True
        current_ms = runtime.last_feedback_ms
        command_ms = runtime.command_feedback_ms
        current_deg = runtime.last_feedback_deg
        command_deg = runtime.command_feedback_deg
        feedback_advanced = False
        if current_ms is not None and command_ms is not None and int(current_ms) > int(command_ms):
            feedback_advanced = True
        elif current_deg is not None and command_deg is not None:
            feedback_advanced = abs(float(current_deg) - float(command_deg)) >= self._min_feedback_delta_deg
        if feedback_advanced:
            runtime.waiting_for_feedback = False
            runtime.command_feedback_ms = current_ms
            runtime.command_feedback_deg = current_deg
            return True
        if runtime.last_command_ms is not None and (int(now_ms) - int(runtime.last_command_ms)) > self._feedback_timeout_ms:
            runtime.waiting_for_feedback = False
            runtime.command_feedback_ms = current_ms
            runtime.command_feedback_deg = current_deg
            return True
        return False

    def _desired_target_for_axis(
        self,
        *,
        axis_name: str,
        actual_deg: float,
        error_deg: float,
        actual_velocity_deg_s: Optional[float],
        drive_cfg: object,
        runtime: _AxisRuntime,
        now_ms: Optional[int],
        update_filters: bool,
    ) -> float:
        if update_filters and now_ms is not None:
            filtered_error_deg = self._update_filtered_error(runtime, error_deg)
            filtered_velocity_deg_s = self._update_filtered_velocity(runtime, error_deg, now_ms)
        else:
            filtered_error_deg = float(error_deg if runtime.last_error_time_ms is None else runtime.filtered_error_deg)
            filtered_velocity_deg_s = float(runtime.filtered_velocity_deg_s)
        shaped_error_deg = self._apply_deadband(
            axis_name=axis_name,
            runtime=runtime,
            error_deg=filtered_error_deg,
            update_state=update_filters,
        )
        desired_target_deg = float(actual_deg) + float(shaped_error_deg)
        actual_velocity = _safe_float(actual_velocity_deg_s, 0.0) or 0.0
        estimated_target_velocity_deg_s = float(actual_velocity) + float(filtered_velocity_deg_s)
        desired_target_deg += (
            estimated_target_velocity_deg_s * self._prediction_lookahead_s * self._ff_gain(axis_name)
        )
        if axis_name == "PAN":
            desired_target_deg = wrap_m180_180(desired_target_deg)
        desired_target_deg = _clamp(
            desired_target_deg,
            float(getattr(drive_cfg, "min_deg", desired_target_deg)),
            float(getattr(drive_cfg, "max_deg", desired_target_deg)),
        )
        if update_filters:
            desired_target_deg = self._limit_target_step(axis_name, runtime, desired_target_deg, now_ms=now_ms)
        return float(desired_target_deg)

    def _update_filtered_error(self, runtime: _AxisRuntime, error_deg: float) -> float:
        if runtime.last_error_deg is None:
            runtime.filtered_error_deg = float(error_deg)
        else:
            alpha = self._error_filter_alpha
            runtime.filtered_error_deg = (alpha * float(error_deg)) + ((1.0 - alpha) * float(runtime.filtered_error_deg))
        return float(runtime.filtered_error_deg)

    def _update_filtered_velocity(self, runtime: _AxisRuntime, error_deg: float, now_ms: int) -> float:
        raw_velocity = 0.0
        if runtime.last_error_deg is not None and runtime.last_error_time_ms is not None:
            dt_ms = max(1, int(now_ms) - int(runtime.last_error_time_ms))
            raw_velocity = (float(error_deg) - float(runtime.last_error_deg)) / (float(dt_ms) / 1000.0)
        alpha = self._velocity_filter_alpha
        runtime.filtered_velocity_deg_s = (alpha * raw_velocity) + ((1.0 - alpha) * float(runtime.filtered_velocity_deg_s))
        runtime.last_error_deg = float(error_deg)
        runtime.last_error_time_ms = int(now_ms)
        return float(runtime.filtered_velocity_deg_s)

    def _apply_deadband(self, *, axis_name: str, runtime: _AxisRuntime, error_deg: float, update_state: bool) -> float:
        deadband_deg = self._deadband(axis_name)
        release_deadband_deg = self._release_deadband(axis_name)
        abs_error_deg = abs(float(error_deg))
        in_deadband = bool(runtime.in_deadband)
        if in_deadband and abs_error_deg <= release_deadband_deg:
            if update_state:
                runtime.in_deadband = True
            return 0.0
        if (not in_deadband) and abs_error_deg <= deadband_deg:
            if update_state:
                runtime.in_deadband = True
            return 0.0
        if update_state:
            runtime.in_deadband = False
        return float(error_deg)

    def _limit_target_step(
        self,
        axis_name: str,
        runtime: _AxisRuntime,
        desired_target_deg: float,
        *,
        now_ms: Optional[int] = None,
    ) -> float:
        previous_target = runtime.last_command_target_deg
        if previous_target is None or runtime.last_command_ms is None:
            return float(desired_target_deg)
        reference_ms = runtime.last_feedback_ms
        if reference_ms is None or int(reference_ms) <= int(runtime.last_command_ms):
            reference_ms = now_ms if now_ms is not None else runtime.last_command_ms
        dt_s = max(0.001, (float(reference_ms) - float(runtime.last_command_ms)) / 1000.0)
        max_step_deg = min(self._max_step(axis_name), self._max_rate(axis_name) * dt_s)
        if max_step_deg <= 0.0:
            max_step_deg = self._max_step(axis_name)
        delta_deg = float(desired_target_deg) - float(previous_target)
        if axis_name == "PAN":
            delta_deg = wrap_m180_180(delta_deg)
        delta_deg = _clamp(delta_deg, -max_step_deg, max_step_deg)
        limited_target = float(previous_target) + float(delta_deg)
        if axis_name == "PAN":
            limited_target = wrap_m180_180(limited_target)
        return float(limited_target)

    def _targets_below_send_threshold(self, pan_target_deg: float, tilt_target_deg: float) -> bool:
        pan_small = self._target_delta_below_threshold(self._runtime.pan.last_command_target_deg, pan_target_deg)
        tilt_small = self._target_delta_below_threshold(self._runtime.tilt.last_command_target_deg, tilt_target_deg)
        return pan_small and tilt_small

    def _target_delta_below_threshold(self, previous_target_deg: Optional[float], next_target_deg: float) -> bool:
        if previous_target_deg is None:
            return False
        delta_deg = float(next_target_deg) - float(previous_target_deg)
        delta_deg = wrap_m180_180(delta_deg)
        return abs(delta_deg) < self._min_command_delta_deg

    def _targets_hold_current_position(
        self,
        *,
        pan_target_deg: float,
        tilt_target_deg: float,
        pan_actual_deg: float,
        tilt_actual_deg: float,
    ) -> bool:
        pan_delta = abs(float(pan_target_deg) - float(pan_actual_deg))
        tilt_delta = abs(float(tilt_target_deg) - float(tilt_actual_deg))
        return pan_delta < self._min_command_delta_deg and tilt_delta < self._min_command_delta_deg

    def _note_axis_command(self, runtime: _AxisRuntime, target_deg: Optional[float]) -> None:
        if target_deg is None:
            return
        previous_target = runtime.last_command_target_deg
        if previous_target is not None:
            delta_deg = wrap_m180_180(float(target_deg) - float(previous_target))
            if abs(delta_deg) < self._min_command_delta_deg:
                return
        runtime.last_command_target_deg = float(target_deg)
        runtime.last_command_ms = int(runtime.last_feedback_ms or runtime.last_command_ms or 0)
        runtime.command_feedback_deg = runtime.last_feedback_deg
        runtime.command_feedback_ms = runtime.last_feedback_ms
        runtime.waiting_for_feedback = True

    def _update_feedback_snapshot(self, axis_name: str, actual_deg: Optional[float], feedback_ms: Optional[int]) -> None:
        runtime = self._axis_runtime(axis_name)
        runtime.last_feedback_deg = None if actual_deg is None else float(actual_deg)
        runtime.last_feedback_ms = None if feedback_ms is None else int(feedback_ms)

    def _read_tracker_error_deg(self, axis_name: str, tracker_state: object) -> Optional[float]:
        attr_name = "tracker_pan_offset_deg" if axis_name == "PAN" else "tracker_tilt_offset_deg"
        return _safe_float(getattr(tracker_state, attr_name, None), None)

    def _axis_runtime(self, axis_name: str) -> _AxisRuntime:
        return self._runtime.pan if axis_name == "PAN" else self._runtime.tilt

    def _deadband(self, axis_name: str) -> float:
        return self._deadband_pan_deg if axis_name == "PAN" else self._deadband_tilt_deg

    def _release_deadband(self, axis_name: str) -> float:
        return self._release_deadband_pan_deg if axis_name == "PAN" else self._release_deadband_tilt_deg

    def _max_step(self, axis_name: str) -> float:
        return self._max_step_pan_deg if axis_name == "PAN" else self._max_step_tilt_deg

    def _max_rate(self, axis_name: str) -> float:
        return self._max_rate_pan_deg_s if axis_name == "PAN" else self._max_rate_tilt_deg_s

    def _ff_gain(self, axis_name: str) -> float:
        return self._ff_gain_pan if axis_name == "PAN" else self._ff_gain_tilt

    def _clear_feedback_wait(self) -> None:
        self._runtime.pan.waiting_for_feedback = False
        self._runtime.tilt.waiting_for_feedback = False

    def _reset_runtime(self) -> None:
        self._runtime = _TrackerRuntime()


def _safe_float(value: object, default: Optional[float]) -> Optional[float]:
    try:
        if value is None:
            return default
        return float(value)
    except Exception:
        return default


def _safe_int(value: object, default: Optional[int]) -> Optional[int]:
    try:
        if value is None:
            return default
        return int(value)
    except Exception:
        return default


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(float(lower), min(float(upper), float(value)))





