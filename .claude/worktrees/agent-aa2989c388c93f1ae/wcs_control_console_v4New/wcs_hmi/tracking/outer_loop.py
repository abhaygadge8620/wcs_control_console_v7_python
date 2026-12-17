from __future__ import annotations

from dataclasses import dataclass
import logging
import math

from wcs_hmi.tracking.types import AxisControlOutput, TargetLOSState

log = logging.getLogger("wcs_hmi.tracking")


def _clamp(value: float, low: float, high: float) -> float:
    low_f = float(low)
    high_f = float(high)
    try:
        value_f = float(value)
    except Exception:
        value_f = 0.0
    if not math.isfinite(value_f):
        value_f = 0.0
    return max(low_f, min(high_f, value_f))


def _cfg_float(section: object, key: str, fallback: float) -> float:
    if hasattr(section, key):
        return float(getattr(section, key))
    log.warning("tracker_control.%s is missing; using compatibility fallback %.6f", key, float(fallback))
    return float(fallback)


@dataclass
class _AxisState:
    hold_active: bool = False
    ff_confidence: float = 0.0
    filtered_target_rate_deg_s: float = 0.0
    last_timestamp_sec: float | None = None
    integral_deg: float = 0.0


class VisualServoOuterLoop:
    """Single-path visual-rate controller with hysteretic hold and gain shaping."""

    def __init__(self, cfg: object) -> None:
        self._cfg = cfg
        self._pan = _AxisState()
        self._tilt = _AxisState()

    def reset(self) -> None:
        self._pan = _AxisState()
        self._tilt = _AxisState()

    def update_axis(
        self,
        axis: str,
        *,
        estimated_error: TargetLOSState,
        mount_rate_deg_s: float,
        tracker_valid: bool,
        tracker_confidence: float,
        authority_alpha: float,
    ) -> AxisControlOutput:
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        axis_state = self._pan if axis_name == "PAN" else self._tilt
        tc = self._cfg.tracker_control

        latency_sec = max(0.0, _cfg_float(tc, "resolved_latency_comp_sec", 0.0))
        last_timestamp_sec = axis_state.last_timestamp_sec
        dt_sec = max(
            1e-3,
            float(estimated_error.timestamp_sec) - float(last_timestamp_sec)
            if last_timestamp_sec is not None
            else _cfg_float(tc, "update_period_ms", 50.0) / 1000.0,
        )
        axis_state.last_timestamp_sec = float(estimated_error.timestamp_sec)
        error_deg = float(estimated_error.angle_deg)
        error_rate_deg_s = float(estimated_error.rate_deg_s)
        error_accel_deg_s2 = float(estimated_error.accel_deg_s2)

        compensated_error_deg = (
            error_deg
            + (error_rate_deg_s * latency_sec)
            + (0.5 * error_accel_deg_s2 * latency_sec * latency_sec)
        )
        compensated_error_rate_deg_s = error_rate_deg_s + (error_accel_deg_s2 * latency_sec)

        enter_hold_error = max(0.0, _cfg_float(tc, "enter_hold_error_deg", 0.12))
        exit_hold_error = max(enter_hold_error, _cfg_float(tc, "exit_hold_error_deg", 0.28))
        enter_hold_rate = max(0.0, _cfg_float(tc, "enter_hold_rate_deg_s", 0.15))
        exit_hold_rate = max(enter_hold_rate, _cfg_float(tc, "exit_hold_rate_deg_s", 0.35))

        if axis_state.hold_active:
            axis_state.hold_active = not (
                abs(compensated_error_deg) > exit_hold_error or abs(compensated_error_rate_deg_s) > exit_hold_rate
            )
        else:
            axis_state.hold_active = bool(
                tracker_valid
                and abs(compensated_error_deg) < enter_hold_error
                and abs(compensated_error_rate_deg_s) < enter_hold_rate
            )

        full_gain_error_deg = max(exit_hold_error + 1e-3, _cfg_float(tc, "full_gain_error_deg", 1.0))
        error_scale = _clamp(
            (abs(compensated_error_deg) - enter_hold_error) / max(full_gain_error_deg - enter_hold_error, 1e-6),
            0.0,
            1.0,
        )
        kp_min = _cfg_float(tc, f"{axis_name.lower()}_kp_min", 0.25)
        kp_max = _cfg_float(tc, f"{axis_name.lower()}_kp_max", 0.9)
        kd_eff = _cfg_float(tc, f"{axis_name.lower()}_kd", 0.03)
        ki_eff = max(0.0, _cfg_float(tc, f"{axis_name.lower()}_ki", 0.0))
        integral_limit_deg = max(0.0, _cfg_float(tc, f"{axis_name.lower()}_integral_limit_deg", 0.0))
        kp_eff = kp_min + (error_scale * (kp_max - kp_min))

        target_rate_deg_s = float(error_rate_deg_s) + float(mount_rate_deg_s)
        ff_filter_tau_sec = max(1e-3, _cfg_float(tc, "ff_rate_filter_tau_sec", 0.25))
        ff_filter_alpha = _clamp(dt_sec / (ff_filter_tau_sec + dt_sec), 0.0, 1.0)
        axis_state.filtered_target_rate_deg_s += ff_filter_alpha * (
            target_rate_deg_s - float(axis_state.filtered_target_rate_deg_s)
        )
        resolution_attr = f"{axis_name.lower()}_feedback_resolution_deg"
        resolution_deg = max(0.0, float(getattr(tc, resolution_attr, 0.0) or 0.0))
        quantized_motion_rate_deg_s = (resolution_deg / max(dt_sec, 1e-3)) if resolution_deg > 0.0 else 0.0
        low_speed_motion_active = abs(float(axis_state.filtered_target_rate_deg_s)) >= max(0.04, 0.45 * quantized_motion_rate_deg_s)
        ff_min_rate = max(0.0, _cfg_float(tc, "ff_min_rate_deg_s", 0.3))
        ff_full_rate = max(ff_min_rate + 1e-3, _cfg_float(tc, "ff_full_rate_deg_s", 2.0))
        ff_motion_scale = _clamp(
            (abs(axis_state.filtered_target_rate_deg_s) - ff_min_rate) / max(ff_full_rate - ff_min_rate, 1e-6),
            0.0,
            1.0,
        )
        ff_stability_rate_deg_s = max(1e-3, _cfg_float(tc, "ff_stability_rate_deg_s", 0.2))
        ff_stability_scale = _clamp(
            1.0 - (
                abs(target_rate_deg_s - float(axis_state.filtered_target_rate_deg_s))
                / ff_stability_rate_deg_s
            ),
            0.0,
            1.0,
        )
        ff_confidence_ramp_sec = max(1e-3, _cfg_float(tc, "ff_confidence_ramp_sec", 0.5))
        if tracker_valid:
            ff_confidence_target = _clamp(float(tracker_confidence), 0.0, 1.0) * ff_motion_scale * ff_stability_scale
        else:
            ff_confidence_target = 0.0
        ff_confidence_alpha = _clamp(dt_sec / ff_confidence_ramp_sec, 0.0, 1.0)
        axis_state.ff_confidence += ff_confidence_alpha * (ff_confidence_target - float(axis_state.ff_confidence))
        ff_confidence = _clamp(float(axis_state.ff_confidence), 0.0, 1.0)
        ff_gain = _cfg_float(tc, f"{axis_name.lower()}_ff_gain", 0.4)
        ff_eff = ff_gain * ff_confidence
        feedforward_rate_deg_s = ff_eff * float(axis_state.filtered_target_rate_deg_s)
        motion_lead_static_deg = max(0.0, _cfg_float(tc, "motion_lead_static_deg", 0.0))
        motion_lead_sign = 0.0
        if low_speed_motion_active:
            if float(axis_state.filtered_target_rate_deg_s) > 0.0:
                motion_lead_sign = 1.0
            elif float(axis_state.filtered_target_rate_deg_s) < 0.0:
                motion_lead_sign = -1.0
        position_feedforward_deg = motion_lead_sign * motion_lead_static_deg * ff_confidence

        desired_rate_deg_s = 0.0
        control_error_deg = compensated_error_deg + position_feedforward_deg
        if axis_state.hold_active and tracker_valid and low_speed_motion_active:
            axis_state.hold_active = False
        if tracker_valid and not axis_state.hold_active and ki_eff > 0.0 and integral_limit_deg > 0.0:
            axis_state.integral_deg = _clamp(
                float(axis_state.integral_deg) + (float(control_error_deg) * dt_sec),
                -integral_limit_deg,
                integral_limit_deg,
            )
        else:
            axis_state.integral_deg *= _clamp(1.0 - (4.0 * dt_sec), 0.0, 1.0)
        if tracker_valid and not axis_state.hold_active:
            desired_rate_deg_s = (
                (kp_eff * control_error_deg)
                + (kd_eff * compensated_error_rate_deg_s)
                + (ki_eff * float(axis_state.integral_deg))
                + feedforward_rate_deg_s
            ) * _clamp(float(authority_alpha), 0.0, 1.0)

        axis_rate_limit = float(
            getattr(
                self._cfg.tracking_trajectory,
                f"max_{axis_name.lower()}_rate_deg_s",
                getattr(tc, f"max_rate_{axis_name.lower()}_deg_s", 1.0),
            )
        )
        commanded_rate_deg_s = _clamp(desired_rate_deg_s, -axis_rate_limit, axis_rate_limit)

        return AxisControlOutput(
            commanded_rate_deg_s=float(commanded_rate_deg_s),
            commanded_accel_deg_s2=0.0,
            predicted_error_deg=float(compensated_error_deg),
            rate_error_deg_s=float(compensated_error_rate_deg_s),
            error_accel_deg_s2=float(error_accel_deg_s2),
            compensated_error_deg=float(compensated_error_deg),
            compensated_error_rate_deg_s=float(compensated_error_rate_deg_s),
            desired_rate_deg_s=float(desired_rate_deg_s),
            integral_deg=float(axis_state.integral_deg),
            saturated=abs(float(desired_rate_deg_s) - float(commanded_rate_deg_s)) > 1e-6,
            feedforward_rate_deg_s=float(feedforward_rate_deg_s),
            hold_active=bool(axis_state.hold_active or (not tracker_valid)),
            authority_alpha=float(_clamp(authority_alpha, 0.0, 1.0)),
        )
