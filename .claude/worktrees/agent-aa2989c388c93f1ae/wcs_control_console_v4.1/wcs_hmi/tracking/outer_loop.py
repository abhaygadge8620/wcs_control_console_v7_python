from __future__ import annotations

from dataclasses import dataclass

from wcs_hmi.tracking.types import AxisControlOutput, MountAxisFeedback, PredictedLOSState


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


@dataclass
class _AxisGains:
    kp: float
    kd: float
    ki: float


class _AxisLoop:
    def __init__(self, gains: _AxisGains, integral_limit_deg: float) -> None:
        self._gains = gains
        self._integral_limit_deg = float(integral_limit_deg)
        self._integral = 0.0

    def reset(self) -> None:
        self._integral = 0.0

    def update(
        self,
        *,
        predicted: PredictedLOSState,
        mount: MountAxisFeedback,
        dt_sec: float,
        allow_integral: bool,
        gain_scale: float,
        friction_bias_deg_s: float,
        feedforward_scale: float,
    ) -> AxisControlOutput:
        predicted_error = float(predicted.angle_deg) - float(mount.angle_deg)
        ff_scale = _clamp(float(feedforward_scale), 0.0, 1.0)
        effective_rate = float(predicted.rate_deg_s) * ff_scale
        effective_accel = float(predicted.accel_deg_s2) * ff_scale
        rate_error = effective_rate - float(mount.rate_deg_s)
        if allow_integral and self._gains.ki > 0.0:
            self._integral += predicted_error * max(float(dt_sec), 1e-3)
            self._integral = _clamp(self._integral, -self._integral_limit_deg, self._integral_limit_deg)
        elif not allow_integral:
            self._integral = 0.0

        kp = self._gains.kp * float(gain_scale)
        kd = self._gains.kd * float(gain_scale)
        ki = self._gains.ki * float(gain_scale)
        commanded_rate = (
            effective_rate
            + (kp * predicted_error)
            + (kd * rate_error)
            + (ki * self._integral)
            + float(friction_bias_deg_s)
        )
        commanded_accel = effective_accel + (kp * rate_error)
        return AxisControlOutput(
            commanded_rate_deg_s=commanded_rate,
            commanded_accel_deg_s2=commanded_accel,
            predicted_error_deg=predicted_error,
            rate_error_deg_s=rate_error,
            integral_deg=float(self._integral),
            friction_bias_applied=float(friction_bias_deg_s),
        )


class VisualServoOuterLoop:
    """Closed outer loop: predicted LOS plus actual mount feedback yields commanded rate."""

    def __init__(self, cfg: object) -> None:
        outer = cfg.tracking_outer_loop
        self._pan = _AxisLoop(
            _AxisGains(kp=float(outer.kp_pan), kd=float(outer.kd_pan), ki=float(outer.ki_pan)),
            integral_limit_deg=float(outer.integral_limit_deg),
        )
        self._tilt = _AxisLoop(
            _AxisGains(kp=float(outer.kp_tilt), kd=float(outer.kd_tilt), ki=float(outer.ki_tilt)),
            integral_limit_deg=float(outer.integral_limit_deg),
        )

    def reset(self) -> None:
        self._pan.reset()
        self._tilt.reset()

    def update_axis(
        self,
        axis: str,
        *,
        predicted: PredictedLOSState,
        mount: MountAxisFeedback,
        dt_sec: float,
        allow_integral: bool,
        gain_scale: float,
        friction_bias_deg_s: float,
        feedforward_scale: float,
    ) -> AxisControlOutput:
        loop = self._pan if str(axis).upper() == "PAN" else self._tilt
        return loop.update(
            predicted=predicted,
            mount=mount,
            dt_sec=float(dt_sec),
            allow_integral=bool(allow_integral),
            gain_scale=float(gain_scale),
            friction_bias_deg_s=float(friction_bias_deg_s),
            feedforward_scale=float(feedforward_scale),
        )
