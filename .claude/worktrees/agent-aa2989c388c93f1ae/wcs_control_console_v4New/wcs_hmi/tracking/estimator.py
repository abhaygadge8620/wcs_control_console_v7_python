from __future__ import annotations

from dataclasses import dataclass
import logging
import math

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.profiles import AxisEstimatorParams
from wcs_hmi.tracking.types import TargetLOSState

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


def _is_finite(value: float) -> bool:
    try:
        return math.isfinite(float(value))
    except Exception:
        return False


@dataclass
class _AxisParams:
    axis: str
    alpha: float
    beta: float
    gamma: float
    min_dt_sec: float
    max_dt_sec: float
    measurement_jump_reject_deg: float
    max_abs_rate_deg_s: float
    max_abs_accel_deg_s2: float


class _AxisEstimator:
    def __init__(self, params: _AxisParams) -> None:
        self._params = params
        self._state = TargetLOSState()
        self._last_measurement_deg: float | None = None
        self._last_measurement_time_sec: float | None = None

    @property
    def state(self) -> TargetLOSState:
        return TargetLOSState(**self._state.__dict__)

    def reset(self) -> None:
        self._state = TargetLOSState()
        self._last_measurement_deg = None
        self._last_measurement_time_sec = None

    def initialize(
        self,
        measurement_deg: float,
        timestamp_sec: float,
        confidence: float,
        measured_rate_deg_s: float = 0.0,
    ) -> TargetLOSState:
        if not (_is_finite(measurement_deg) and _is_finite(timestamp_sec) and _is_finite(confidence) and _is_finite(measured_rate_deg_s)):
            log.warning(
                "Rejecting non-finite estimator initialize input on %s: measurement=%r timestamp=%r confidence=%r rate=%r",
                self._params.axis,
                measurement_deg,
                timestamp_sec,
                confidence,
                measured_rate_deg_s,
            )
            return self.state
        self._state = TargetLOSState(
            angle_deg=float(measurement_deg),
            rate_deg_s=_clamp(float(measured_rate_deg_s), -self._params.max_abs_rate_deg_s, self._params.max_abs_rate_deg_s),
            accel_deg_s2=0.0,
            timestamp_sec=float(timestamp_sec),
            valid=True,
            confidence=float(confidence),
            predicted_only=False,
        )
        self._last_measurement_deg = float(measurement_deg)
        self._last_measurement_time_sec = float(timestamp_sec)
        return self.state

    def predict_only(self, timestamp_sec: float, confidence: float, decay_tau_sec: float) -> TargetLOSState:
        if not self._state.valid:
            return self.state
        dt = self._bounded_dt(timestamp_sec)
        self._predict(dt)
        decay = 0.0 if decay_tau_sec <= 0.0 else _clamp(dt / max(decay_tau_sec, 1e-6), 0.0, 1.0)
        self._state.rate_deg_s *= 1.0 - decay
        self._state.accel_deg_s2 *= 1.0 - max(decay, 0.5 * decay)
        self._state.timestamp_sec = float(timestamp_sec)
        self._state.confidence = float(confidence)
        self._state.predicted_only = True
        return self.state

    def update(
        self,
        *,
        measurement_deg: float,
        timestamp_sec: float,
        confidence: float,
        allow_measurement: bool,
        measured_rate_deg_s: float,
        params: AxisEstimatorParams | None = None,
    ) -> TargetLOSState:
        if not (_is_finite(measurement_deg) and _is_finite(timestamp_sec) and _is_finite(confidence) and _is_finite(measured_rate_deg_s)):
            log.warning(
                "Rejecting non-finite estimator update input on %s: measurement=%r timestamp=%r confidence=%r rate=%r",
                self._params.axis,
                measurement_deg,
                timestamp_sec,
                confidence,
                measured_rate_deg_s,
            )
            if self._state.valid and _is_finite(timestamp_sec):
                return self.predict_only(
                    timestamp_sec=float(timestamp_sec),
                    confidence=0.0,
                    decay_tau_sec=max(self._params.max_dt_sec, self._params.min_dt_sec),
                )
            return self.state
        if params is not None:
            self._params.alpha = float(params.alpha)
            self._params.beta = float(params.beta)
            self._params.gamma = float(params.gamma)
            self._params.measurement_jump_reject_deg = float(params.measurement_jump_reject_deg)
            self._params.min_dt_sec = float(params.min_dt_sec)
            self._params.max_dt_sec = float(params.max_dt_sec)
        if not self._state.valid:
            return self.initialize(
                measurement_deg,
                timestamp_sec,
                confidence,
                measured_rate_deg_s=measured_rate_deg_s,
            )

        dt = self._bounded_dt(timestamp_sec)
        self._predict(dt)
        residual = self._measurement_delta(float(measurement_deg), float(self._state.angle_deg))
        if allow_measurement and abs(residual) > self._params.measurement_jump_reject_deg:
            # If the estimator drifts far enough that the live LOS measurement
            # looks like a "jump", re-anchor to measurement instead of
            # free-running indefinitely on stale internal state.
            return self.initialize(
                measurement_deg,
                timestamp_sec,
                confidence,
                measured_rate_deg_s=measured_rate_deg_s,
            )
        if allow_measurement:
            dt_safe = max(dt, self._params.min_dt_sec)
            measured_rate = self._measured_rate(float(measurement_deg), dt_safe, float(measured_rate_deg_s))
            measured_accel = _clamp(
                (float(measured_rate) - float(self._state.rate_deg_s)) / dt_safe,
                -self._params.max_abs_accel_deg_s2,
                self._params.max_abs_accel_deg_s2,
            )
            self._state.angle_deg += self._params.alpha * residual
            self._state.rate_deg_s += self._params.beta * (float(measured_rate) - float(self._state.rate_deg_s))
            self._state.accel_deg_s2 += self._params.gamma * (float(measured_accel) - float(self._state.accel_deg_s2))
            self._state.predicted_only = False
            self._last_measurement_deg = float(measurement_deg)
            self._last_measurement_time_sec = float(timestamp_sec)
        else:
            self._state.predicted_only = True
        self._clamp_state()
        self._state.timestamp_sec = float(timestamp_sec)
        self._state.valid = True
        self._state.confidence = float(confidence)
        return self.state

    def _predict(self, dt: float) -> None:
        self._state.angle_deg += (self._state.rate_deg_s * dt) + (0.5 * self._state.accel_deg_s2 * dt * dt)
        self._state.rate_deg_s += self._state.accel_deg_s2 * dt
        self._clamp_state()

    def _measurement_delta(self, measurement_deg: float, reference_deg: float) -> float:
        delta = float(measurement_deg) - float(reference_deg)
        if self._params.axis == "PAN":
            return wrap_m180_180(delta)
        return delta

    def _measured_rate(self, measurement_deg: float, dt_sec: float, fallback_rate_deg_s: float) -> float:
        if self._last_measurement_deg is None or self._last_measurement_time_sec is None:
            return _clamp(
                float(fallback_rate_deg_s),
                -self._params.max_abs_rate_deg_s,
                self._params.max_abs_rate_deg_s,
            )
        raw_dt = max(float(dt_sec), self._params.min_dt_sec)
        delta = self._measurement_delta(float(measurement_deg), float(self._last_measurement_deg))
        return _clamp(
            float(delta) / raw_dt,
            -self._params.max_abs_rate_deg_s,
            self._params.max_abs_rate_deg_s,
        )

    def _clamp_state(self) -> None:
        self._state.rate_deg_s = _clamp(
            float(self._state.rate_deg_s),
            -self._params.max_abs_rate_deg_s,
            self._params.max_abs_rate_deg_s,
        )
        self._state.accel_deg_s2 = _clamp(
            float(self._state.accel_deg_s2),
            -self._params.max_abs_accel_deg_s2,
            self._params.max_abs_accel_deg_s2,
        )

    def _bounded_dt(self, timestamp_sec: float) -> float:
        raw_dt = float(timestamp_sec) - float(self._state.timestamp_sec)
        if raw_dt <= 0.0:
            return self._params.min_dt_sec
        return _clamp(raw_dt, self._params.min_dt_sec, self._params.max_dt_sec)


class TargetLOSEstimator:
    """Per-axis alpha-beta-gamma estimator driven by LOS measurements, not raw camera error."""

    def __init__(self, cfg: object) -> None:
        est = cfg.tracking_estimator
        traj = cfg.tracking_trajectory
        self._pan = _AxisEstimator(
            _AxisParams(
                axis="PAN",
                alpha=float(est.alpha_pan),
                beta=float(est.beta_pan),
                gamma=float(est.gamma_pan),
                min_dt_sec=float(est.min_dt_sec),
                max_dt_sec=float(est.max_dt_sec),
                measurement_jump_reject_deg=float(est.measurement_jump_reject_deg),
                max_abs_rate_deg_s=max(40.0, float(traj.max_pan_rate_deg_s) * 4.0),
                max_abs_accel_deg_s2=max(80.0, float(traj.max_pan_accel_deg_s2) * 8.0),
            )
        )
        self._tilt = _AxisEstimator(
            _AxisParams(
                axis="TILT",
                alpha=float(est.alpha_tilt),
                beta=float(est.beta_tilt),
                gamma=float(est.gamma_tilt),
                min_dt_sec=float(est.min_dt_sec),
                max_dt_sec=float(est.max_dt_sec),
                measurement_jump_reject_deg=float(est.measurement_jump_reject_deg),
                max_abs_rate_deg_s=max(40.0, float(traj.max_tilt_rate_deg_s) * 4.0),
                max_abs_accel_deg_s2=max(80.0, float(traj.max_tilt_accel_deg_s2) * 8.0),
            )
        )

    def reset(self) -> None:
        self._pan.reset()
        self._tilt.reset()

    def update_axis(
        self,
        axis: str,
        *,
        measurement_deg: float,
        timestamp_sec: float,
        confidence: float,
        allow_measurement: bool,
        measured_rate_deg_s: float = 0.0,
        params: AxisEstimatorParams | None = None,
    ) -> TargetLOSState:
        estimator = self._pan if str(axis).upper() == "PAN" else self._tilt
        return estimator.update(
            measurement_deg=float(measurement_deg),
            timestamp_sec=float(timestamp_sec),
            confidence=float(confidence),
            allow_measurement=bool(allow_measurement),
            measured_rate_deg_s=float(measured_rate_deg_s),
            params=params,
        )

    def predict_axis(self, axis: str, *, timestamp_sec: float, confidence: float, decay_tau_sec: float) -> TargetLOSState:
        estimator = self._pan if str(axis).upper() == "PAN" else self._tilt
        return estimator.predict_only(
            timestamp_sec=float(timestamp_sec),
            confidence=float(confidence),
            decay_tau_sec=float(decay_tau_sec),
        )
