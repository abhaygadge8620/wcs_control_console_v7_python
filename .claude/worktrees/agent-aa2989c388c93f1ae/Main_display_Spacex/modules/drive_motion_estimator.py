import time
from dataclasses import dataclass
from typing import Optional

from modules.multicast_telemetry import TelemetrySnapshot


def _normalize_signed_angle_deg(angle_deg: float) -> float:
    angle = float(angle_deg)
    while angle >= 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


@dataclass
class _AxisFilter:
    wrap: bool = False
    initialized: bool = False
    position: float = 0.0
    velocity: float = 0.0
    last_filter_ms: Optional[float] = None
    last_measurement_ms: Optional[float] = None
    last_input_updated_ms: Optional[float] = None

    def reset(self, measurement: float, now_ms: float, updated_ms: float) -> None:
        self.initialized = True
        self.position = float(measurement)
        self.velocity = 0.0
        self.last_filter_ms = float(now_ms)
        self.last_measurement_ms = float(now_ms)
        self.last_input_updated_ms = float(updated_ms)

    def _clamp_dt(self, dt_s: float) -> float:
        return min(0.15, max(0.005, float(dt_s)))

    def _unwrap_measurement(self, measurement: float) -> float:
        value = float(measurement)
        if not self.wrap or not self.initialized:
            return value
        while (value - self.position) >= 180.0:
            value -= 360.0
        while (value - self.position) < -180.0:
            value += 360.0
        return value

    def _predict(self, now_ms: float, velocity_damping: float) -> None:
        if not self.initialized or self.last_filter_ms is None:
            return
        dt_s = self._clamp_dt((float(now_ms) - float(self.last_filter_ms)) / 1000.0)
        self.velocity *= max(0.0, min(1.0, float(velocity_damping)))
        self.position += self.velocity * dt_s
        self.last_filter_ms = float(now_ms)

    def update(
        self,
        measurement: float,
        *,
        updated_ms: float,
        now_ms: float,
        hold_prediction_ms: float,
        alpha: float,
        beta: float,
    ) -> float:
        measurement_value = self._unwrap_measurement(measurement)
        if not self.initialized or updated_ms <= 0.0:
            self.reset(measurement_value, now_ms, updated_ms)
            return self.output()

        if self.last_input_updated_ms is not None and float(updated_ms) == float(self.last_input_updated_ms):
            if self.last_measurement_ms is not None and (float(now_ms) - float(self.last_measurement_ms)) > float(hold_prediction_ms):
                self.velocity = 0.0
                self.last_filter_ms = float(now_ms)
                return self.output()
            self._predict(now_ms, velocity_damping=0.92)
            return self.output()

        dt_s = self._clamp_dt((float(now_ms) - float(self.last_filter_ms or now_ms)) / 1000.0)
        self._predict(now_ms, velocity_damping=0.96)
        innovation = measurement_value - self.position
        self.position += float(alpha) * innovation
        if dt_s > 1e-6:
            self.velocity += (float(beta) * innovation) / dt_s
        self.last_filter_ms = float(now_ms)
        self.last_measurement_ms = float(now_ms)
        self.last_input_updated_ms = float(updated_ms)
        return self.output()

    def output(self) -> float:
        if self.wrap:
            return _normalize_signed_angle_deg(self.position)
        return float(self.position)


class DriveMotionEstimator:
    def __init__(
        self,
        *,
        hold_prediction_ms: float = 180.0,
        alpha: float = 0.60,
        beta: float = 0.12,
    ) -> None:
        self._pan = _AxisFilter(wrap=True)
        self._tilt = _AxisFilter(wrap=False)
        self._hold_prediction_ms = float(hold_prediction_ms)
        self._alpha = float(alpha)
        self._beta = float(beta)

    def reset(self) -> None:
        self._pan = _AxisFilter(wrap=True)
        self._tilt = _AxisFilter(wrap=False)

    def update(self, snapshot: TelemetrySnapshot, now_ms: Optional[float] = None) -> tuple[float, float]:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        updated_ms = float(getattr(snapshot, "updated_ms", 0.0) or 0.0)
        pan_deg = self._pan.update(
            float(getattr(snapshot, "pan_deg", 0.0) or 0.0),
            updated_ms=updated_ms,
            now_ms=float(now_ms),
            hold_prediction_ms=self._hold_prediction_ms,
            alpha=self._alpha,
            beta=self._beta,
        )
        tilt_deg = self._tilt.update(
            float(getattr(snapshot, "tilt_deg", 0.0) or 0.0),
            updated_ms=updated_ms,
            now_ms=float(now_ms),
            hold_prediction_ms=self._hold_prediction_ms,
            alpha=self._alpha,
            beta=self._beta,
        )
        return pan_deg, tilt_deg
