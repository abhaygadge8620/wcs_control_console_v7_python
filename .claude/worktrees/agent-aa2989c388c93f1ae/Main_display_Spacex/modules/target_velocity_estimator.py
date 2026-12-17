from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional


@dataclass(frozen=True)
class TargetVelocityEstimate:
    pan_deg_per_sec: Optional[float]
    tilt_deg_per_sec: Optional[float]
    valid: bool


class TargetVelocityEstimator:
    def __init__(
        self,
        *,
        window_ms: float = 600.0,
        min_samples: int = 3,
    ) -> None:
        self._window_ms = max(120.0, float(window_ms))
        self._min_samples = max(2, int(min_samples))
        self._pan_samples: Deque[tuple[float, float]] = deque()
        self._tilt_samples: Deque[tuple[float, float]] = deque()
        self._last_pan_unwrapped_deg: Optional[float] = None

    def reset(self) -> None:
        self._pan_samples.clear()
        self._tilt_samples.clear()
        self._last_pan_unwrapped_deg = None

    def _unwrap_pan_deg(self, pan_deg: float) -> float:
        value = float(pan_deg)
        previous = self._last_pan_unwrapped_deg
        if previous is None:
            self._last_pan_unwrapped_deg = value
            return value
        while (value - previous) >= 180.0:
            value -= 360.0
        while (value - previous) < -180.0:
            value += 360.0
        self._last_pan_unwrapped_deg = value
        return value

    def _trim(self, samples: Deque[tuple[float, float]], now_ms: float) -> None:
        min_time_ms = float(now_ms) - self._window_ms
        while samples and samples[0][0] < min_time_ms:
            samples.popleft()

    @staticmethod
    def _slope_deg_per_sec(samples: Deque[tuple[float, float]]) -> Optional[float]:
        count = len(samples)
        if count < 2:
            return None
        t0 = float(samples[0][0])
        xs = [(float(sample_time_ms) - t0) / 1000.0 for sample_time_ms, _ in samples]
        ys = [float(sample_value) for _, sample_value in samples]
        mean_x = sum(xs) / count
        mean_y = sum(ys) / count
        variance_x = sum((x - mean_x) * (x - mean_x) for x in xs)
        if variance_x <= 1e-9:
            return None
        covariance = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys))
        return covariance / variance_x

    def update(
        self,
        *,
        now_ms: float,
        absolute_pan_deg: float,
        absolute_tilt_deg: float,
        valid: bool,
    ) -> TargetVelocityEstimate:
        if not bool(valid):
            self.reset()
            return TargetVelocityEstimate(None, None, False)

        sample_time_ms = float(now_ms)
        pan_unwrapped_deg = self._unwrap_pan_deg(absolute_pan_deg)
        tilt_deg = float(absolute_tilt_deg)
        self._pan_samples.append((sample_time_ms, pan_unwrapped_deg))
        self._tilt_samples.append((sample_time_ms, tilt_deg))
        self._trim(self._pan_samples, sample_time_ms)
        self._trim(self._tilt_samples, sample_time_ms)

        if len(self._pan_samples) < self._min_samples or len(self._tilt_samples) < self._min_samples:
            return TargetVelocityEstimate(None, None, False)

        pan_velocity = self._slope_deg_per_sec(self._pan_samples)
        tilt_velocity = self._slope_deg_per_sec(self._tilt_samples)
        if pan_velocity is None or tilt_velocity is None:
            return TargetVelocityEstimate(None, None, False)

        return TargetVelocityEstimate(
            pan_deg_per_sec=float(pan_velocity),
            tilt_deg_per_sec=float(tilt_velocity),
            valid=True,
        )
