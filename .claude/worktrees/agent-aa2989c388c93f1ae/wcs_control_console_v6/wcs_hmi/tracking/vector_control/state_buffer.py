from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from wcs_hmi.tracking.types import TrackingInputSample


@dataclass
class SourceEstimate:
    sample: TrackingInputSample
    pan_rate_deg_s: float
    tilt_rate_deg_s: float


class TrackerStateBuffer:
    def __init__(self) -> None:
        self._latest: Optional[TrackingInputSample] = None
        self._prev: Optional[TrackingInputSample] = None
        self._pan_rate_deg_s: float = 0.0
        self._tilt_rate_deg_s: float = 0.0

    def reset(self) -> None:
        self._latest = None
        self._prev = None
        self._pan_rate_deg_s = 0.0
        self._tilt_rate_deg_s = 0.0

    def push(self, sample: TrackingInputSample) -> SourceEstimate:
        prev = self._latest
        self._prev = prev
        self._latest = sample
        pan_rate = self._pan_rate_deg_s
        tilt_rate = self._tilt_rate_deg_s
        if prev is not None:
            dt = max(1e-6, float(sample.timestamp_sec) - float(prev.timestamp_sec))
            raw_pan_rate = (float(sample.pan_camera_error_deg) - float(prev.pan_camera_error_deg)) / dt
            raw_tilt_rate = (float(sample.tilt_camera_error_deg) - float(prev.tilt_camera_error_deg)) / dt
            # The offset compensator consumes this error-rate directly. Smooth it
            # so single-frame tracker noise does not create command target jumps.
            tau_sec = 0.15
            alpha = max(0.0, min(1.0, dt / (tau_sec + dt)))
            pan_rate = ((1.0 - alpha) * self._pan_rate_deg_s) + (alpha * raw_pan_rate)
            tilt_rate = ((1.0 - alpha) * self._tilt_rate_deg_s) + (alpha * raw_tilt_rate)
        self._pan_rate_deg_s = float(pan_rate)
        self._tilt_rate_deg_s = float(tilt_rate)
        return SourceEstimate(sample=sample, pan_rate_deg_s=pan_rate, tilt_rate_deg_s=tilt_rate)

    @property
    def latest(self) -> Optional[TrackingInputSample]:
        return self._latest
