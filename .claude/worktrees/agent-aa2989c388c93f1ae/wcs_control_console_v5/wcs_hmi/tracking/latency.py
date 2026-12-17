from __future__ import annotations

from dataclasses import dataclass

from wcs_hmi.tracking.types import PredictedLOSState, TargetLOSState


@dataclass
class LeadScaleParams:
    min_lead_scale: float
    full_lead_error_deg: float
    closing_lead_scale: float


class LatencyPredictor:
    """Predict LOS state to the command actuation instant using explicit configured latency."""

    def __init__(self, cfg: object) -> None:
        latency = cfg.tracking_latency
        self._lead_time_sec = (
            float(latency.upstream_tracker_latency_sec)
            + float(latency.processing_latency_sec)
            + float(latency.tracker_filter_latency_sec)
            + float(latency.command_transport_latency_sec)
            + float(latency.drive_response_latency_sec)
        )

    @property
    def lead_time_sec(self) -> float:
        return float(self._lead_time_sec)

    def predict(self, state: TargetLOSState, *, lead_scale: float = 1.0) -> PredictedLOSState:
        lead = max(0.0, float(self._lead_time_sec) * float(lead_scale))
        return PredictedLOSState(
            angle_deg=float(state.angle_deg) + (float(state.rate_deg_s) * lead) + (0.5 * float(state.accel_deg_s2) * lead * lead),
            rate_deg_s=float(state.rate_deg_s) + (float(state.accel_deg_s2) * lead),
            accel_deg_s2=float(state.accel_deg_s2),
            lead_time_sec=lead,
        )
