from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional


@dataclass
class TrackingInputSample:
    timestamp_sec: float
    pan_camera_error_deg: float
    tilt_camera_error_deg: float
    target_valid: bool
    tracker_confidence: Optional[float] = None
    pixel_error_x: Optional[float] = None
    pixel_error_y: Optional[float] = None
    camera_id: Optional[int] = None
    tracker_state: Optional[str] = None
    tracker_age_ms: Optional[int] = None
    tracker_transport_age_ms: Optional[int] = None
    tracker_rx_interval_ms: Optional[int] = None
    tracker_rx_fps: Optional[float] = None
    bb_width_px: Optional[int] = None
    bb_height_px: Optional[int] = None
    hfov_deg: Optional[float] = None
    vfov_deg: Optional[float] = None
    owl_timestamp_us: Optional[int] = None
    tracker_time_us: Optional[int] = None
    consume_monotonic_us: Optional[int] = None
    sample_age_sec: Optional[float] = None
    tracker_processing_latency_sec: Optional[float] = None
    wcs_processing_latency_sec: Optional[float] = None
    wcs_tx_queue_latency_sec: Optional[float] = None
    downstream_latency_sec: Optional[float] = None
    raw: Dict[str, Any] = field(default_factory=dict)


@dataclass
class MountAxisFeedback:
    angle_deg: float
    rate_deg_s: float
    timestamp_sec: float
    stale: bool = False
    timestamp_source: str = "unknown"
    timestamp_valid_for_latency: bool = False
    feedback_lcu_drv_timestamp_us: Optional[int] = None
    feedback_local_time_utc_us: Optional[int] = None
    clock_skew_est_us: Optional[int] = None


@dataclass
class TargetLOSState:
    angle_deg: float = 0.0
    rate_deg_s: float = 0.0
    accel_deg_s2: float = 0.0
    timestamp_sec: float = 0.0
    valid: bool = False
    confidence: float = 0.0
    predicted_only: bool = False


@dataclass
class PredictedLOSState:
    angle_deg: float
    rate_deg_s: float
    accel_deg_s2: float
    lead_time_sec: float


# D-12: AxisControlOutput, AxisTrajectoryState, TrackingAxisDiagnostics,
# AxisScheduledRuntime, and TrackingSchedulerDiagnostics were removed here.
# They were dataclasses from an abandoned per-axis PID design with zero
# references anywhere else in the repository (verified by repo-wide grep).
