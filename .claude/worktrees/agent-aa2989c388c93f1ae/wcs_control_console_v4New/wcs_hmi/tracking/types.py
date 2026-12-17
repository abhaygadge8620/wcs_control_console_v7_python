from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional

from wcs_hmi.tracking.profiles import ScheduledTrackingState, TrackingMode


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


@dataclass
class AxisControlOutput:
    commanded_rate_deg_s: float = 0.0
    commanded_accel_deg_s2: float = 0.0
    predicted_error_deg: float = 0.0
    rate_error_deg_s: float = 0.0
    error_accel_deg_s2: float = 0.0
    compensated_error_deg: float = 0.0
    compensated_error_rate_deg_s: float = 0.0
    desired_rate_deg_s: float = 0.0
    integral_deg: float = 0.0
    saturated: bool = False
    friction_bias_applied: float = 0.0
    reanchor_to_mount: bool = False
    feedforward_rate_deg_s: float = 0.0
    hold_active: bool = False
    authority_alpha: float = 0.0


@dataclass
class AxisTrajectoryState:
    command_position_deg: float = 0.0
    command_velocity_deg_s: float = 0.0
    command_accel_deg_s2: float = 0.0
    command_jerk_deg_s3: float = 0.0
    timestamp_sec: float = 0.0
    initialized: bool = False


@dataclass
class TrackingAxisDiagnostics:
    timestamp_sec: float
    tracker_valid: bool
    confidence: float
    authority_alpha: float
    measured_error_pan_deg: float
    measured_error_tilt_deg: float
    estimated_error_pan_deg: float
    estimated_error_tilt_deg: float
    estimated_error_rate_pan_deg_s: float
    estimated_error_rate_tilt_deg_s: float
    desired_rate_pan_deg_s: float
    desired_rate_tilt_deg_s: float
    shaped_rate_pan_deg_s: float
    shaped_rate_tilt_deg_s: float
    shaped_accel_pan_deg_s2: float
    shaped_accel_tilt_deg_s2: float
    shaped_jerk_pan_deg_s3: float
    shaped_jerk_tilt_deg_s3: float
    command_position_pan_deg: float
    command_position_tilt_deg: float
    actual_pan_deg: float
    actual_tilt_deg: float
    position_lead_pan_deg: float
    position_lead_tilt_deg: float
    hold_state_pan: bool
    hold_state_tilt: bool
    vector_rate: float
    vector_accel: float
    vector_jerk: float
    target_loss_state: str = ""
    stale_tracker_input: bool = False
    stale_mount_feedback: bool = False
    tracker_jump_reject_count: int = 0
    stale_tracker_count: int = 0
    safety_clamp_count: int = 0
    hold_entry_count: int = 0
    command_reversal_count_per_sec: float = 0.0


@dataclass
class AxisScheduledRuntime:
    gains_kp: float
    gains_kd: float
    gains_ki: float
    ff_rate_scale: float
    max_rate_deg_s: float
    max_accel_deg_s2: float
    max_jerk_deg_s3: float


@dataclass
class TrackingSchedulerDiagnostics:
    scheduler_state: ScheduledTrackingState
    active_mode: str = ""
    active_profile_name: str = ""
    safety_limited_reason: str = ""
    center_hold_reason: str = ""
    center_hold_dwell_state: str = ""
    feedback_gate_state_pan: str = ""
    feedback_gate_state_tilt: str = ""
    command_dispatched_pan: bool = False
    command_dispatched_tilt: bool = False
    command_dispatch_deferred_reason: str = ""
