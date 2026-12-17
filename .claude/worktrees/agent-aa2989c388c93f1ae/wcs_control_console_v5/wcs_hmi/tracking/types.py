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
    raw: Dict[str, Any] = field(default_factory=dict)


@dataclass
class MountAxisFeedback:
    angle_deg: float
    rate_deg_s: float
    timestamp_sec: float
    stale: bool = False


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
    integral_deg: float = 0.0
    saturated: bool = False
    friction_bias_applied: float = 0.0
    reanchor_to_mount: bool = False
    feedforward_rate_deg_s: float = 0.0


@dataclass
class AxisTrajectoryState:
    command_position_deg: float = 0.0
    command_velocity_deg_s: float = 0.0
    command_accel_deg_s2: float = 0.0
    timestamp_sec: float = 0.0
    initialized: bool = False


@dataclass
class TrackingAxisDiagnostics:
    axis: str
    timestamp_sec: float
    camera_error_deg: float
    raw_pan_error_deg: Optional[float]
    raw_tilt_error_deg: Optional[float]
    pan_error_sign: float
    tilt_error_sign: float
    signed_pan_error_deg: float
    signed_tilt_error_deg: float
    pixel_error_x: Optional[float]
    pixel_error_y: Optional[float]
    tracker_state: Optional[str]
    tracker_confidence_missing: bool
    actual_mount_angle_deg: float
    actual_mount_rate_deg_s: float
    los_measured_deg: float
    los_estimated_deg: float
    los_rate_estimated_deg_s: float
    los_accel_estimated_deg_s2: float
    lead_time_sec: float
    los_predicted_deg: float
    predicted_error_deg: float
    commanded_rate_deg_s: float
    commanded_accel_deg_s2: float
    command_position_deg: float
    command_velocity_deg_s: float
    command_accel_deg_s2: float
    following_error_deg: float
    tracker_confidence: Optional[float]
    target_valid: bool
    saturation_flags: str
    target_loss_state: str
    stale_tracker_input: bool
    stale_mount_feedback: bool
    scheduler_enabled: bool = False
    tracking_mode: str = TrackingMode.LEGACY_SINGLE_PROFILE.value
    active_profile_name: str = "legacy_single_profile"
    target_profile_name: str = "legacy_single_profile"
    scheduler_reason: str = ""
    vector_error_deg: float = 0.0
    vector_rate_deg_s: float = 0.0
    vector_accel_deg_s2: float = 0.0
    pan_vector_scale: float = 0.0
    tilt_vector_scale: float = 0.0
    scheduled_kp_pan: float = 0.0
    scheduled_kd_pan: float = 0.0
    scheduled_ki_pan: float = 0.0
    scheduled_kp_tilt: float = 0.0
    scheduled_kd_tilt: float = 0.0
    scheduled_ki_tilt: float = 0.0
    scheduled_ff_pan: float = 0.0
    scheduled_ff_tilt: float = 0.0
    scheduled_max_pan_rate_deg_s: float = 0.0
    scheduled_max_pan_accel_deg_s2: float = 0.0
    scheduled_max_pan_jerk_deg_s3: float = 0.0
    scheduled_max_tilt_rate_deg_s: float = 0.0
    scheduled_max_tilt_accel_deg_s2: float = 0.0
    scheduled_max_tilt_jerk_deg_s3: float = 0.0
    center_hold_allowed: bool = False
    center_hold_active: bool = False
    synchronized_dispatch: bool = False
    high_speed_enabled: bool = False
    safety_limited_reason: str = ""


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
    safety_limited_reason: str = ""
    center_hold_reason: str = ""
    center_hold_dwell_state: str = ""
    feedback_gate_state_pan: str = ""
    feedback_gate_state_tilt: str = ""
    command_dispatched_pan: bool = False
    command_dispatched_tilt: bool = False
    command_dispatch_deferred_reason: str = ""
