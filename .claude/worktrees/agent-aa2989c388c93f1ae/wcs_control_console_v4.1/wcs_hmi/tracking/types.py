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
