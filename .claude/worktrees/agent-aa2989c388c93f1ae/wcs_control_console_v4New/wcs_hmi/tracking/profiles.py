from __future__ import annotations

from dataclasses import dataclass, fields
from enum import Enum


class TrackingMode(str, Enum):
    DISABLED = "DISABLED"
    TRACK = "TRACK"
    HOLD = "HOLD"
    LOST = "LOST"
    FAULT = "FAULT"
    VISUAL_RATE_TRAJECTORY = "VISUAL_RATE_TRAJECTORY"
    LEGACY_SINGLE_PROFILE = "LEGACY_SINGLE_PROFILE"
    STATIC_ACQUIRE = "STATIC_ACQUIRE"
    STATIC_SETTLE = "STATIC_SETTLE"
    STATIC_HOLD = "STATIC_HOLD"
    DYNAMIC_0_7 = "DYNAMIC_0_7"
    DYNAMIC_7_15 = "DYNAMIC_7_15"
    DYNAMIC_15_40 = "DYNAMIC_15_40"
    REVERSAL_CURVED = "REVERSAL_CURVED"
    PREDICT_HOLD = "PREDICT_HOLD"
    DIVERGING = "DIVERGING"
    MANUAL_OVERRIDE = "MANUAL_OVERRIDE"
    SAFE_LIMITED_TRACK = "SAFE_LIMITED_TRACK"


@dataclass
class AxisOuterLoopGains:
    kp: float
    kd: float
    ki: float
    integral_limit_deg: float
    disable_integral_on_saturation: bool


@dataclass
class AxisEstimatorParams:
    alpha: float
    beta: float
    gamma: float
    measurement_jump_reject_deg: float
    min_dt_sec: float
    max_dt_sec: float


@dataclass
class AxisTrajectoryLimits:
    max_rate_deg_s: float
    max_accel_deg_s2: float
    max_jerk_deg_s3: float
    max_following_error_deg: float


@dataclass
class TrackingProfile:
    name: str
    mode: TrackingMode
    enabled: bool
    alpha_pan: float
    beta_pan: float
    gamma_pan: float
    alpha_tilt: float
    beta_tilt: float
    gamma_tilt: float
    measurement_jump_reject_deg: float
    kp_pan: float
    kd_pan: float
    ki_pan: float
    kp_tilt: float
    kd_tilt: float
    ki_tilt: float
    integral_limit_deg: float
    disable_integral_on_saturation: bool
    ff_rate_scale_pan: float
    ff_rate_scale_tilt: float
    closing_ff_rate_scale: float
    reversal_ff_rate_scale: float
    max_pan_rate_deg_s: float
    max_pan_accel_deg_s2: float
    max_pan_jerk_deg_s3: float
    max_tilt_rate_deg_s: float
    max_tilt_accel_deg_s2: float
    max_tilt_jerk_deg_s3: float
    max_following_error_deg: float
    vector_coordination_enabled: bool
    max_vector_rate_deg_s: float
    max_vector_accel_deg_s2: float
    max_vector_jerk_deg_s3: float
    synchronized_dispatch: bool
    min_lead_scale: float
    full_lead_error_deg: float
    closing_lead_scale: float
    center_hold_allowed: bool
    profile_scale: float
    jerk_scale: float
    high_speed_requires_enable: bool = False

    def axis_gains(self, axis: str) -> AxisOuterLoopGains:
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        return AxisOuterLoopGains(
            kp=float(self.kp_pan if axis_name == "PAN" else self.kp_tilt),
            kd=float(self.kd_pan if axis_name == "PAN" else self.kd_tilt),
            ki=float(self.ki_pan if axis_name == "PAN" else self.ki_tilt),
            integral_limit_deg=float(self.integral_limit_deg),
            disable_integral_on_saturation=bool(self.disable_integral_on_saturation),
        )

    def axis_estimator_params(self, axis: str, min_dt_sec: float, max_dt_sec: float) -> AxisEstimatorParams:
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        return AxisEstimatorParams(
            alpha=float(self.alpha_pan if axis_name == "PAN" else self.alpha_tilt),
            beta=float(self.beta_pan if axis_name == "PAN" else self.beta_tilt),
            gamma=float(self.gamma_pan if axis_name == "PAN" else self.gamma_tilt),
            measurement_jump_reject_deg=float(self.measurement_jump_reject_deg),
            min_dt_sec=float(min_dt_sec),
            max_dt_sec=float(max_dt_sec),
        )

    def axis_trajectory_limits(self, axis: str) -> AxisTrajectoryLimits:
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        return AxisTrajectoryLimits(
            max_rate_deg_s=float(self.max_pan_rate_deg_s if axis_name == "PAN" else self.max_tilt_rate_deg_s),
            max_accel_deg_s2=float(self.max_pan_accel_deg_s2 if axis_name == "PAN" else self.max_tilt_accel_deg_s2),
            max_jerk_deg_s3=float(self.max_pan_jerk_deg_s3 if axis_name == "PAN" else self.max_tilt_jerk_deg_s3)
            * float(self.jerk_scale),
            max_following_error_deg=float(self.max_following_error_deg),
        )


@dataclass
class ScheduledTrackingState:
    mode: TrackingMode
    active_profile_name: str
    target_profile_name: str
    reason: str
    vector_error_deg: float
    vector_rate_deg_s: float
    vector_accel_deg_s2: float
    vector_coordination_enabled: bool
    max_vector_rate_deg_s: float
    max_vector_accel_deg_s2: float
    max_vector_jerk_deg_s3: float
    pan_vector_scale: float
    tilt_vector_scale: float
    pan_participates: bool
    tilt_participates: bool
    pan_gains: AxisOuterLoopGains
    tilt_gains: AxisOuterLoopGains
    pan_estimator_params: AxisEstimatorParams
    tilt_estimator_params: AxisEstimatorParams
    pan_trajectory_limits: AxisTrajectoryLimits
    tilt_trajectory_limits: AxisTrajectoryLimits
    ff_rate_scale_pan: float
    ff_rate_scale_tilt: float
    closing_ff_rate_scale: float
    reversal_ff_rate_scale: float
    min_lead_scale: float
    full_lead_error_deg: float
    closing_lead_scale: float
    center_hold_allowed: bool
    synchronized_dispatch: bool
    scheduler_enabled: bool
    high_speed_enabled: bool


def blend_profiles(previous: TrackingProfile, target: TrackingProfile, alpha: float) -> TrackingProfile:
    blend = max(0.0, min(1.0, float(alpha)))
    numeric_types = (int, float)
    blended: dict[str, object] = {}
    for f in fields(TrackingProfile):
        prev_value = getattr(previous, f.name)
        target_value = getattr(target, f.name)
        if isinstance(prev_value, bool) or isinstance(target_value, bool):
            blended[f.name] = target_value
        elif isinstance(prev_value, numeric_types) and isinstance(target_value, numeric_types):
            blended[f.name] = float(prev_value) + ((float(target_value) - float(prev_value)) * blend)
        else:
            blended[f.name] = target_value
    return TrackingProfile(**blended)
