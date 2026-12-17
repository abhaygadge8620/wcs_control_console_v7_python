"""
@file       config.py
@brief      Configuration model and INI serialization helpers for the WCS console.
@details    This module defines strongly-typed dataclasses for every persisted
            configuration section used by the application, including transport,
            joystick, tracker, IMU, drive, and UI settings. It also provides the
            load/save helpers that translate between Python objects and the project's
            `config.ini` file so runtime components can depend on validated defaults
            instead of raw parser access.
@author
@date
@version
"""

from __future__ import annotations

from dataclasses import dataclass, field
import configparser
from pathlib import Path
from typing import Dict, List, Optional

from wcs_hmi.tracking.profiles import TrackingMode, TrackingProfile


def _get_list(cp: configparser.ConfigParser, section: str, key: str, default: List[str]) -> List[str]:
    """@brief Safely read a comma-separated string list from an INI section."""
    if not cp.has_option(section, key):
        return default
    raw = cp.get(section, key).strip()
    if not raw:
        return default
    return [v.strip() for v in raw.split(",") if v.strip()]


def _get_int(cp: configparser.ConfigParser, section: str, key: str, default: int) -> int:
    """@brief Safely read an integer from an INI file, falling back on parse errors."""
    try:
        return cp.getint(section, key, fallback=default)
    except ValueError:
        return default


def _get_float(cp: configparser.ConfigParser, section: str, key: str, default: float) -> float:
    """@brief Safely read a floating-point value from an INI file."""
    try:
        return cp.getfloat(section, key, fallback=default)
    except ValueError:
        return default


def _get_bool(cp: configparser.ConfigParser, section: str, key: str, default: bool) -> bool:
    """@brief Safely read a boolean value from an INI file."""
    try:
        return cp.getboolean(section, key, fallback=default)
    except ValueError:
        return default


def _get_str(cp: configparser.ConfigParser, section: str, key: str, default: str = "") -> str:
    """@brief Read a string and normalize it by stripping surrounding whitespace."""
    return cp.get(section, key, fallback=default).strip()


def _get_drive_velocity(cp: configparser.ConfigParser, section: str, default: float) -> float:
    """@brief Read the single positive drive velocity, with fallback from legacy keys."""
    if cp.has_option(section, "velocity"):
        return _get_float(cp, section, "velocity", default)
    if cp.has_option(section, "velocity_fwd"):
        return _get_float(cp, section, "velocity_fwd", default)
    if cp.has_option(section, "velocity_rev"):
        return _get_float(cp, section, "velocity_rev", default)
    return default


def _get_joystick_type(cp: configparser.ConfigParser, section: str, key: str, default: str = "APEM") -> str:
    """@brief Read and validate the configured joystick backend identifier."""
    value = _get_str(cp, section, key, default)
    if not value:
        return default
    value = value.upper()
    if value not in {"APEM", "HID", "MULTICAST_UDP"}:
        return default
    return value


@dataclass
class AppSection:
    """
    @class      AppSection
    @brief      Top-level application behavior settings.
    @details    This section contains global process options such as whether the
                application should run against simulated telemetry and where logs
                should be written.
    @note       `simulated_telemetry=true` keeps the UI usable without live hardware.
    """
    simulated_telemetry: bool = True
    log_dir: str = "logs"
    console_logging: bool = False


@dataclass
class UiSection:
    """@class UiSection @brief Visual presentation settings for the operator interface."""
    font_point_size: int = 18
    theme: str = "night"


@dataclass
class TransportSection:
    """
    @class      TransportSection
    @brief      Multicast receive settings for drive telemetry.
    @note       These values affect packet freshness and how aggressively old or
                out-of-order packets are rejected.
    """
    group_addr: str = "239.255.0.1"
    port: int = 50100
    iface: str = ""
    loopback: bool = True
    staleness_ms: int = 800
    recvbuf_bytes: int = 262144
    drop_stale: bool = True
    drop_out_of_order: bool = True


@dataclass
class CommandTcpSection:
    """@class CommandTcpSection @brief Optional TCP command transport settings."""
    enabled: bool = False
    lcu_ip: str = "127.0.0.1"
    lcu_port: int = 6001
    bind_ip: str = ""  # optional local interface IP (e.g. 192.168.0.101)
    connect_timeout_ms: int = 1500
    reconnect_delay_ms: int = 500


@dataclass
class TopicsSection:
    """@class TopicsSection @brief Topic identifiers used to filter incoming telemetry."""
    telemetry_topic_ids: List[int] = field(default_factory=lambda: [45114, 16262, 25217])


@dataclass
class TelemetrySection:
    """
    @class      TelemetrySection
    @brief      JSON path mapping for extracting required drive fields.
    @details    These fields tell the parser where to find axis state and fault
                information inside the incoming telemetry payloads.
    """
    pan_axis_state_path: str = "axes.PAN.state"
    pan_fault_status_path: str = "axes.PAN.faults"
    tilt_axis_state_path: str = "axes.TILT.state"
    tilt_fault_status_path: str = "axes.TILT.faults"
    pan_actual_deg_path: str = "axes.PAN.state.angle_feedback"
    tilt_actual_deg_path: str = "axes.TILT.state.angle_feedback"
    allow_target_pos_as_actual_feedback: bool = False


@dataclass
class DioSection:
    """
    @class      DioSection
    @brief      Digital input channel mapping for hardware limits.
    @details    The section maps logical drive safety signals such as minimum and
                maximum travel limit switches onto telemetry channel indices.
    @note       Channels are numbered `0..15` and refer to logical DI/DO channels.
    """

    pan_limit_min_di: int = 0
    pan_limit_max_di: int = 1
    tilt_limit_min_di: int = 2
    tilt_limit_max_di: int = 3


@dataclass
class SafetySection:
    """
    @class      SafetySection
    @brief      Declares which fault fields should be treated as motion-critical.
    @details    The safety gate uses this list to block operator and tracker motion
                commands when any listed fault is asserted.
    """
    critical_fault_fields: List[str] = field(
        default_factory=lambda: [
            "short_circuit",
            "rated_current",
            "over_temp",
            "over_volt",
            "under_volt",
            "motion_error",
            "eeprom_error",
            "commutation_err",
            "lock_rotor",
            "emergency_err",
            "command_error",
        ]
    )


@dataclass
class DriveSection:
    """
    @class      DriveSection
    @brief      Motion envelope and conversion settings for one axis.
    @details    Each drive section defines the operator-visible travel range,
                nominal motion tuning, and zero-offset calibration used when
                generating position commands.
    @note       Velocity is expressed in `deg/s`; acceleration and deceleration are
                expressed in `deg/s^2`.
    """
    min_deg: float = 0.0
    max_deg: float = 0.0
    step_deg: float = 1.0
    zero_offset_deg: float = 0.0
    velocity: float = 10.0
    accel: float = 50.0
    decel: float = 50.0


@dataclass
class JoystickSection:
    """@class JoystickSection @brief Backend and polling settings for the joystick subsystem."""
    enabled: bool = True
    poll_hz: int = 50
    device_index: int = 0
    joystick_type: str = "APEM"
    multicast_group_addr: str = "239.255.2.2"
    multicast_port: int = 50101
    multicast_iface: str = ""
    multicast_loopback: bool = True
    multicast_staleness_ms: int = 1000


@dataclass
class JoystickAxisSection:
    """
    @class      JoystickAxisSection
    @brief      Position-control mapping for a single joystick axis.
    @note       Position target limits come from the corresponding drive
                section (`drive_pan` / `drive_tilt`) rather than joystick-
                specific min/max settings. Joystick motion rate limits are
                configured independently so operator stick motion can be tuned
                separately from general drive MOVE/JOG commands.
    """
    axis_index: int = 0
    invert: bool = False
    deadband: float = 0.08
    velocity: float = 10.0
    accel: float = 50.0
    decel: float = 50.0


@dataclass
class HomeAxisSection:
    """
    @class      HomeAxisSection
    @brief      Dedicated HOME-command motion tuning for a single axis.
    @details    These settings override the general drive motion limits only for
                HOME/PARK style absolute moves to the configured home position.
    @note       Velocity is expressed in `deg/s`; acceleration is expressed in
                `deg/s^2`.
    """
    velocity: float = 10.0
    accel: float = 50.0


@dataclass
class PanelIoSection:
    """@class PanelIoSection @brief Multicast settings for the physical panel I/O bridge."""
    enabled: bool = True
    group_addr: str = "239.255.2.3"
    port: int = 50103
    iface: str = ""
    loopback: bool = True
    staleness_ms: int = 1500


@dataclass
class TrackerTelemetrySection:
    """@class TrackerTelemetrySection @brief Network settings for tracker telemetry reception."""
    enabled: bool = True
    group_addr: str = "239.255.2.6"
    port: int = 50106
    iface: str = ""
    loopback: bool = True
    staleness_ms: int = 1500


@dataclass
class TrackingInputSection:
    """@class TrackingInputSection @brief Input validation and freshness for angular tracker errors."""
    input_is_angular_error_deg: bool = True
    require_tracker_timestamp: bool = True
    require_mount_feedback: bool = True
    stale_tracker_timeout_sec: float = 0.20
    stale_feedback_timeout_sec: float = 0.20
    max_usable_camera_error_deg: float = 0.0
    pan_error_sign: float = 1.0
    tilt_error_sign: float = 1.0


@dataclass
class TrackingEstimatorSection:
    """@class TrackingEstimatorSection @brief LOS estimator gains and dt guards."""
    filter_type: str = "alpha_beta_gamma"
    alpha_pan: float = 0.72
    beta_pan: float = 0.24
    gamma_pan: float = 0.08
    alpha_tilt: float = 0.72
    beta_tilt: float = 0.24
    gamma_tilt: float = 0.08
    max_dt_sec: float = 0.25
    min_dt_sec: float = 0.01
    measurement_jump_reject_deg: float = 8.0


@dataclass
class TrackingLatencySection:
    """@class TrackingLatencySection @brief Explicit latency terms used for LOS prediction."""
    upstream_tracker_latency_sec: float = 0.06
    processing_latency_sec: float = 0.02
    tracker_filter_latency_sec: float = 0.02
    command_transport_latency_sec: float = 0.02
    drive_response_latency_sec: float = 0.04
    min_lead_scale: float = 0.45
    full_lead_error_deg: float = 1.5
    closing_lead_scale: float = 0.65


@dataclass
class TrackingOuterLoopSection:
    """@class TrackingOuterLoopSection @brief Visual-servo outer-loop gains."""
    kp_pan: float = 0.9
    kd_pan: float = 0.03
    ki_pan: float = 0.0
    kp_tilt: float = 0.8
    kd_tilt: float = 0.03
    ki_tilt: float = 0.0
    ff_rate_scale_pan: float = 0.4
    ff_rate_scale_tilt: float = 0.4
    closing_ff_rate_scale: float = 1.0
    reversal_ff_rate_scale: float = 1.0
    integral_limit_deg: float = 1.5
    disable_integral_on_saturation: bool = True


@dataclass
class TrackingTrajectorySection:
    """@class TrackingTrajectorySection @brief Cyclic command trajectory limits."""
    max_pan_rate_deg_s: float = 3.0
    max_pan_accel_deg_s2: float = 4.0
    max_pan_jerk_deg_s3: float = 12.0
    max_tilt_rate_deg_s: float = 2.5
    max_tilt_accel_deg_s2: float = 3.5
    max_tilt_jerk_deg_s3: float = 10.0
    max_vector_rate_deg_s: float = 3.0
    max_vector_accel_deg_s2: float = 4.0
    max_vector_jerk_deg_s3: float = 12.0
    max_following_error_deg: float = 1.0
    command_period_sec: float = 0.02


@dataclass
class TrackingSchedulerSection:
    enabled: bool = False
    blend_time_sec: float = 0.30
    static_rate_threshold_deg_s: float = 0.20
    static_acquire_error_deg: float = 3.0
    static_settle_error_deg: float = 3.0
    deadband_vector_deg: float = 0.12
    accel_threshold_deg_s2: float = 3.0
    reversal_min_rate_deg_s: float = 0.75
    reversal_min_accel_deg_s2: float = 2.0
    curvature_min_rate_deg_s: float = 1.0
    min_vector_axis_scale: float = 0.03
    min_vector_axis_error_deg: float = 0.05
    reversal_dwell_ms: int = 200
    static_hold_engage_dwell_ms: int = 180
    static_hold_release_dwell_ms: int = 120
    high_speed_enabled: bool = False
    safe_limited_track_rate_deg_s: float = 15.0


@dataclass
class TrackingCenterHoldSection:
    enabled: bool = True
    max_mount_rate_deg_s: float = 0.25
    max_los_rate_deg_s: float = 0.12
    engage_dwell_ms: int = 180
    release_dwell_ms: int = 120
    use_legacy_when_scheduler_disabled: bool = False


@dataclass
class TrackingProfileSection:
    enabled: bool = True
    kp_pan: float = 0.0
    kd_pan: float = 0.0
    ki_pan: float = 0.0
    kp_tilt: float = 0.0
    kd_tilt: float = 0.0
    ki_tilt: float = 0.0
    ff_rate_scale_pan: float = 0.0
    ff_rate_scale_tilt: float = 0.0
    closing_ff_rate_scale: float = 0.0
    reversal_ff_rate_scale: float = 0.0
    alpha_pan: float = 0.72
    beta_pan: float = 0.24
    gamma_pan: float = 0.08
    alpha_tilt: float = 0.72
    beta_tilt: float = 0.24
    gamma_tilt: float = 0.08
    measurement_jump_reject_deg: float = 8.0
    max_pan_rate_deg_s: float = 25.0
    max_pan_accel_deg_s2: float = 60.0
    max_pan_jerk_deg_s3: float = 400.0
    max_tilt_rate_deg_s: float = 18.0
    max_tilt_accel_deg_s2: float = 45.0
    max_tilt_jerk_deg_s3: float = 300.0
    max_following_error_deg: float = 3.0
    vector_coordination_enabled: bool = False
    max_vector_rate_deg_s: float = 0.0
    max_vector_accel_deg_s2: float = 0.0
    max_vector_jerk_deg_s3: float = 0.0
    synchronized_dispatch: bool = False
    min_lead_scale: float = 0.45
    full_lead_error_deg: float = 1.5
    closing_lead_scale: float = 0.65
    center_hold_allowed: bool = False
    profile_scale: float = 1.0
    jerk_scale: float = 1.0
    integral_limit_deg: float = 1.5
    disable_integral_on_saturation: bool = True
    high_speed_requires_enable: bool = False

    def to_tracking_profile(self, name: str, mode: TrackingMode) -> TrackingProfile:
        return TrackingProfile(
            name=str(name),
            mode=mode,
            enabled=bool(self.enabled),
            alpha_pan=float(self.alpha_pan),
            beta_pan=float(self.beta_pan),
            gamma_pan=float(self.gamma_pan),
            alpha_tilt=float(self.alpha_tilt),
            beta_tilt=float(self.beta_tilt),
            gamma_tilt=float(self.gamma_tilt),
            measurement_jump_reject_deg=float(self.measurement_jump_reject_deg),
            kp_pan=float(self.kp_pan),
            kd_pan=float(self.kd_pan),
            ki_pan=float(self.ki_pan),
            kp_tilt=float(self.kp_tilt),
            kd_tilt=float(self.kd_tilt),
            ki_tilt=float(self.ki_tilt),
            integral_limit_deg=float(self.integral_limit_deg),
            disable_integral_on_saturation=bool(self.disable_integral_on_saturation),
            ff_rate_scale_pan=float(self.ff_rate_scale_pan),
            ff_rate_scale_tilt=float(self.ff_rate_scale_tilt),
            closing_ff_rate_scale=float(self.closing_ff_rate_scale),
            reversal_ff_rate_scale=float(self.reversal_ff_rate_scale),
            max_pan_rate_deg_s=float(self.max_pan_rate_deg_s),
            max_pan_accel_deg_s2=float(self.max_pan_accel_deg_s2),
            max_pan_jerk_deg_s3=float(self.max_pan_jerk_deg_s3),
            max_tilt_rate_deg_s=float(self.max_tilt_rate_deg_s),
            max_tilt_accel_deg_s2=float(self.max_tilt_accel_deg_s2),
            max_tilt_jerk_deg_s3=float(self.max_tilt_jerk_deg_s3),
            max_following_error_deg=float(self.max_following_error_deg),
            vector_coordination_enabled=bool(self.vector_coordination_enabled),
            max_vector_rate_deg_s=float(self.max_vector_rate_deg_s),
            max_vector_accel_deg_s2=float(self.max_vector_accel_deg_s2),
            max_vector_jerk_deg_s3=float(self.max_vector_jerk_deg_s3),
            synchronized_dispatch=bool(self.synchronized_dispatch),
            min_lead_scale=float(self.min_lead_scale),
            full_lead_error_deg=float(self.full_lead_error_deg),
            closing_lead_scale=float(self.closing_lead_scale),
            center_hold_allowed=bool(self.center_hold_allowed),
            profile_scale=float(self.profile_scale),
            jerk_scale=float(self.jerk_scale),
            high_speed_requires_enable=bool(self.high_speed_requires_enable),
        )


@dataclass
class TrackingFrictionSection:
    """@class TrackingFrictionSection @brief Optional friction compensation settings."""
    enable_friction_compensation: bool = False
    pan_friction_rate_bias_deg_s: float = 0.0
    tilt_friction_rate_bias_deg_s: float = 0.0
    friction_enable_threshold_deg_s: float = 0.6
    friction_hysteresis_deg_s: float = 0.2


@dataclass
class TrackingLossSection:
    """@class TrackingLossSection @brief Confidence gating and loss handling."""
    confidence_min: float = 0.50
    prediction_hold_time_sec: float = 0.30
    lost_rate_decay_time_sec: float = 0.60
    reacquire_blend_time_sec: float = 0.25
    divergence_error_deg: float = 0.0
    divergence_growth_deg: float = 0.25
    divergence_cycles: int = 8


@dataclass
class TrackerControlSection:
    """@class TrackerControlSection @brief Outer-loop tracker slew tuning."""
    shadow_mode: bool = False
    default_tracker_confidence: float = 1.0
    update_period_ms: int = 50
    latency_comp_sec_default: float = 0.12
    lookahead_sec: float = 0.20
    enter_hold_error_deg: float = 0.12
    exit_hold_error_deg: float = 0.28
    enter_hold_rate_deg_s: float = 0.15
    exit_hold_rate_deg_s: float = 0.35
    full_gain_error_deg: float = 1.0
    pan_kp_min: float = 0.25
    pan_kp_max: float = 0.90
    tilt_kp_min: float = 0.25
    tilt_kp_max: float = 0.80
    pan_kd: float = 0.03
    tilt_kd: float = 0.03
    pan_ki: float = 0.0
    tilt_ki: float = 0.0
    pan_integral_limit_deg: float = 0.0
    tilt_integral_limit_deg: float = 0.0
    pan_ff_gain: float = 0.40
    tilt_ff_gain: float = 0.40
    motion_lead_static_deg: float = 0.0
    ff_min_rate_deg_s: float = 0.3
    ff_full_rate_deg_s: float = 2.0
    ff_rate_filter_tau_sec: float = 0.25
    ff_stability_rate_deg_s: float = 0.2
    ff_confidence_ramp_sec: float = 0.5
    tracker_jump_reject_deg: float = 1.0
    tracker_max_age_ms: int = 150
    authority_ramp_sec: float = 0.5
    reacquire_dwell_ms: int = 200
    deadband_pan_deg: float = 0.05
    deadband_tilt_deg: float = 0.05
    release_deadband_pan_deg: float = 0.10
    release_deadband_tilt_deg: float = 0.10
    min_command_delta_deg: float = 0.02
    min_feedback_delta_deg: float = 0.01
    pan_feedback_resolution_deg: float = 0.0
    tilt_feedback_resolution_deg: float = 0.0
    pan_tracking_min_move_velocity_deg_s: float = 1.0
    tilt_tracking_min_move_velocity_deg_s: float = 0.9
    integer_velocity_burst_min_deg_s: float = 1.5
    vector_dispatch_window_ms: int = 10
    vector_priority_rate_deg_s: float = 4.0
    vector_rebalance_streak_threshold: int = 2
    vector_rebalance_score_margin: float = 0.85
    vector_max_wait_cycles: int = 2
    vector_plan_hold_cycles: int = 2
    vector_plan_hold_min_error_deg: float = 0.05
    vector_command_delta_scale: float = 0.65
    vector_command_delta_recent_ms: int = 120
    vector_max_target_offset_deg: float = 0.35
    feedback_timeout_ms: int = 750
    max_step_pan_deg: float = 1.50
    max_step_tilt_deg: float = 1.00
    max_rate_pan_deg_s: float = 12.0
    max_rate_tilt_deg_s: float = 8.0
    ff_gain_pan: float = 1.0
    ff_gain_tilt: float = 1.0
    velocity_filter_alpha: float = 0.35
    error_filter_alpha: float = 0.40
    prediction_lookahead_ms: int = 150
    require_feedback_advance: bool = False
    drive_profile_enabled: bool = False
    drive_profile_report_interval_sec: float = 5.0
    drive_profile_sample_window: int = 300
    drive_profile_motion_threshold_deg: float = 0.03


@dataclass
class TrackerAdaptiveDriveSection:
    """@class TrackerAdaptiveDriveSection @brief Adaptive tracker move-envelope tuning."""
    enabled: bool = True
    velocity_min_scale: float = 0.75
    velocity_max_scale: float = 1.60
    accel_min_scale: float = 0.80
    accel_max_scale: float = 1.80
    error_low_deg: float = 0.60
    error_high_deg: float = 4.00
    catchup_error_deg: float = 1.50
    velocity_catchup_frac: float = 0.60


@dataclass
class TrackerProfileSelectionSection:
    """@class TrackerProfileSelectionSection @brief Runtime tracker profile selection settings."""
    mode: str = "auto"
    manual_profile: str = "medium"
    dwell_ms: int = 1200
    blend_ms: int = 300
    static_speed_deg_s: float = 0.20
    crawl_speed_deg_s: float = 0.14
    creep_speed_deg_s: float = 0.20
    wobble_speed_deg_s: float = 1.20
    medium_speed_deg_s: float = 0.75
    medium_fast_speed_deg_s: float = 2.00
    fast_speed_deg_s: float = 6.00
    very_fast_speed_deg_s: float = 15.00
    static_error_deg: float = 0.35
    medium_error_deg: float = 0.35
    medium_fast_error_deg: float = 1.7475
    fast_error_deg: float = 2.50
    very_fast_error_deg: float = 3.575
    static_stability_ms: int = 500
    wobble_sign_flip_window_ms: int = 2500
    wobble_sign_flip_count: int = 3


@dataclass
class TrackerMotionProfileSection:
    """@class TrackerMotionProfileSection @brief Tracker and drive envelope for one motion regime."""
    drive_pan_velocity: float = 10.0
    drive_pan_accel: float = 50.0
    drive_pan_decel: float = 50.0
    drive_tilt_velocity: float = 10.0
    drive_tilt_accel: float = 50.0
    drive_tilt_decel: float = 50.0
    tracker_control: TrackerControlSection = field(default_factory=TrackerControlSection)
    tracker_adaptive_drive: TrackerAdaptiveDriveSection = field(default_factory=TrackerAdaptiveDriveSection)


@dataclass
class TrackerProfilesSection:
    """@class TrackerProfilesSection @brief Named tracker motion profiles."""
    crawl: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    creep: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    static: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    wobble: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    medium: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    medium_fast: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    fast: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)
    very_fast: TrackerMotionProfileSection = field(default_factory=TrackerMotionProfileSection)


@dataclass
class CameraTelemetrySection:
    """@class CameraTelemetrySection @brief Network settings for camera telemetry reception."""
    enabled: bool = True
    group_addr: str = "239.255.2.4"
    port: int = 50104
    iface: str = ""
    loopback: bool = True
    staleness_ms: int = 1500


@dataclass
class ImuTelemetrySection:
    """@class ImuTelemetrySection @brief Network settings for IMU multicast reception."""
    enabled: bool = True
    group_addr: str = "239.255.0.2"
    port: int = 50000
    iface: str = ""
    loopback: bool = True
    staleness_ms: int = 500
    root_topic: str = "IMU"


@dataclass
class WcsStatusMulticastSection:
    """@class WcsStatusMulticastSection @brief Outbound multicast settings for WCS status publication."""
    enabled: bool = True
    group_addr: str = "239.255.2.7"
    port: int = 50107
    iface: str = ""
    loopback: bool = True
    ttl: int = 1
    cadence_ms: int = 200
    topic_id: int = 6001
    source: str = "wcs_control_console_v4"
    instance: str = "WCS-01"


_TRACKER_PROFILE_NAMES = ("crawl", "creep", "static", "wobble", "medium", "medium_fast", "fast", "very_fast")


def _normalize_tracker_profile_mode(value: str) -> str:
    raw = str(value or "").strip().lower()
    return raw if raw in {"auto", "manual"} else "auto"


def _normalize_tracker_profile_name(value: str) -> str:
    raw = str(value or "").strip().lower()
    return raw if raw in _TRACKER_PROFILE_NAMES else "medium"


def _clone_tracker_control(src: TrackerControlSection) -> TrackerControlSection:
    return TrackerControlSection(**src.__dict__)


def _clone_tracker_adaptive(src: TrackerAdaptiveDriveSection) -> TrackerAdaptiveDriveSection:
    return TrackerAdaptiveDriveSection(**src.__dict__)


def _profile_from_live_sections(
    drive_pan: DriveSection,
    drive_tilt: DriveSection,
    tracker_control: TrackerControlSection,
    tracker_adaptive_drive: TrackerAdaptiveDriveSection,
) -> TrackerMotionProfileSection:
    return TrackerMotionProfileSection(
        drive_pan_velocity=float(drive_pan.velocity),
        drive_pan_accel=float(drive_pan.accel),
        drive_pan_decel=float(drive_pan.decel),
        drive_tilt_velocity=float(drive_tilt.velocity),
        drive_tilt_accel=float(drive_tilt.accel),
        drive_tilt_decel=float(drive_tilt.decel),
        tracker_control=_clone_tracker_control(tracker_control),
        tracker_adaptive_drive=_clone_tracker_adaptive(tracker_adaptive_drive),
    )


def _scaled_tracker_profile(
    base: TrackerMotionProfileSection,
    *,
    drive_scale: float,
    accel_scale: float,
    deadband_scale: float,
    rate_scale: float,
    ff_scale: float,
    lookahead_scale: float,
    min_cmd_scale: float,
) -> TrackerMotionProfileSection:
    tc = _clone_tracker_control(base.tracker_control)
    ta = _clone_tracker_adaptive(base.tracker_adaptive_drive)
    tc.deadband_pan_deg *= deadband_scale
    tc.deadband_tilt_deg *= deadband_scale
    tc.release_deadband_pan_deg = max(tc.deadband_pan_deg, tc.release_deadband_pan_deg * deadband_scale)
    tc.release_deadband_tilt_deg = max(tc.deadband_tilt_deg, tc.release_deadband_tilt_deg * deadband_scale)
    tc.min_command_delta_deg *= min_cmd_scale
    tc.max_step_pan_deg *= rate_scale
    tc.max_step_tilt_deg *= rate_scale
    tc.max_rate_pan_deg_s *= rate_scale
    tc.max_rate_tilt_deg_s *= rate_scale
    tc.ff_gain_pan *= ff_scale
    tc.ff_gain_tilt *= ff_scale
    tc.prediction_lookahead_ms = max(0, int(round(tc.prediction_lookahead_ms * lookahead_scale)))
    ta.velocity_min_scale = max(0.10, ta.velocity_min_scale * drive_scale)
    ta.velocity_max_scale = max(ta.velocity_min_scale, ta.velocity_max_scale * drive_scale)
    ta.accel_min_scale = max(0.10, ta.accel_min_scale * accel_scale)
    ta.accel_max_scale = max(ta.accel_min_scale, ta.accel_max_scale * accel_scale)
    return TrackerMotionProfileSection(
        drive_pan_velocity=max(0.1, float(base.drive_pan_velocity) * drive_scale),
        drive_pan_accel=max(0.1, float(base.drive_pan_accel) * accel_scale),
        drive_pan_decel=max(0.1, float(base.drive_pan_decel) * accel_scale),
        drive_tilt_velocity=max(0.1, float(base.drive_tilt_velocity) * drive_scale),
        drive_tilt_accel=max(0.1, float(base.drive_tilt_accel) * accel_scale),
        drive_tilt_decel=max(0.1, float(base.drive_tilt_decel) * accel_scale),
        tracker_control=tc,
        tracker_adaptive_drive=ta,
    )


def _default_tracker_profiles(cfg: "AppConfig") -> TrackerProfilesSection:
    medium = _profile_from_live_sections(cfg.drive_pan, cfg.drive_tilt, cfg.tracker_control, cfg.tracker_adaptive_drive)
    crawl = _scaled_tracker_profile(
        medium,
        drive_scale=0.30,
        accel_scale=0.28,
        deadband_scale=1.90,
        rate_scale=0.40,
        ff_scale=0.30,
        lookahead_scale=0.50,
        min_cmd_scale=1.80,
    )
    creep = _scaled_tracker_profile(
        medium,
        drive_scale=0.38,
        accel_scale=0.34,
        deadband_scale=1.75,
        rate_scale=0.48,
        ff_scale=0.36,
        lookahead_scale=0.55,
        min_cmd_scale=1.65,
    )
    static = _scaled_tracker_profile(
        medium,
        drive_scale=0.45,
        accel_scale=0.40,
        deadband_scale=1.60,
        rate_scale=0.55,
        ff_scale=0.45,
        lookahead_scale=0.60,
        min_cmd_scale=1.50,
    )
    wobble = _scaled_tracker_profile(
        medium,
        drive_scale=0.70,
        accel_scale=0.75,
        deadband_scale=1.15,
        rate_scale=0.80,
        ff_scale=0.70,
        lookahead_scale=0.85,
        min_cmd_scale=1.20,
    )
    medium_fast = _scaled_tracker_profile(
        medium,
        drive_scale=1.18,
        accel_scale=1.22,
        deadband_scale=0.90,
        rate_scale=1.15,
        ff_scale=1.12,
        lookahead_scale=1.12,
        min_cmd_scale=0.90,
    )
    fast = _scaled_tracker_profile(
        medium,
        drive_scale=1.35,
        accel_scale=1.40,
        deadband_scale=0.80,
        rate_scale=1.35,
        ff_scale=1.30,
        lookahead_scale=1.30,
        min_cmd_scale=0.80,
    )
    very_fast = _scaled_tracker_profile(
        medium,
        drive_scale=1.55,
        accel_scale=1.60,
        deadband_scale=0.72,
        rate_scale=1.55,
        ff_scale=1.45,
        lookahead_scale=1.42,
        min_cmd_scale=0.72,
    )
    return TrackerProfilesSection(
        crawl=crawl,
        creep=creep,
        static=static,
        wobble=wobble,
        medium=medium,
        medium_fast=medium_fast,
        fast=fast,
        very_fast=very_fast,
    )


def _load_tracker_motion_profile(
    cp: configparser.ConfigParser,
    section: str,
    fallback: TrackerMotionProfileSection,
) -> TrackerMotionProfileSection:
    tc_fallback = fallback.tracker_control
    ta_fallback = fallback.tracker_adaptive_drive
    return TrackerMotionProfileSection(
        drive_pan_velocity=_get_float(cp, section, "drive_pan_velocity", fallback.drive_pan_velocity),
        drive_pan_accel=_get_float(cp, section, "drive_pan_accel", fallback.drive_pan_accel),
        drive_pan_decel=_get_float(cp, section, "drive_pan_decel", fallback.drive_pan_decel),
        drive_tilt_velocity=_get_float(cp, section, "drive_tilt_velocity", fallback.drive_tilt_velocity),
        drive_tilt_accel=_get_float(cp, section, "drive_tilt_accel", fallback.drive_tilt_accel),
        drive_tilt_decel=_get_float(cp, section, "drive_tilt_decel", fallback.drive_tilt_decel),
        tracker_control=TrackerControlSection(
            deadband_pan_deg=_get_float(cp, section, "deadband_pan_deg", tc_fallback.deadband_pan_deg),
            deadband_tilt_deg=_get_float(cp, section, "deadband_tilt_deg", tc_fallback.deadband_tilt_deg),
            release_deadband_pan_deg=_get_float(cp, section, "release_deadband_pan_deg", tc_fallback.release_deadband_pan_deg),
            release_deadband_tilt_deg=_get_float(cp, section, "release_deadband_tilt_deg", tc_fallback.release_deadband_tilt_deg),
            min_command_delta_deg=_get_float(cp, section, "min_command_delta_deg", tc_fallback.min_command_delta_deg),
            min_feedback_delta_deg=_get_float(cp, section, "min_feedback_delta_deg", tc_fallback.min_feedback_delta_deg),
            feedback_timeout_ms=_get_int(cp, section, "feedback_timeout_ms", tc_fallback.feedback_timeout_ms),
            max_step_pan_deg=_get_float(cp, section, "max_step_pan_deg", tc_fallback.max_step_pan_deg),
            max_step_tilt_deg=_get_float(cp, section, "max_step_tilt_deg", tc_fallback.max_step_tilt_deg),
            max_rate_pan_deg_s=_get_float(cp, section, "max_rate_pan_deg_s", tc_fallback.max_rate_pan_deg_s),
            max_rate_tilt_deg_s=_get_float(cp, section, "max_rate_tilt_deg_s", tc_fallback.max_rate_tilt_deg_s),
            ff_gain_pan=_get_float(cp, section, "ff_gain_pan", tc_fallback.ff_gain_pan),
            ff_gain_tilt=_get_float(cp, section, "ff_gain_tilt", tc_fallback.ff_gain_tilt),
            velocity_filter_alpha=_get_float(cp, section, "velocity_filter_alpha", tc_fallback.velocity_filter_alpha),
            error_filter_alpha=_get_float(cp, section, "error_filter_alpha", tc_fallback.error_filter_alpha),
            prediction_lookahead_ms=_get_int(cp, section, "prediction_lookahead_ms", tc_fallback.prediction_lookahead_ms),
            require_feedback_advance=_get_bool(cp, section, "require_feedback_advance", tc_fallback.require_feedback_advance),
        ),
        tracker_adaptive_drive=TrackerAdaptiveDriveSection(
            enabled=_get_bool(cp, section, "adaptive_enabled", ta_fallback.enabled),
            velocity_min_scale=_get_float(cp, section, "velocity_min_scale", ta_fallback.velocity_min_scale),
            velocity_max_scale=_get_float(cp, section, "velocity_max_scale", ta_fallback.velocity_max_scale),
            accel_min_scale=_get_float(cp, section, "accel_min_scale", ta_fallback.accel_min_scale),
            accel_max_scale=_get_float(cp, section, "accel_max_scale", ta_fallback.accel_max_scale),
            error_low_deg=_get_float(cp, section, "error_low_deg", ta_fallback.error_low_deg),
            error_high_deg=_get_float(cp, section, "error_high_deg", ta_fallback.error_high_deg),
            catchup_error_deg=_get_float(cp, section, "catchup_error_deg", ta_fallback.catchup_error_deg),
            velocity_catchup_frac=_get_float(cp, section, "velocity_catchup_frac", ta_fallback.velocity_catchup_frac),
        ),
    )


def _save_tracker_motion_profile(
    cp: configparser.ConfigParser,
    section: str,
    profile: TrackerMotionProfileSection,
) -> None:
    tc = profile.tracker_control
    ta = profile.tracker_adaptive_drive
    cp[section] = {
        "drive_pan_velocity": str(profile.drive_pan_velocity),
        "drive_pan_accel": str(profile.drive_pan_accel),
        "drive_pan_decel": str(profile.drive_pan_decel),
        "drive_tilt_velocity": str(profile.drive_tilt_velocity),
        "drive_tilt_accel": str(profile.drive_tilt_accel),
        "drive_tilt_decel": str(profile.drive_tilt_decel),
        "deadband_pan_deg": str(tc.deadband_pan_deg),
        "deadband_tilt_deg": str(tc.deadband_tilt_deg),
        "release_deadband_pan_deg": str(tc.release_deadband_pan_deg),
        "release_deadband_tilt_deg": str(tc.release_deadband_tilt_deg),
        "min_command_delta_deg": str(tc.min_command_delta_deg),
        "min_feedback_delta_deg": str(tc.min_feedback_delta_deg),
        "feedback_timeout_ms": str(tc.feedback_timeout_ms),
        "max_step_pan_deg": str(tc.max_step_pan_deg),
        "max_step_tilt_deg": str(tc.max_step_tilt_deg),
        "max_rate_pan_deg_s": str(tc.max_rate_pan_deg_s),
        "max_rate_tilt_deg_s": str(tc.max_rate_tilt_deg_s),
        "ff_gain_pan": str(tc.ff_gain_pan),
        "ff_gain_tilt": str(tc.ff_gain_tilt),
        "velocity_filter_alpha": str(tc.velocity_filter_alpha),
        "error_filter_alpha": str(tc.error_filter_alpha),
        "prediction_lookahead_ms": str(tc.prediction_lookahead_ms),
        "require_feedback_advance": str(tc.require_feedback_advance).lower(),
        "adaptive_enabled": str(ta.enabled).lower(),
        "velocity_min_scale": str(ta.velocity_min_scale),
        "velocity_max_scale": str(ta.velocity_max_scale),
        "accel_min_scale": str(ta.accel_min_scale),
        "accel_max_scale": str(ta.accel_max_scale),
        "error_low_deg": str(ta.error_low_deg),
        "error_high_deg": str(ta.error_high_deg),
        "catchup_error_deg": str(ta.catchup_error_deg),
        "velocity_catchup_frac": str(ta.velocity_catchup_frac),
    }


@dataclass
class AppConfig:
    """
    @class      AppConfig
    @brief      Root configuration object for the application.
    @details    AppConfig aggregates every persisted configuration section into a
                single object that can be passed around the application. The static
                loader reads `config.ini`, while @ref save writes the current state
                back using the same section structure.
    @see        AppConfig.load
    @see        AppConfig.save
    """
    app: AppSection = field(default_factory=AppSection)
    ui: UiSection = field(default_factory=UiSection)
    transport: TransportSection = field(default_factory=TransportSection)
    command_tcp: CommandTcpSection = field(default_factory=CommandTcpSection)
    topics: TopicsSection = field(default_factory=TopicsSection)
    telemetry: TelemetrySection = field(default_factory=TelemetrySection)
    dio: DioSection = field(default_factory=DioSection)
    safety: SafetySection = field(default_factory=SafetySection)
    drive_pan: DriveSection = field(default_factory=lambda: DriveSection(min_deg=-180, max_deg=180))
    drive_tilt: DriveSection = field(default_factory=lambda: DriveSection(min_deg=-90, max_deg=45))
    home_pan: HomeAxisSection = field(default_factory=HomeAxisSection)
    home_tilt: HomeAxisSection = field(default_factory=HomeAxisSection)
    joystick: JoystickSection = field(default_factory=JoystickSection)
    joystick_pan: JoystickAxisSection = field(default_factory=lambda: JoystickAxisSection(axis_index=0))
    joystick_tilt: JoystickAxisSection = field(default_factory=lambda: JoystickAxisSection(axis_index=1, invert=True))
    joystick_buttons: Dict[int, str] = field(default_factory=dict)
    panel_io: PanelIoSection = field(default_factory=PanelIoSection)
    tracker_telemetry: TrackerTelemetrySection = field(default_factory=TrackerTelemetrySection)
    tracking_input: TrackingInputSection = field(default_factory=TrackingInputSection)
    tracking_estimator: TrackingEstimatorSection = field(default_factory=TrackingEstimatorSection)
    tracking_latency: TrackingLatencySection = field(default_factory=TrackingLatencySection)
    tracking_outer_loop: TrackingOuterLoopSection = field(default_factory=TrackingOuterLoopSection)
    tracking_trajectory: TrackingTrajectorySection = field(default_factory=TrackingTrajectorySection)
    tracking_scheduler: TrackingSchedulerSection = field(default_factory=TrackingSchedulerSection)
    tracking_center_hold: TrackingCenterHoldSection = field(default_factory=TrackingCenterHoldSection)
    tracking_profile_static_acquire: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=True,
            kp_pan=1.5,
            kd_pan=1.1,
            ki_pan=0.0,
            kp_tilt=1.3,
            kd_tilt=0.85,
            ki_tilt=0.0,
            ff_rate_scale_pan=0.02,
            ff_rate_scale_tilt=0.02,
            closing_ff_rate_scale=0.05,
            reversal_ff_rate_scale=0.05,
            alpha_pan=0.35,
            beta_pan=0.08,
            gamma_pan=0.006,
            alpha_tilt=0.35,
            beta_tilt=0.08,
            gamma_tilt=0.008,
            measurement_jump_reject_deg=3.0,
            max_pan_rate_deg_s=20.0,
            max_pan_accel_deg_s2=55.0,
            max_pan_jerk_deg_s3=120.0,
            max_tilt_rate_deg_s=12.0,
            max_tilt_accel_deg_s2=30.0,
            max_tilt_jerk_deg_s3=60.0,
            max_following_error_deg=5.0,
            vector_coordination_enabled=True,
            max_vector_rate_deg_s=20.0,
            max_vector_accel_deg_s2=55.0,
            max_vector_jerk_deg_s3=120.0,
            synchronized_dispatch=True,
            min_lead_scale=0.20,
            full_lead_error_deg=2.0,
            closing_lead_scale=0.20,
            center_hold_allowed=False,
        )
    )
    tracking_profile_static_settle: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=True,
            kp_pan=0.8,
            kd_pan=1.0,
            kp_tilt=0.7,
            kd_tilt=1.0,
            ff_rate_scale_pan=0.0,
            ff_rate_scale_tilt=0.0,
            alpha_pan=0.30,
            beta_pan=0.06,
            gamma_pan=0.006,
            alpha_tilt=0.30,
            beta_tilt=0.06,
            gamma_tilt=0.008,
            measurement_jump_reject_deg=3.0,
            max_pan_rate_deg_s=5.0,
            max_pan_accel_deg_s2=20.0,
            max_pan_jerk_deg_s3=40.0,
            max_tilt_rate_deg_s=2.0,
            max_tilt_accel_deg_s2=8.0,
            max_tilt_jerk_deg_s3=14.0,
            max_following_error_deg=3.0,
            min_lead_scale=0.10,
            full_lead_error_deg=2.0,
            closing_lead_scale=0.10,
            center_hold_allowed=True,
        )
    )
    tracking_profile_static_hold: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=True,
            max_following_error_deg=2.2,
            center_hold_allowed=True,
            max_pan_rate_deg_s=0.0,
            max_pan_accel_deg_s2=0.0,
            max_pan_jerk_deg_s3=0.0,
            max_tilt_rate_deg_s=0.0,
            max_tilt_accel_deg_s2=0.0,
            max_tilt_jerk_deg_s3=0.0,
        )
    )
    tracking_profile_dynamic_0_7: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=True,
            kp_pan=0.22,
            kd_pan=0.06,
            kp_tilt=0.18,
            kd_tilt=0.10,
            ff_rate_scale_pan=0.97,
            ff_rate_scale_tilt=0.72,
            closing_ff_rate_scale=0.68,
            reversal_ff_rate_scale=0.58,
            alpha_pan=0.30,
            beta_pan=0.08,
            gamma_pan=0.010,
            alpha_tilt=0.30,
            beta_tilt=0.08,
            gamma_tilt=0.010,
            measurement_jump_reject_deg=2.0,
            max_pan_rate_deg_s=10.0,
            max_pan_accel_deg_s2=12.0,
            max_pan_jerk_deg_s3=20.0,
            max_tilt_rate_deg_s=6.0,
            max_tilt_accel_deg_s2=7.0,
            max_tilt_jerk_deg_s3=9.0,
            max_following_error_deg=2.2,
            min_lead_scale=0.40,
            full_lead_error_deg=1.20,
            closing_lead_scale=0.60,
            center_hold_allowed=False,
        )
    )
    tracking_profile_dynamic_7_15: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=True,
            kp_pan=0.25,
            kd_pan=0.08,
            kp_tilt=0.22,
            kd_tilt=0.08,
            ff_rate_scale_pan=0.95,
            ff_rate_scale_tilt=0.95,
            closing_ff_rate_scale=0.60,
            reversal_ff_rate_scale=0.45,
            alpha_pan=0.35,
            beta_pan=0.12,
            gamma_pan=0.012,
            alpha_tilt=0.35,
            beta_tilt=0.12,
            gamma_tilt=0.012,
            measurement_jump_reject_deg=3.0,
            max_pan_rate_deg_s=20.0,
            max_pan_accel_deg_s2=35.0,
            max_pan_jerk_deg_s3=80.0,
            max_tilt_rate_deg_s=18.0,
            max_tilt_accel_deg_s2=28.0,
            max_tilt_jerk_deg_s3=60.0,
            max_following_error_deg=4.0,
            min_lead_scale=0.40,
            full_lead_error_deg=1.50,
            closing_lead_scale=0.50,
            center_hold_allowed=False,
        )
    )
    tracking_profile_dynamic_15_40: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=False,
            kp_pan=0.30,
            kd_pan=0.10,
            kp_tilt=0.26,
            kd_tilt=0.10,
            ff_rate_scale_pan=0.98,
            ff_rate_scale_tilt=0.98,
            closing_ff_rate_scale=0.50,
            reversal_ff_rate_scale=0.35,
            alpha_pan=0.40,
            beta_pan=0.18,
            gamma_pan=0.015,
            alpha_tilt=0.40,
            beta_tilt=0.18,
            gamma_tilt=0.015,
            measurement_jump_reject_deg=5.0,
            max_pan_rate_deg_s=40.0,
            max_pan_accel_deg_s2=80.0,
            max_pan_jerk_deg_s3=180.0,
            max_tilt_rate_deg_s=30.0,
            max_tilt_accel_deg_s2=60.0,
            max_tilt_jerk_deg_s3=130.0,
            max_following_error_deg=6.0,
            center_hold_allowed=False,
            high_speed_requires_enable=True,
        )
    )
    tracking_profile_reversal_curved: TrackingProfileSection = field(
        default_factory=lambda: TrackingProfileSection(
            enabled=True,
            kp_pan=0.25,
            kd_pan=0.12,
            kp_tilt=0.22,
            kd_tilt=0.12,
            ff_rate_scale_pan=0.65,
            ff_rate_scale_tilt=0.65,
            closing_ff_rate_scale=0.35,
            reversal_ff_rate_scale=0.25,
            alpha_pan=0.35,
            beta_pan=0.12,
            gamma_pan=0.012,
            alpha_tilt=0.35,
            beta_tilt=0.12,
            gamma_tilt=0.012,
            measurement_jump_reject_deg=3.0,
            max_pan_rate_deg_s=15.0,
            max_pan_accel_deg_s2=30.0,
            max_pan_jerk_deg_s3=45.0,
            max_tilt_rate_deg_s=12.0,
            max_tilt_accel_deg_s2=24.0,
            max_tilt_jerk_deg_s3=35.0,
            max_following_error_deg=4.0,
            synchronized_dispatch=True,
            min_lead_scale=0.35,
            full_lead_error_deg=1.50,
            closing_lead_scale=0.45,
            center_hold_allowed=False,
        )
    )
    tracking_friction: TrackingFrictionSection = field(default_factory=TrackingFrictionSection)
    tracking_loss: TrackingLossSection = field(default_factory=TrackingLossSection)
    tracker_control: TrackerControlSection = field(default_factory=TrackerControlSection)
    tracker_adaptive_drive: TrackerAdaptiveDriveSection = field(default_factory=TrackerAdaptiveDriveSection)
    tracker_profile_selection: TrackerProfileSelectionSection = field(default_factory=TrackerProfileSelectionSection)
    tracker_profiles: TrackerProfilesSection = field(default_factory=TrackerProfilesSection)
    camera_telemetry: CameraTelemetrySection = field(default_factory=CameraTelemetrySection)
    imu_telemetry: ImuTelemetrySection = field(default_factory=ImuTelemetrySection)
    wcs_status_multicast: WcsStatusMulticastSection = field(default_factory=WcsStatusMulticastSection)
    loaded_sections: set[str] = field(default_factory=set)
    loaded_keys: Dict[str, set[str]] = field(default_factory=dict)
    config_errors: List[str] = field(default_factory=list)

    def has_loaded_section(self, section: str) -> bool:
        if not self.loaded_sections:
            return True
        return str(section or "").strip().lower() in self.loaded_sections

    def has_loaded_key(self, section: str, key: str) -> bool:
        if not self.loaded_keys:
            return True
        section_name = str(section or "").strip().lower()
        key_name = str(key or "").strip().lower()
        return key_name in self.loaded_keys.get(section_name, set())

    @staticmethod
    def load(path: str, defaults_path: Optional[str] = None) -> "AppConfig":
        """
        @brief      Load configuration from an INI file on disk.
        @details    This factory method builds an AppConfig instance using defaults
                    first and then overlays any values present in the provided INI
                    file. An optional defaults INI may be loaded before the primary
                    file so live deployments can inherit a conservative baseline
                    without duplicating every key in `config.ini`. Invalid or
                    missing values fall back to safe defaults so startup remains
                    robust even when configuration is incomplete.
        @param[in]  path str Absolute or relative path to the INI file.
        @param[in]  defaults_path Optional INI loaded before @p path.
        @return     AppConfig Fully populated configuration object.
        @note       Every helper in this module is designed to fail soft rather than
                    aborting startup because of a single malformed field.
        """
        cp = configparser.ConfigParser()
        read_paths = [defaults_path, path] if defaults_path else [path]
        cp.read([p for p in read_paths if p], encoding="utf-8")

        source_cp = configparser.ConfigParser()
        source_cp.read(path, encoding="utf-8")

        cfg = AppConfig()
        cfg.loaded_sections = {str(section).strip().lower() for section in source_cp.sections()}
        cfg.loaded_keys = {
            str(section).strip().lower(): {str(key).strip().lower() for key, _value in source_cp.items(section)}
            for section in source_cp.sections()
        }
        cfg.app.simulated_telemetry = _get_bool(cp, "app", "simulated_telemetry", cfg.app.simulated_telemetry)
        cfg.app.log_dir = _get_str(cp, "app", "log_dir", cfg.app.log_dir)
        cfg.app.console_logging = _get_bool(cp, "app", "console_logging", cfg.app.console_logging)

        cfg.ui.font_point_size = _get_int(cp, "ui", "font_point_size", cfg.ui.font_point_size)
        cfg.ui.theme = _get_str(cp, "ui", "theme", cfg.ui.theme)

        cfg.transport.group_addr = _get_str(cp, "transport", "group_addr", cfg.transport.group_addr)
        cfg.transport.port = _get_int(cp, "transport", "port", cfg.transport.port)
        cfg.transport.iface = _get_str(cp, "transport", "iface", cfg.transport.iface)
        cfg.transport.loopback = _get_bool(cp, "transport", "loopback", cfg.transport.loopback)
        cfg.transport.staleness_ms = _get_int(cp, "transport", "staleness_ms", cfg.transport.staleness_ms)
        cfg.transport.recvbuf_bytes = _get_int(cp, "transport", "recvbuf_bytes", cfg.transport.recvbuf_bytes)
        cfg.transport.drop_stale = _get_bool(cp, "transport", "drop_stale", cfg.transport.drop_stale)
        cfg.transport.drop_out_of_order = _get_bool(cp, "transport", "drop_out_of_order", cfg.transport.drop_out_of_order)

        cfg.command_tcp = CommandTcpSection(
            enabled=_get_bool(cp, "command_tcp", "enabled", cfg.command_tcp.enabled),
            lcu_ip=_get_str(cp, "command_tcp", "lcu_ip", cfg.command_tcp.lcu_ip),
            lcu_port=_get_int(cp, "command_tcp", "lcu_port", cfg.command_tcp.lcu_port),
            bind_ip=_get_str(cp, "command_tcp", "bind_ip", cfg.command_tcp.bind_ip),
            connect_timeout_ms=_get_int(cp, "command_tcp", "connect_timeout_ms", cfg.command_tcp.connect_timeout_ms),
            reconnect_delay_ms=_get_int(cp, "command_tcp", "reconnect_delay_ms", cfg.command_tcp.reconnect_delay_ms),
        )

        topic_ids = _get_list(cp, "topics", "telemetry_topic_ids", [str(v) for v in cfg.topics.telemetry_topic_ids])
        parsed = []
        for v in topic_ids:
            try:
                parsed.append(int(v, 0))
            except ValueError:
                continue
        cfg.topics.telemetry_topic_ids = parsed or cfg.topics.telemetry_topic_ids

        cfg.telemetry.pan_axis_state_path = _get_str(cp, "telemetry", "pan_axis_state_path", cfg.telemetry.pan_axis_state_path)
        cfg.telemetry.pan_fault_status_path = _get_str(cp, "telemetry", "pan_fault_status_path", cfg.telemetry.pan_fault_status_path)
        cfg.telemetry.tilt_axis_state_path = _get_str(cp, "telemetry", "tilt_axis_state_path", cfg.telemetry.tilt_axis_state_path)
        cfg.telemetry.tilt_fault_status_path = _get_str(cp, "telemetry", "tilt_fault_status_path", cfg.telemetry.tilt_fault_status_path)
        cfg.telemetry.pan_actual_deg_path = _get_str(cp, "telemetry", "pan_actual_deg_path", cfg.telemetry.pan_actual_deg_path)
        cfg.telemetry.tilt_actual_deg_path = _get_str(cp, "telemetry", "tilt_actual_deg_path", cfg.telemetry.tilt_actual_deg_path)
        cfg.telemetry.allow_target_pos_as_actual_feedback = _get_bool(
            cp,
            "telemetry",
            "allow_target_pos_as_actual_feedback",
            cfg.telemetry.allow_target_pos_as_actual_feedback,
        )

        cfg.dio = DioSection(
            pan_limit_min_di=_get_int(cp, "dio", "pan_limit_min_di", cfg.dio.pan_limit_min_di),
            pan_limit_max_di=_get_int(cp, "dio", "pan_limit_max_di", cfg.dio.pan_limit_max_di),
            tilt_limit_min_di=_get_int(cp, "dio", "tilt_limit_min_di", cfg.dio.tilt_limit_min_di),
            tilt_limit_max_di=_get_int(cp, "dio", "tilt_limit_max_di", cfg.dio.tilt_limit_max_di),
        )

        cfg.safety.critical_fault_fields = _get_list(cp, "safety", "critical_fault_fields", cfg.safety.critical_fault_fields)

        cfg.drive_pan = DriveSection(
            min_deg=_get_float(cp, "drive_pan", "min_deg", cfg.drive_pan.min_deg),
            max_deg=_get_float(cp, "drive_pan", "max_deg", cfg.drive_pan.max_deg),
            step_deg=_get_float(cp, "drive_pan", "step_deg", cfg.drive_pan.step_deg),
            zero_offset_deg=_get_float(cp, "drive_pan", "zero_offset_deg", cfg.drive_pan.zero_offset_deg),
            velocity=_get_drive_velocity(cp, "drive_pan", cfg.drive_pan.velocity),
            accel=_get_float(cp, "drive_pan", "accel", cfg.drive_pan.accel),
            decel=_get_float(cp, "drive_pan", "decel", cfg.drive_pan.decel),
        )
        cfg.drive_tilt = DriveSection(
            min_deg=_get_float(cp, "drive_tilt", "min_deg", cfg.drive_tilt.min_deg),
            max_deg=_get_float(cp, "drive_tilt", "max_deg", cfg.drive_tilt.max_deg),
            step_deg=_get_float(cp, "drive_tilt", "step_deg", cfg.drive_tilt.step_deg),
            zero_offset_deg=_get_float(cp, "drive_tilt", "zero_offset_deg", cfg.drive_tilt.zero_offset_deg),
            velocity=_get_drive_velocity(cp, "drive_tilt", cfg.drive_tilt.velocity),
            accel=_get_float(cp, "drive_tilt", "accel", cfg.drive_tilt.accel),
            decel=_get_float(cp, "drive_tilt", "decel", cfg.drive_tilt.decel),
        )
        cfg.home_pan = HomeAxisSection(
            velocity=_get_float(cp, "home_pan", "velocity", cfg.drive_pan.velocity),
            accel=_get_float(cp, "home_pan", "accel", cfg.drive_pan.accel),
        )
        cfg.home_tilt = HomeAxisSection(
            velocity=_get_float(cp, "home_tilt", "velocity", cfg.drive_tilt.velocity),
            accel=_get_float(cp, "home_tilt", "accel", cfg.drive_tilt.accel),
        )

        cfg.joystick.enabled = _get_bool(cp, "joystick", "enabled", cfg.joystick.enabled)
        cfg.joystick.poll_hz = _get_int(cp, "joystick", "poll_hz", cfg.joystick.poll_hz)
        cfg.joystick.device_index = _get_int(cp, "joystick", "device_index", cfg.joystick.device_index)
        cfg.joystick.joystick_type = _get_joystick_type(cp, "joystick", "joystick_type", cfg.joystick.joystick_type)
        cfg.joystick.multicast_group_addr = _get_str(
            cp, "joystick", "multicast_group_addr", cfg.joystick.multicast_group_addr
        )
        cfg.joystick.multicast_port = _get_int(cp, "joystick", "multicast_port", cfg.joystick.multicast_port)
        cfg.joystick.multicast_iface = _get_str(cp, "joystick", "multicast_iface", cfg.joystick.multicast_iface)
        cfg.joystick.multicast_loopback = _get_bool(
            cp, "joystick", "multicast_loopback", cfg.joystick.multicast_loopback
        )
        cfg.joystick.multicast_staleness_ms = _get_int(
            cp, "joystick", "multicast_staleness_ms", cfg.joystick.multicast_staleness_ms
        )

        cfg.joystick_pan = JoystickAxisSection(
            axis_index=_get_int(cp, "joystick_pan", "axis_index", cfg.joystick_pan.axis_index),
            invert=_get_bool(cp, "joystick_pan", "invert", cfg.joystick_pan.invert),
            deadband=_get_float(cp, "joystick_pan", "deadband", cfg.joystick_pan.deadband),
            velocity=_get_float(cp, "joystick_pan", "velocity", cfg.drive_pan.velocity),
            accel=_get_float(cp, "joystick_pan", "accel", cfg.drive_pan.accel),
            decel=_get_float(cp, "joystick_pan", "decel", cfg.drive_pan.decel),
        )
        cfg.joystick_tilt = JoystickAxisSection(
            axis_index=_get_int(cp, "joystick_tilt", "axis_index", cfg.joystick_tilt.axis_index),
            invert=_get_bool(cp, "joystick_tilt", "invert", cfg.joystick_tilt.invert),
            deadband=_get_float(cp, "joystick_tilt", "deadband", cfg.joystick_tilt.deadband),
            velocity=_get_float(cp, "joystick_tilt", "velocity", cfg.drive_tilt.velocity),
            accel=_get_float(cp, "joystick_tilt", "accel", cfg.drive_tilt.accel),
            decel=_get_float(cp, "joystick_tilt", "decel", cfg.drive_tilt.decel),
        )

        cfg.joystick_buttons = {}
        if cp.has_section("joystick_buttons"):
            for k, v in cp.items("joystick_buttons"):
                try:
                    idx = int(k.strip(), 0)
                except ValueError:
                    continue
                cfg.joystick_buttons[idx] = v.strip()

        cfg.panel_io = PanelIoSection(
            enabled=_get_bool(cp, "panel_io", "enabled", cfg.panel_io.enabled),
            group_addr=_get_str(cp, "panel_io", "group_addr", cfg.panel_io.group_addr),
            port=_get_int(cp, "panel_io", "port", cfg.panel_io.port),
            iface=_get_str(cp, "panel_io", "iface", cfg.panel_io.iface),
            loopback=_get_bool(cp, "panel_io", "loopback", cfg.panel_io.loopback),
            staleness_ms=_get_int(cp, "panel_io", "staleness_ms", cfg.panel_io.staleness_ms),
        )
        cfg.tracker_telemetry = TrackerTelemetrySection(
            enabled=_get_bool(cp, "tracker_telemetry", "enabled", cfg.tracker_telemetry.enabled),
            group_addr=_get_str(cp, "tracker_telemetry", "group_addr", cfg.tracker_telemetry.group_addr),
            port=_get_int(cp, "tracker_telemetry", "port", cfg.tracker_telemetry.port),
            iface=_get_str(cp, "tracker_telemetry", "iface", cfg.tracker_telemetry.iface),
            loopback=_get_bool(cp, "tracker_telemetry", "loopback", cfg.tracker_telemetry.loopback),
            staleness_ms=_get_int(cp, "tracker_telemetry", "staleness_ms", cfg.tracker_telemetry.staleness_ms),
        )
        cfg.tracking_input = TrackingInputSection(
            input_is_angular_error_deg=_get_bool(
                cp, "tracking_input", "input_is_angular_error_deg", cfg.tracking_input.input_is_angular_error_deg
            ),
            require_tracker_timestamp=_get_bool(
                cp, "tracking_input", "require_tracker_timestamp", cfg.tracking_input.require_tracker_timestamp
            ),
            require_mount_feedback=_get_bool(
                cp, "tracking_input", "require_mount_feedback", cfg.tracking_input.require_mount_feedback
            ),
            stale_tracker_timeout_sec=_get_float(
                cp, "tracking_input", "stale_tracker_timeout_sec", cfg.tracking_input.stale_tracker_timeout_sec
            ),
            stale_feedback_timeout_sec=_get_float(
                cp, "tracking_input", "stale_feedback_timeout_sec", cfg.tracking_input.stale_feedback_timeout_sec
            ),
            max_usable_camera_error_deg=_get_float(
                cp, "tracking_input", "max_usable_camera_error_deg", cfg.tracking_input.max_usable_camera_error_deg
            ),
            pan_error_sign=_get_float(cp, "tracking_input", "pan_error_sign", cfg.tracking_input.pan_error_sign),
            tilt_error_sign=_get_float(cp, "tracking_input", "tilt_error_sign", cfg.tracking_input.tilt_error_sign),
        )
        cfg.tracking_estimator = TrackingEstimatorSection(
            filter_type=_get_str(cp, "tracking_estimator", "filter_type", cfg.tracking_estimator.filter_type),
            alpha_pan=_get_float(cp, "tracking_estimator", "alpha_pan", cfg.tracking_estimator.alpha_pan),
            beta_pan=_get_float(cp, "tracking_estimator", "beta_pan", cfg.tracking_estimator.beta_pan),
            gamma_pan=_get_float(cp, "tracking_estimator", "gamma_pan", cfg.tracking_estimator.gamma_pan),
            alpha_tilt=_get_float(cp, "tracking_estimator", "alpha_tilt", cfg.tracking_estimator.alpha_tilt),
            beta_tilt=_get_float(cp, "tracking_estimator", "beta_tilt", cfg.tracking_estimator.beta_tilt),
            gamma_tilt=_get_float(cp, "tracking_estimator", "gamma_tilt", cfg.tracking_estimator.gamma_tilt),
            max_dt_sec=_get_float(cp, "tracking_estimator", "max_dt_sec", cfg.tracking_estimator.max_dt_sec),
            min_dt_sec=_get_float(cp, "tracking_estimator", "min_dt_sec", cfg.tracking_estimator.min_dt_sec),
            measurement_jump_reject_deg=_get_float(
                cp,
                "tracking_estimator",
                "measurement_jump_reject_deg",
                cfg.tracking_estimator.measurement_jump_reject_deg,
            ),
        )
        cfg.tracking_latency = TrackingLatencySection(
            upstream_tracker_latency_sec=_get_float(
                cp,
                "tracking_latency",
                "upstream_tracker_latency_sec",
                cfg.tracking_latency.upstream_tracker_latency_sec,
            ),
            processing_latency_sec=_get_float(
                cp, "tracking_latency", "processing_latency_sec", cfg.tracking_latency.processing_latency_sec
            ),
            tracker_filter_latency_sec=_get_float(
                cp,
                "tracking_latency",
                "tracker_filter_latency_sec",
                cfg.tracking_latency.tracker_filter_latency_sec,
            ),
            command_transport_latency_sec=_get_float(
                cp,
                "tracking_latency",
                "command_transport_latency_sec",
                cfg.tracking_latency.command_transport_latency_sec,
            ),
            drive_response_latency_sec=_get_float(
                cp, "tracking_latency", "drive_response_latency_sec", cfg.tracking_latency.drive_response_latency_sec
            ),
            min_lead_scale=_get_float(
                cp, "tracking_latency", "min_lead_scale", cfg.tracking_latency.min_lead_scale
            ),
            full_lead_error_deg=_get_float(
                cp, "tracking_latency", "full_lead_error_deg", cfg.tracking_latency.full_lead_error_deg
            ),
            closing_lead_scale=_get_float(
                cp, "tracking_latency", "closing_lead_scale", cfg.tracking_latency.closing_lead_scale
            ),
        )
        cfg.tracking_outer_loop = TrackingOuterLoopSection(
            kp_pan=_get_float(cp, "tracking_outer_loop", "kp_pan", cfg.tracking_outer_loop.kp_pan),
            kd_pan=_get_float(cp, "tracking_outer_loop", "kd_pan", cfg.tracking_outer_loop.kd_pan),
            ki_pan=_get_float(cp, "tracking_outer_loop", "ki_pan", cfg.tracking_outer_loop.ki_pan),
            kp_tilt=_get_float(cp, "tracking_outer_loop", "kp_tilt", cfg.tracking_outer_loop.kp_tilt),
            kd_tilt=_get_float(cp, "tracking_outer_loop", "kd_tilt", cfg.tracking_outer_loop.kd_tilt),
            ki_tilt=_get_float(cp, "tracking_outer_loop", "ki_tilt", cfg.tracking_outer_loop.ki_tilt),
            ff_rate_scale_pan=_get_float(
                cp, "tracking_outer_loop", "ff_rate_scale_pan", cfg.tracking_outer_loop.ff_rate_scale_pan
            ),
            ff_rate_scale_tilt=_get_float(
                cp, "tracking_outer_loop", "ff_rate_scale_tilt", cfg.tracking_outer_loop.ff_rate_scale_tilt
            ),
            closing_ff_rate_scale=_get_float(
                cp,
                "tracking_outer_loop",
                "closing_ff_rate_scale",
                cfg.tracking_outer_loop.closing_ff_rate_scale,
            ),
            reversal_ff_rate_scale=_get_float(
                cp,
                "tracking_outer_loop",
                "reversal_ff_rate_scale",
                cfg.tracking_outer_loop.reversal_ff_rate_scale,
            ),
            integral_limit_deg=_get_float(
                cp, "tracking_outer_loop", "integral_limit_deg", cfg.tracking_outer_loop.integral_limit_deg
            ),
            disable_integral_on_saturation=_get_bool(
                cp,
                "tracking_outer_loop",
                "disable_integral_on_saturation",
                cfg.tracking_outer_loop.disable_integral_on_saturation,
            ),
        )
        cfg.tracking_trajectory = TrackingTrajectorySection(
            max_pan_rate_deg_s=_get_float(
                cp, "tracking_trajectory", "max_pan_rate_deg_s", cfg.tracking_trajectory.max_pan_rate_deg_s
            ),
            max_pan_accel_deg_s2=_get_float(
                cp, "tracking_trajectory", "max_pan_accel_deg_s2", cfg.tracking_trajectory.max_pan_accel_deg_s2
            ),
            max_pan_jerk_deg_s3=_get_float(
                cp, "tracking_trajectory", "max_pan_jerk_deg_s3", cfg.tracking_trajectory.max_pan_jerk_deg_s3
            ),
            max_tilt_rate_deg_s=_get_float(
                cp, "tracking_trajectory", "max_tilt_rate_deg_s", cfg.tracking_trajectory.max_tilt_rate_deg_s
            ),
            max_tilt_accel_deg_s2=_get_float(
                cp,
                "tracking_trajectory",
                "max_tilt_accel_deg_s2",
                cfg.tracking_trajectory.max_tilt_accel_deg_s2,
            ),
            max_tilt_jerk_deg_s3=_get_float(
                cp, "tracking_trajectory", "max_tilt_jerk_deg_s3", cfg.tracking_trajectory.max_tilt_jerk_deg_s3
            ),
            max_vector_rate_deg_s=_get_float(
                cp, "tracking_trajectory", "max_vector_rate_deg_s", cfg.tracking_trajectory.max_vector_rate_deg_s
            ),
            max_vector_accel_deg_s2=_get_float(
                cp,
                "tracking_trajectory",
                "max_vector_accel_deg_s2",
                cfg.tracking_trajectory.max_vector_accel_deg_s2,
            ),
            max_vector_jerk_deg_s3=_get_float(
                cp, "tracking_trajectory", "max_vector_jerk_deg_s3", cfg.tracking_trajectory.max_vector_jerk_deg_s3
            ),
            max_following_error_deg=_get_float(
                cp,
                "tracking_trajectory",
                "max_following_error_deg",
                cfg.tracking_trajectory.max_following_error_deg,
            ),
            command_period_sec=_get_float(
                cp, "tracking_trajectory", "command_period_sec", cfg.tracking_trajectory.command_period_sec
            ),
        )
        cfg.tracking_scheduler = TrackingSchedulerSection(
            enabled=_get_bool(cp, "tracking_scheduler", "enabled", cfg.tracking_scheduler.enabled),
            blend_time_sec=_get_float(cp, "tracking_scheduler", "blend_time_sec", cfg.tracking_scheduler.blend_time_sec),
            static_rate_threshold_deg_s=_get_float(
                cp,
                "tracking_scheduler",
                "static_rate_threshold_deg_s",
                cfg.tracking_scheduler.static_rate_threshold_deg_s,
            ),
            static_acquire_error_deg=_get_float(
                cp,
                "tracking_scheduler",
                "static_acquire_error_deg",
                cfg.tracking_scheduler.static_acquire_error_deg,
            ),
            static_settle_error_deg=_get_float(
                cp,
                "tracking_scheduler",
                "static_settle_error_deg",
                cfg.tracking_scheduler.static_settle_error_deg,
            ),
            deadband_vector_deg=_get_float(
                cp, "tracking_scheduler", "deadband_vector_deg", cfg.tracking_scheduler.deadband_vector_deg
            ),
            accel_threshold_deg_s2=_get_float(
                cp,
                "tracking_scheduler",
                "accel_threshold_deg_s2",
                cfg.tracking_scheduler.accel_threshold_deg_s2,
            ),
            reversal_min_rate_deg_s=_get_float(
                cp,
                "tracking_scheduler",
                "reversal_min_rate_deg_s",
                cfg.tracking_scheduler.reversal_min_rate_deg_s,
            ),
            reversal_min_accel_deg_s2=_get_float(
                cp,
                "tracking_scheduler",
                "reversal_min_accel_deg_s2",
                cfg.tracking_scheduler.reversal_min_accel_deg_s2,
            ),
            curvature_min_rate_deg_s=_get_float(
                cp,
                "tracking_scheduler",
                "curvature_min_rate_deg_s",
                cfg.tracking_scheduler.curvature_min_rate_deg_s,
            ),
            min_vector_axis_scale=_get_float(
                cp,
                "tracking_scheduler",
                "min_vector_axis_scale",
                cfg.tracking_scheduler.min_vector_axis_scale,
            ),
            min_vector_axis_error_deg=_get_float(
                cp,
                "tracking_scheduler",
                "min_vector_axis_error_deg",
                cfg.tracking_scheduler.min_vector_axis_error_deg,
            ),
            reversal_dwell_ms=_get_int(
                cp, "tracking_scheduler", "reversal_dwell_ms", cfg.tracking_scheduler.reversal_dwell_ms
            ),
            static_hold_engage_dwell_ms=_get_int(
                cp,
                "tracking_scheduler",
                "static_hold_engage_dwell_ms",
                cfg.tracking_scheduler.static_hold_engage_dwell_ms,
            ),
            static_hold_release_dwell_ms=_get_int(
                cp,
                "tracking_scheduler",
                "static_hold_release_dwell_ms",
                cfg.tracking_scheduler.static_hold_release_dwell_ms,
            ),
            high_speed_enabled=_get_bool(
                cp, "tracking_scheduler", "high_speed_enabled", cfg.tracking_scheduler.high_speed_enabled
            ),
            safe_limited_track_rate_deg_s=_get_float(
                cp,
                "tracking_scheduler",
                "safe_limited_track_rate_deg_s",
                cfg.tracking_scheduler.safe_limited_track_rate_deg_s,
            ),
        )
        cfg.tracking_center_hold = TrackingCenterHoldSection(
            enabled=_get_bool(cp, "tracking_center_hold", "enabled", cfg.tracking_center_hold.enabled),
            max_mount_rate_deg_s=_get_float(
                cp,
                "tracking_center_hold",
                "max_mount_rate_deg_s",
                cfg.tracking_center_hold.max_mount_rate_deg_s,
            ),
            max_los_rate_deg_s=_get_float(
                cp,
                "tracking_center_hold",
                "max_los_rate_deg_s",
                cfg.tracking_center_hold.max_los_rate_deg_s,
            ),
            engage_dwell_ms=_get_int(
                cp, "tracking_center_hold", "engage_dwell_ms", cfg.tracking_center_hold.engage_dwell_ms
            ),
            release_dwell_ms=_get_int(
                cp, "tracking_center_hold", "release_dwell_ms", cfg.tracking_center_hold.release_dwell_ms
            ),
            use_legacy_when_scheduler_disabled=_get_bool(
                cp,
                "tracking_center_hold",
                "use_legacy_when_scheduler_disabled",
                cfg.tracking_center_hold.use_legacy_when_scheduler_disabled,
            ),
        )
        for attr_name in (
            "tracking_profile_static_acquire",
            "tracking_profile_static_settle",
            "tracking_profile_static_hold",
            "tracking_profile_dynamic_0_7",
            "tracking_profile_dynamic_7_15",
            "tracking_profile_dynamic_15_40",
            "tracking_profile_reversal_curved",
        ):
            defaults = getattr(cfg, attr_name)
            section = attr_name
            setattr(
                cfg,
                attr_name,
                TrackingProfileSection(
                    enabled=_get_bool(cp, section, "enabled", defaults.enabled),
                    kp_pan=_get_float(cp, section, "kp_pan", defaults.kp_pan),
                    kd_pan=_get_float(cp, section, "kd_pan", defaults.kd_pan),
                    ki_pan=_get_float(cp, section, "ki_pan", defaults.ki_pan),
                    kp_tilt=_get_float(cp, section, "kp_tilt", defaults.kp_tilt),
                    kd_tilt=_get_float(cp, section, "kd_tilt", defaults.kd_tilt),
                    ki_tilt=_get_float(cp, section, "ki_tilt", defaults.ki_tilt),
                    ff_rate_scale_pan=_get_float(cp, section, "ff_rate_scale_pan", defaults.ff_rate_scale_pan),
                    ff_rate_scale_tilt=_get_float(cp, section, "ff_rate_scale_tilt", defaults.ff_rate_scale_tilt),
                    closing_ff_rate_scale=_get_float(
                        cp, section, "closing_ff_rate_scale", defaults.closing_ff_rate_scale
                    ),
                    reversal_ff_rate_scale=_get_float(
                        cp, section, "reversal_ff_rate_scale", defaults.reversal_ff_rate_scale
                    ),
                    alpha_pan=_get_float(cp, section, "alpha_pan", defaults.alpha_pan),
                    beta_pan=_get_float(cp, section, "beta_pan", defaults.beta_pan),
                    gamma_pan=_get_float(cp, section, "gamma_pan", defaults.gamma_pan),
                    alpha_tilt=_get_float(cp, section, "alpha_tilt", defaults.alpha_tilt),
                    beta_tilt=_get_float(cp, section, "beta_tilt", defaults.beta_tilt),
                    gamma_tilt=_get_float(cp, section, "gamma_tilt", defaults.gamma_tilt),
                    measurement_jump_reject_deg=_get_float(
                        cp, section, "measurement_jump_reject_deg", defaults.measurement_jump_reject_deg
                    ),
                    max_pan_rate_deg_s=_get_float(cp, section, "max_pan_rate_deg_s", defaults.max_pan_rate_deg_s),
                    max_pan_accel_deg_s2=_get_float(
                        cp, section, "max_pan_accel_deg_s2", defaults.max_pan_accel_deg_s2
                    ),
                    max_pan_jerk_deg_s3=_get_float(cp, section, "max_pan_jerk_deg_s3", defaults.max_pan_jerk_deg_s3),
                    max_tilt_rate_deg_s=_get_float(cp, section, "max_tilt_rate_deg_s", defaults.max_tilt_rate_deg_s),
                    max_tilt_accel_deg_s2=_get_float(
                        cp, section, "max_tilt_accel_deg_s2", defaults.max_tilt_accel_deg_s2
                    ),
                    max_tilt_jerk_deg_s3=_get_float(
                        cp, section, "max_tilt_jerk_deg_s3", defaults.max_tilt_jerk_deg_s3
                    ),
                    max_following_error_deg=_get_float(
                        cp, section, "max_following_error_deg", defaults.max_following_error_deg
                    ),
                    vector_coordination_enabled=_get_bool(
                        cp, section, "vector_coordination_enabled", defaults.vector_coordination_enabled
                    ),
                    max_vector_rate_deg_s=_get_float(
                        cp, section, "max_vector_rate_deg_s", defaults.max_vector_rate_deg_s
                    ),
                    max_vector_accel_deg_s2=_get_float(
                        cp, section, "max_vector_accel_deg_s2", defaults.max_vector_accel_deg_s2
                    ),
                    max_vector_jerk_deg_s3=_get_float(
                        cp, section, "max_vector_jerk_deg_s3", defaults.max_vector_jerk_deg_s3
                    ),
                    synchronized_dispatch=_get_bool(
                        cp, section, "synchronized_dispatch", defaults.synchronized_dispatch
                    ),
                    min_lead_scale=_get_float(cp, section, "min_lead_scale", defaults.min_lead_scale),
                    full_lead_error_deg=_get_float(
                        cp, section, "full_lead_error_deg", defaults.full_lead_error_deg
                    ),
                    closing_lead_scale=_get_float(cp, section, "closing_lead_scale", defaults.closing_lead_scale),
                    center_hold_allowed=_get_bool(cp, section, "center_hold_allowed", defaults.center_hold_allowed),
                    profile_scale=_get_float(cp, section, "profile_scale", defaults.profile_scale),
                    jerk_scale=_get_float(cp, section, "jerk_scale", defaults.jerk_scale),
                    integral_limit_deg=_get_float(cp, section, "integral_limit_deg", defaults.integral_limit_deg),
                    disable_integral_on_saturation=_get_bool(
                        cp,
                        section,
                        "disable_integral_on_saturation",
                        defaults.disable_integral_on_saturation,
                    ),
                    high_speed_requires_enable=_get_bool(
                        cp, section, "high_speed_requires_enable", defaults.high_speed_requires_enable
                    ),
                ),
            )
        cfg.tracking_friction = TrackingFrictionSection(
            enable_friction_compensation=_get_bool(
                cp,
                "tracking_friction",
                "enable_friction_compensation",
                cfg.tracking_friction.enable_friction_compensation,
            ),
            pan_friction_rate_bias_deg_s=_get_float(
                cp,
                "tracking_friction",
                "pan_friction_rate_bias_deg_s",
                cfg.tracking_friction.pan_friction_rate_bias_deg_s,
            ),
            tilt_friction_rate_bias_deg_s=_get_float(
                cp,
                "tracking_friction",
                "tilt_friction_rate_bias_deg_s",
                cfg.tracking_friction.tilt_friction_rate_bias_deg_s,
            ),
            friction_enable_threshold_deg_s=_get_float(
                cp,
                "tracking_friction",
                "friction_enable_threshold_deg_s",
                cfg.tracking_friction.friction_enable_threshold_deg_s,
            ),
            friction_hysteresis_deg_s=_get_float(
                cp,
                "tracking_friction",
                "friction_hysteresis_deg_s",
                cfg.tracking_friction.friction_hysteresis_deg_s,
            ),
        )
        cfg.tracking_loss = TrackingLossSection(
            confidence_min=_get_float(cp, "tracking_loss", "confidence_min", cfg.tracking_loss.confidence_min),
            prediction_hold_time_sec=_get_float(
                cp, "tracking_loss", "prediction_hold_time_sec", cfg.tracking_loss.prediction_hold_time_sec
            ),
            lost_rate_decay_time_sec=_get_float(
                cp, "tracking_loss", "lost_rate_decay_time_sec", cfg.tracking_loss.lost_rate_decay_time_sec
            ),
            reacquire_blend_time_sec=_get_float(
                cp, "tracking_loss", "reacquire_blend_time_sec", cfg.tracking_loss.reacquire_blend_time_sec
            ),
            divergence_error_deg=_get_float(
                cp, "tracking_loss", "divergence_error_deg", cfg.tracking_loss.divergence_error_deg
            ),
            divergence_growth_deg=_get_float(
                cp, "tracking_loss", "divergence_growth_deg", cfg.tracking_loss.divergence_growth_deg
            ),
            divergence_cycles=_get_int(cp, "tracking_loss", "divergence_cycles", cfg.tracking_loss.divergence_cycles),
        )
        cfg.tracker_control = TrackerControlSection(
            shadow_mode=_get_bool(cp, "tracker_control", "shadow_mode", cfg.tracker_control.shadow_mode),
            default_tracker_confidence=_get_float(
                cp,
                "tracker_control",
                "default_tracker_confidence",
                cfg.tracker_control.default_tracker_confidence,
            ),
            update_period_ms=_get_int(cp, "tracker_control", "update_period_ms", cfg.tracker_control.update_period_ms),
            latency_comp_sec_default=_get_float(
                cp, "tracker_control", "latency_comp_sec_default", cfg.tracker_control.latency_comp_sec_default
            ),
            lookahead_sec=_get_float(cp, "tracker_control", "lookahead_sec", cfg.tracker_control.lookahead_sec),
            enter_hold_error_deg=_get_float(
                cp, "tracker_control", "enter_hold_error_deg", cfg.tracker_control.enter_hold_error_deg
            ),
            exit_hold_error_deg=_get_float(
                cp, "tracker_control", "exit_hold_error_deg", cfg.tracker_control.exit_hold_error_deg
            ),
            enter_hold_rate_deg_s=_get_float(
                cp, "tracker_control", "enter_hold_rate_deg_s", cfg.tracker_control.enter_hold_rate_deg_s
            ),
            exit_hold_rate_deg_s=_get_float(
                cp, "tracker_control", "exit_hold_rate_deg_s", cfg.tracker_control.exit_hold_rate_deg_s
            ),
            full_gain_error_deg=_get_float(
                cp, "tracker_control", "full_gain_error_deg", cfg.tracker_control.full_gain_error_deg
            ),
            pan_kp_min=_get_float(cp, "tracker_control", "pan_kp_min", cfg.tracker_control.pan_kp_min),
            pan_kp_max=_get_float(cp, "tracker_control", "pan_kp_max", cfg.tracker_control.pan_kp_max),
            tilt_kp_min=_get_float(cp, "tracker_control", "tilt_kp_min", cfg.tracker_control.tilt_kp_min),
            tilt_kp_max=_get_float(cp, "tracker_control", "tilt_kp_max", cfg.tracker_control.tilt_kp_max),
            pan_kd=_get_float(cp, "tracker_control", "pan_kd", cfg.tracker_control.pan_kd),
            tilt_kd=_get_float(cp, "tracker_control", "tilt_kd", cfg.tracker_control.tilt_kd),
            pan_ki=_get_float(cp, "tracker_control", "pan_ki", cfg.tracker_control.pan_ki),
            tilt_ki=_get_float(cp, "tracker_control", "tilt_ki", cfg.tracker_control.tilt_ki),
            pan_integral_limit_deg=_get_float(
                cp, "tracker_control", "pan_integral_limit_deg", cfg.tracker_control.pan_integral_limit_deg
            ),
            tilt_integral_limit_deg=_get_float(
                cp, "tracker_control", "tilt_integral_limit_deg", cfg.tracker_control.tilt_integral_limit_deg
            ),
            pan_ff_gain=_get_float(cp, "tracker_control", "pan_ff_gain", cfg.tracker_control.pan_ff_gain),
            tilt_ff_gain=_get_float(cp, "tracker_control", "tilt_ff_gain", cfg.tracker_control.tilt_ff_gain),
            motion_lead_static_deg=_get_float(
                cp, "tracker_control", "motion_lead_static_deg", cfg.tracker_control.motion_lead_static_deg
            ),
            ff_min_rate_deg_s=_get_float(
                cp, "tracker_control", "ff_min_rate_deg_s", cfg.tracker_control.ff_min_rate_deg_s
            ),
            ff_full_rate_deg_s=_get_float(
                cp, "tracker_control", "ff_full_rate_deg_s", cfg.tracker_control.ff_full_rate_deg_s
            ),
            ff_rate_filter_tau_sec=_get_float(
                cp, "tracker_control", "ff_rate_filter_tau_sec", cfg.tracker_control.ff_rate_filter_tau_sec
            ),
            ff_stability_rate_deg_s=_get_float(
                cp, "tracker_control", "ff_stability_rate_deg_s", cfg.tracker_control.ff_stability_rate_deg_s
            ),
            ff_confidence_ramp_sec=_get_float(
                cp, "tracker_control", "ff_confidence_ramp_sec", cfg.tracker_control.ff_confidence_ramp_sec
            ),
            tracker_jump_reject_deg=_get_float(
                cp, "tracker_control", "tracker_jump_reject_deg", cfg.tracker_control.tracker_jump_reject_deg
            ),
            tracker_max_age_ms=_get_int(
                cp, "tracker_control", "tracker_max_age_ms", cfg.tracker_control.tracker_max_age_ms
            ),
            authority_ramp_sec=_get_float(
                cp, "tracker_control", "authority_ramp_sec", cfg.tracker_control.authority_ramp_sec
            ),
            reacquire_dwell_ms=_get_int(
                cp, "tracker_control", "reacquire_dwell_ms", cfg.tracker_control.reacquire_dwell_ms
            ),
            deadband_pan_deg=_get_float(
                cp, "tracker_control", "deadband_pan_deg", cfg.tracker_control.deadband_pan_deg
            ),
            deadband_tilt_deg=_get_float(
                cp, "tracker_control", "deadband_tilt_deg", cfg.tracker_control.deadband_tilt_deg
            ),
            release_deadband_pan_deg=_get_float(
                cp,
                "tracker_control",
                "release_deadband_pan_deg",
                cfg.tracker_control.release_deadband_pan_deg,
            ),
            release_deadband_tilt_deg=_get_float(
                cp,
                "tracker_control",
                "release_deadband_tilt_deg",
                cfg.tracker_control.release_deadband_tilt_deg,
            ),
            min_command_delta_deg=_get_float(
                cp, "tracker_control", "min_command_delta_deg", cfg.tracker_control.min_command_delta_deg
            ),
            min_feedback_delta_deg=_get_float(
                cp, "tracker_control", "min_feedback_delta_deg", cfg.tracker_control.min_feedback_delta_deg
            ),
            pan_feedback_resolution_deg=_get_float(
                cp,
                "tracker_control",
                "pan_feedback_resolution_deg",
                cfg.tracker_control.pan_feedback_resolution_deg,
            ),
            tilt_feedback_resolution_deg=_get_float(
                cp,
                "tracker_control",
                "tilt_feedback_resolution_deg",
                cfg.tracker_control.tilt_feedback_resolution_deg,
            ),
            pan_tracking_min_move_velocity_deg_s=_get_float(
                cp,
                "tracker_control",
                "pan_tracking_min_move_velocity_deg_s",
                cfg.tracker_control.pan_tracking_min_move_velocity_deg_s,
            ),
            tilt_tracking_min_move_velocity_deg_s=_get_float(
                cp,
                "tracker_control",
                "tilt_tracking_min_move_velocity_deg_s",
                cfg.tracker_control.tilt_tracking_min_move_velocity_deg_s,
            ),
            integer_velocity_burst_min_deg_s=_get_float(
                cp,
                "tracker_control",
                "integer_velocity_burst_min_deg_s",
                cfg.tracker_control.integer_velocity_burst_min_deg_s,
            ),
            vector_dispatch_window_ms=_get_int(
                cp, "tracker_control", "vector_dispatch_window_ms", cfg.tracker_control.vector_dispatch_window_ms
            ),
            vector_priority_rate_deg_s=_get_float(
                cp, "tracker_control", "vector_priority_rate_deg_s", cfg.tracker_control.vector_priority_rate_deg_s
            ),
            vector_rebalance_streak_threshold=_get_int(
                cp,
                "tracker_control",
                "vector_rebalance_streak_threshold",
                cfg.tracker_control.vector_rebalance_streak_threshold,
            ),
            vector_rebalance_score_margin=_get_float(
                cp,
                "tracker_control",
                "vector_rebalance_score_margin",
                cfg.tracker_control.vector_rebalance_score_margin,
            ),
            vector_max_wait_cycles=_get_int(
                cp, "tracker_control", "vector_max_wait_cycles", cfg.tracker_control.vector_max_wait_cycles
            ),
            vector_plan_hold_cycles=_get_int(
                cp, "tracker_control", "vector_plan_hold_cycles", cfg.tracker_control.vector_plan_hold_cycles
            ),
            vector_plan_hold_min_error_deg=_get_float(
                cp,
                "tracker_control",
                "vector_plan_hold_min_error_deg",
                cfg.tracker_control.vector_plan_hold_min_error_deg,
            ),
            vector_command_delta_scale=_get_float(
                cp,
                "tracker_control",
                "vector_command_delta_scale",
                cfg.tracker_control.vector_command_delta_scale,
            ),
            vector_command_delta_recent_ms=_get_int(
                cp,
                "tracker_control",
                "vector_command_delta_recent_ms",
                cfg.tracker_control.vector_command_delta_recent_ms,
            ),
            vector_max_target_offset_deg=_get_float(
                cp,
                "tracker_control",
                "vector_max_target_offset_deg",
                cfg.tracker_control.vector_max_target_offset_deg,
            ),
            feedback_timeout_ms=_get_int(
                cp, "tracker_control", "feedback_timeout_ms", cfg.tracker_control.feedback_timeout_ms
            ),
            max_step_pan_deg=_get_float(cp, "tracker_control", "max_step_pan_deg", cfg.tracker_control.max_step_pan_deg),
            max_step_tilt_deg=_get_float(
                cp, "tracker_control", "max_step_tilt_deg", cfg.tracker_control.max_step_tilt_deg
            ),
            max_rate_pan_deg_s=_get_float(
                cp, "tracker_control", "max_rate_pan_deg_s", cfg.tracker_control.max_rate_pan_deg_s
            ),
            max_rate_tilt_deg_s=_get_float(
                cp, "tracker_control", "max_rate_tilt_deg_s", cfg.tracker_control.max_rate_tilt_deg_s
            ),
            ff_gain_pan=_get_float(cp, "tracker_control", "ff_gain_pan", cfg.tracker_control.ff_gain_pan),
            ff_gain_tilt=_get_float(cp, "tracker_control", "ff_gain_tilt", cfg.tracker_control.ff_gain_tilt),
            velocity_filter_alpha=_get_float(
                cp, "tracker_control", "velocity_filter_alpha", cfg.tracker_control.velocity_filter_alpha
            ),
            error_filter_alpha=_get_float(
                cp, "tracker_control", "error_filter_alpha", cfg.tracker_control.error_filter_alpha
            ),
            prediction_lookahead_ms=_get_int(
                cp, "tracker_control", "prediction_lookahead_ms", cfg.tracker_control.prediction_lookahead_ms
            ),
            require_feedback_advance=_get_bool(
                cp, "tracker_control", "require_feedback_advance", cfg.tracker_control.require_feedback_advance
            ),
            drive_profile_enabled=_get_bool(
                cp, "tracker_control", "drive_profile_enabled", cfg.tracker_control.drive_profile_enabled
            ),
            drive_profile_report_interval_sec=_get_float(
                cp,
                "tracker_control",
                "drive_profile_report_interval_sec",
                cfg.tracker_control.drive_profile_report_interval_sec,
            ),
            drive_profile_sample_window=_get_int(
                cp, "tracker_control", "drive_profile_sample_window", cfg.tracker_control.drive_profile_sample_window
            ),
            drive_profile_motion_threshold_deg=_get_float(
                cp,
                "tracker_control",
                "drive_profile_motion_threshold_deg",
                cfg.tracker_control.drive_profile_motion_threshold_deg,
            ),
        )
        cfg.tracker_adaptive_drive = TrackerAdaptiveDriveSection(
            enabled=_get_bool(
                cp, "tracker_adaptive_drive", "enabled", cfg.tracker_adaptive_drive.enabled
            ),
            velocity_min_scale=_get_float(
                cp,
                "tracker_adaptive_drive",
                "velocity_min_scale",
                cfg.tracker_adaptive_drive.velocity_min_scale,
            ),
            velocity_max_scale=_get_float(
                cp,
                "tracker_adaptive_drive",
                "velocity_max_scale",
                cfg.tracker_adaptive_drive.velocity_max_scale,
            ),
            accel_min_scale=_get_float(
                cp,
                "tracker_adaptive_drive",
                "accel_min_scale",
                cfg.tracker_adaptive_drive.accel_min_scale,
            ),
            accel_max_scale=_get_float(
                cp,
                "tracker_adaptive_drive",
                "accel_max_scale",
                cfg.tracker_adaptive_drive.accel_max_scale,
            ),
            error_low_deg=_get_float(
                cp, "tracker_adaptive_drive", "error_low_deg", cfg.tracker_adaptive_drive.error_low_deg
            ),
            error_high_deg=_get_float(
                cp, "tracker_adaptive_drive", "error_high_deg", cfg.tracker_adaptive_drive.error_high_deg
            ),
            catchup_error_deg=_get_float(
                cp,
                "tracker_adaptive_drive",
                "catchup_error_deg",
                cfg.tracker_adaptive_drive.catchup_error_deg,
            ),
            velocity_catchup_frac=_get_float(
                cp,
                "tracker_adaptive_drive",
                "velocity_catchup_frac",
                cfg.tracker_adaptive_drive.velocity_catchup_frac,
            ),
        )
        cfg.tracker_profile_selection = TrackerProfileSelectionSection(
            mode=_normalize_tracker_profile_mode(
                _get_str(cp, "tracker_profile_selection", "mode", cfg.tracker_profile_selection.mode)
            ),
            manual_profile=_normalize_tracker_profile_name(
                _get_str(
                    cp,
                    "tracker_profile_selection",
                    "manual_profile",
                    cfg.tracker_profile_selection.manual_profile,
                )
            ),
            dwell_ms=_get_int(cp, "tracker_profile_selection", "dwell_ms", cfg.tracker_profile_selection.dwell_ms),
            blend_ms=_get_int(cp, "tracker_profile_selection", "blend_ms", cfg.tracker_profile_selection.blend_ms),
            static_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "static_speed_deg_s",
                cfg.tracker_profile_selection.static_speed_deg_s,
            ),
            crawl_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "crawl_speed_deg_s",
                cfg.tracker_profile_selection.crawl_speed_deg_s,
            ),
            creep_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "creep_speed_deg_s",
                cfg.tracker_profile_selection.creep_speed_deg_s,
            ),
            wobble_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "wobble_speed_deg_s",
                cfg.tracker_profile_selection.wobble_speed_deg_s,
            ),
            medium_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "medium_speed_deg_s",
                cfg.tracker_profile_selection.medium_speed_deg_s,
            ),
            medium_fast_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "medium_fast_speed_deg_s",
                cfg.tracker_profile_selection.medium_fast_speed_deg_s,
            ),
            fast_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "fast_speed_deg_s",
                cfg.tracker_profile_selection.fast_speed_deg_s,
            ),
            very_fast_speed_deg_s=_get_float(
                cp,
                "tracker_profile_selection",
                "very_fast_speed_deg_s",
                cfg.tracker_profile_selection.very_fast_speed_deg_s,
            ),
            static_error_deg=_get_float(
                cp,
                "tracker_profile_selection",
                "static_error_deg",
                cfg.tracker_profile_selection.static_error_deg,
            ),
            medium_error_deg=_get_float(
                cp,
                "tracker_profile_selection",
                "medium_error_deg",
                cfg.tracker_profile_selection.medium_error_deg,
            ),
            medium_fast_error_deg=_get_float(
                cp,
                "tracker_profile_selection",
                "medium_fast_error_deg",
                cfg.tracker_profile_selection.medium_fast_error_deg,
            ),
            fast_error_deg=_get_float(
                cp,
                "tracker_profile_selection",
                "fast_error_deg",
                cfg.tracker_profile_selection.fast_error_deg,
            ),
            very_fast_error_deg=_get_float(
                cp,
                "tracker_profile_selection",
                "very_fast_error_deg",
                cfg.tracker_profile_selection.very_fast_error_deg,
            ),
            static_stability_ms=_get_int(
                cp,
                "tracker_profile_selection",
                "static_stability_ms",
                cfg.tracker_profile_selection.static_stability_ms,
            ),
            wobble_sign_flip_window_ms=_get_int(
                cp,
                "tracker_profile_selection",
                "wobble_sign_flip_window_ms",
                cfg.tracker_profile_selection.wobble_sign_flip_window_ms,
            ),
            wobble_sign_flip_count=_get_int(
                cp,
                "tracker_profile_selection",
                "wobble_sign_flip_count",
                cfg.tracker_profile_selection.wobble_sign_flip_count,
            ),
        )
        defaults = _default_tracker_profiles(cfg)
        cfg.tracker_profiles = TrackerProfilesSection(
            crawl=_load_tracker_motion_profile(cp, "tracker_profile_crawl", defaults.crawl),
            creep=_load_tracker_motion_profile(cp, "tracker_profile_creep", defaults.creep),
            static=_load_tracker_motion_profile(cp, "tracker_profile_static", defaults.static),
            wobble=_load_tracker_motion_profile(cp, "tracker_profile_wobble", defaults.wobble),
            medium=_load_tracker_motion_profile(cp, "tracker_profile_medium", defaults.medium),
            medium_fast=_load_tracker_motion_profile(cp, "tracker_profile_medium_fast", defaults.medium_fast),
            fast=_load_tracker_motion_profile(cp, "tracker_profile_fast", defaults.fast),
            very_fast=_load_tracker_motion_profile(cp, "tracker_profile_very_fast", defaults.very_fast),
        )
        cfg.camera_telemetry = CameraTelemetrySection(
            enabled=_get_bool(cp, "camera_telemetry", "enabled", cfg.camera_telemetry.enabled),
            group_addr=_get_str(cp, "camera_telemetry", "group_addr", cfg.camera_telemetry.group_addr),
            port=_get_int(cp, "camera_telemetry", "port", cfg.camera_telemetry.port),
            iface=_get_str(cp, "camera_telemetry", "iface", cfg.camera_telemetry.iface),
            loopback=_get_bool(cp, "camera_telemetry", "loopback", cfg.camera_telemetry.loopback),
            staleness_ms=_get_int(cp, "camera_telemetry", "staleness_ms", cfg.camera_telemetry.staleness_ms),
        )
        cfg.imu_telemetry = ImuTelemetrySection(
            enabled=_get_bool(cp, "imu_telemetry", "enabled", cfg.imu_telemetry.enabled),
            group_addr=_get_str(cp, "imu_telemetry", "group_addr", cfg.imu_telemetry.group_addr),
            port=_get_int(cp, "imu_telemetry", "port", cfg.imu_telemetry.port),
            iface=_get_str(cp, "imu_telemetry", "iface", cfg.imu_telemetry.iface),
            loopback=_get_bool(cp, "imu_telemetry", "loopback", cfg.imu_telemetry.loopback),
            staleness_ms=_get_int(cp, "imu_telemetry", "staleness_ms", cfg.imu_telemetry.staleness_ms),
            root_topic=_get_str(cp, "imu_telemetry", "root_topic", cfg.imu_telemetry.root_topic),
        )
        cfg.wcs_status_multicast = WcsStatusMulticastSection(
            enabled=_get_bool(cp, "wcs_status_multicast", "enabled", cfg.wcs_status_multicast.enabled),
            group_addr=_get_str(cp, "wcs_status_multicast", "group_addr", cfg.wcs_status_multicast.group_addr),
            port=_get_int(cp, "wcs_status_multicast", "port", cfg.wcs_status_multicast.port),
            iface=_get_str(cp, "wcs_status_multicast", "iface", cfg.wcs_status_multicast.iface),
            loopback=_get_bool(cp, "wcs_status_multicast", "loopback", cfg.wcs_status_multicast.loopback),
            ttl=_get_int(cp, "wcs_status_multicast", "ttl", cfg.wcs_status_multicast.ttl),
            cadence_ms=_get_int(cp, "wcs_status_multicast", "cadence_ms", cfg.wcs_status_multicast.cadence_ms),
            topic_id=_get_int(cp, "wcs_status_multicast", "topic_id", cfg.wcs_status_multicast.topic_id),
            source=_get_str(cp, "wcs_status_multicast", "source", cfg.wcs_status_multicast.source),
            instance=_get_str(cp, "wcs_status_multicast", "instance", cfg.wcs_status_multicast.instance),
        )
        cfg.validate()
        return cfg

    def validate(self) -> List[str]:
        errors: List[str] = []
        for axis_name, drive in (("PAN", self.drive_pan), ("TILT", self.drive_tilt)):
            error = _drive_limit_order_error(axis_name, drive)
            if error:
                errors.append(error)
        self.config_errors = errors
        return list(errors)

    def axis_limit_error(self, axis: str) -> Optional[str]:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return None
        drive = self.drive_pan if axis_name == "PAN" else self.drive_tilt
        return _drive_limit_order_error(axis_name, drive)

    def save(self, path: str) -> None:
        """
        @brief      Persist the current configuration object to an INI file.
        @details    The method serializes every configuration subsection into the
                    expected INI layout used by the application. Existing files are
                    replaced with the freshly generated content.
        @param[in]  path str Output path for the INI file.
        @return     None
        @note       The caller is responsible for choosing a writable location.
        """
        errors = self.validate()
        if errors:
            raise ValueError("; ".join(errors))

        cp = configparser.ConfigParser()
        cp["app"] = {
            "simulated_telemetry": str(self.app.simulated_telemetry).lower(),
            "log_dir": self.app.log_dir,
            "console_logging": str(self.app.console_logging).lower(),
        }
        cp["ui"] = {
            "font_point_size": str(self.ui.font_point_size),
            "theme": self.ui.theme,
        }
        cp["transport"] = {
            "group_addr": self.transport.group_addr,
            "port": str(self.transport.port),
            "iface": self.transport.iface,
            "loopback": str(self.transport.loopback).lower(),
            "staleness_ms": str(self.transport.staleness_ms),
            "recvbuf_bytes": str(self.transport.recvbuf_bytes),
            "drop_stale": "1" if self.transport.drop_stale else "0",
            "drop_out_of_order": "1" if self.transport.drop_out_of_order else "0",
        }
        cp["command_tcp"] = {
            "enabled": str(self.command_tcp.enabled).lower(),
            "lcu_ip": self.command_tcp.lcu_ip,
            "lcu_port": str(self.command_tcp.lcu_port),
            "bind_ip": self.command_tcp.bind_ip,
            "connect_timeout_ms": str(self.command_tcp.connect_timeout_ms),
            "reconnect_delay_ms": str(self.command_tcp.reconnect_delay_ms),
        }
        cp["topics"] = {
            "telemetry_topic_ids": ",".join(str(v) for v in self.topics.telemetry_topic_ids),
        }
        cp["telemetry"] = {
            "pan_axis_state_path": self.telemetry.pan_axis_state_path,
            "pan_fault_status_path": self.telemetry.pan_fault_status_path,
            "tilt_axis_state_path": self.telemetry.tilt_axis_state_path,
            "tilt_fault_status_path": self.telemetry.tilt_fault_status_path,
            "pan_actual_deg_path": self.telemetry.pan_actual_deg_path,
            "tilt_actual_deg_path": self.telemetry.tilt_actual_deg_path,
            "allow_target_pos_as_actual_feedback": str(
                self.telemetry.allow_target_pos_as_actual_feedback
            ).lower(),
        }
        cp["dio"] = {
            "pan_limit_min_di": str(self.dio.pan_limit_min_di),
            "pan_limit_max_di": str(self.dio.pan_limit_max_di),
            "tilt_limit_min_di": str(self.dio.tilt_limit_min_di),
            "tilt_limit_max_di": str(self.dio.tilt_limit_max_di),
        }
        cp["safety"] = {"critical_fault_fields": ",".join(self.safety.critical_fault_fields)}
        cp["drive_pan"] = {
            "min_deg": str(self.drive_pan.min_deg),
            "max_deg": str(self.drive_pan.max_deg),
            "step_deg": str(self.drive_pan.step_deg),
            "zero_offset_deg": str(self.drive_pan.zero_offset_deg),
            "velocity": str(self.drive_pan.velocity),
            "accel": str(self.drive_pan.accel),
            "decel": str(self.drive_pan.decel),
        }
        cp["drive_tilt"] = {
            "min_deg": str(self.drive_tilt.min_deg),
            "max_deg": str(self.drive_tilt.max_deg),
            "step_deg": str(self.drive_tilt.step_deg),
            "zero_offset_deg": str(self.drive_tilt.zero_offset_deg),
            "velocity": str(self.drive_tilt.velocity),
            "accel": str(self.drive_tilt.accel),
            "decel": str(self.drive_tilt.decel),
        }
        cp["home_pan"] = {
            "velocity": str(self.home_pan.velocity),
            "accel": str(self.home_pan.accel),
        }
        cp["home_tilt"] = {
            "velocity": str(self.home_tilt.velocity),
            "accel": str(self.home_tilt.accel),
        }
        cp["joystick"] = {
            "enabled": str(self.joystick.enabled).lower(),
            "poll_hz": str(self.joystick.poll_hz),
            "device_index": str(self.joystick.device_index),
            "joystick_type": self.joystick.joystick_type,
            "multicast_group_addr": self.joystick.multicast_group_addr,
            "multicast_port": str(self.joystick.multicast_port),
            "multicast_iface": self.joystick.multicast_iface,
            "multicast_loopback": str(self.joystick.multicast_loopback).lower(),
            "multicast_staleness_ms": str(self.joystick.multicast_staleness_ms),
        }
        cp["joystick_pan"] = {
            "axis_index": str(self.joystick_pan.axis_index),
            "invert": str(self.joystick_pan.invert).lower(),
            "deadband": str(self.joystick_pan.deadband),
            "velocity": str(self.joystick_pan.velocity),
            "accel": str(self.joystick_pan.accel),
            "decel": str(self.joystick_pan.decel),
        }
        cp["joystick_tilt"] = {
            "axis_index": str(self.joystick_tilt.axis_index),
            "invert": str(self.joystick_tilt.invert).lower(),
            "deadband": str(self.joystick_tilt.deadband),
            "velocity": str(self.joystick_tilt.velocity),
            "accel": str(self.joystick_tilt.accel),
            "decel": str(self.joystick_tilt.decel),
        }
        cp["joystick_buttons"] = {str(k): v for k, v in sorted(self.joystick_buttons.items())}
        cp["panel_io"] = {
            "enabled": str(self.panel_io.enabled).lower(),
            "group_addr": self.panel_io.group_addr,
            "port": str(self.panel_io.port),
            "iface": self.panel_io.iface,
            "loopback": str(self.panel_io.loopback).lower(),
            "staleness_ms": str(self.panel_io.staleness_ms),
        }
        cp["tracker_telemetry"] = {
            "enabled": str(self.tracker_telemetry.enabled).lower(),
            "group_addr": self.tracker_telemetry.group_addr,
            "port": str(self.tracker_telemetry.port),
            "iface": self.tracker_telemetry.iface,
            "loopback": str(self.tracker_telemetry.loopback).lower(),
            "staleness_ms": str(self.tracker_telemetry.staleness_ms),
        }
        cp["tracking_input"] = {
            "input_is_angular_error_deg": str(self.tracking_input.input_is_angular_error_deg).lower(),
            "require_tracker_timestamp": str(self.tracking_input.require_tracker_timestamp).lower(),
            "require_mount_feedback": str(self.tracking_input.require_mount_feedback).lower(),
            "stale_tracker_timeout_sec": str(self.tracking_input.stale_tracker_timeout_sec),
            "stale_feedback_timeout_sec": str(self.tracking_input.stale_feedback_timeout_sec),
            "max_usable_camera_error_deg": str(self.tracking_input.max_usable_camera_error_deg),
            "pan_error_sign": str(self.tracking_input.pan_error_sign),
            "tilt_error_sign": str(self.tracking_input.tilt_error_sign),
        }
        cp["tracking_estimator"] = {
            "filter_type": self.tracking_estimator.filter_type,
            "alpha_pan": str(self.tracking_estimator.alpha_pan),
            "beta_pan": str(self.tracking_estimator.beta_pan),
            "gamma_pan": str(self.tracking_estimator.gamma_pan),
            "alpha_tilt": str(self.tracking_estimator.alpha_tilt),
            "beta_tilt": str(self.tracking_estimator.beta_tilt),
            "gamma_tilt": str(self.tracking_estimator.gamma_tilt),
            "max_dt_sec": str(self.tracking_estimator.max_dt_sec),
            "min_dt_sec": str(self.tracking_estimator.min_dt_sec),
            "measurement_jump_reject_deg": str(self.tracking_estimator.measurement_jump_reject_deg),
        }
        cp["tracking_trajectory"] = {
            "max_pan_rate_deg_s": str(self.tracking_trajectory.max_pan_rate_deg_s),
            "max_pan_accel_deg_s2": str(self.tracking_trajectory.max_pan_accel_deg_s2),
            "max_pan_jerk_deg_s3": str(self.tracking_trajectory.max_pan_jerk_deg_s3),
            "max_tilt_rate_deg_s": str(self.tracking_trajectory.max_tilt_rate_deg_s),
            "max_tilt_accel_deg_s2": str(self.tracking_trajectory.max_tilt_accel_deg_s2),
            "max_tilt_jerk_deg_s3": str(self.tracking_trajectory.max_tilt_jerk_deg_s3),
            "max_vector_rate_deg_s": str(self.tracking_trajectory.max_vector_rate_deg_s),
            "max_vector_accel_deg_s2": str(self.tracking_trajectory.max_vector_accel_deg_s2),
            "max_vector_jerk_deg_s3": str(self.tracking_trajectory.max_vector_jerk_deg_s3),
            "max_following_error_deg": str(self.tracking_trajectory.max_following_error_deg),
            "command_period_sec": str(self.tracking_trajectory.command_period_sec),
        }
        cp["tracking_loss"] = {
            "confidence_min": str(self.tracking_loss.confidence_min),
            "prediction_hold_time_sec": str(self.tracking_loss.prediction_hold_time_sec),
            "lost_rate_decay_time_sec": str(self.tracking_loss.lost_rate_decay_time_sec),
            "reacquire_blend_time_sec": str(self.tracking_loss.reacquire_blend_time_sec),
            "divergence_error_deg": str(self.tracking_loss.divergence_error_deg),
            "divergence_growth_deg": str(self.tracking_loss.divergence_growth_deg),
            "divergence_cycles": str(self.tracking_loss.divergence_cycles),
        }
        cp["tracking_latency"] = {
            "upstream_tracker_latency_sec": str(self.tracking_latency.upstream_tracker_latency_sec),
            "processing_latency_sec": str(self.tracking_latency.processing_latency_sec),
            "tracker_filter_latency_sec": str(self.tracking_latency.tracker_filter_latency_sec),
            "command_transport_latency_sec": str(self.tracking_latency.command_transport_latency_sec),
            "drive_response_latency_sec": str(self.tracking_latency.drive_response_latency_sec),
            "min_lead_scale": str(self.tracking_latency.min_lead_scale),
            "full_lead_error_deg": str(self.tracking_latency.full_lead_error_deg),
            "closing_lead_scale": str(self.tracking_latency.closing_lead_scale),
        }
        cp["tracker_control"] = {
            "shadow_mode": str(self.tracker_control.shadow_mode).lower(),
            "default_tracker_confidence": str(self.tracker_control.default_tracker_confidence),
            "update_period_ms": str(self.tracker_control.update_period_ms),
            "latency_comp_sec_default": str(self.tracker_control.latency_comp_sec_default),
            "lookahead_sec": str(self.tracker_control.lookahead_sec),
            "enter_hold_error_deg": str(self.tracker_control.enter_hold_error_deg),
            "exit_hold_error_deg": str(self.tracker_control.exit_hold_error_deg),
            "enter_hold_rate_deg_s": str(self.tracker_control.enter_hold_rate_deg_s),
            "exit_hold_rate_deg_s": str(self.tracker_control.exit_hold_rate_deg_s),
            "full_gain_error_deg": str(self.tracker_control.full_gain_error_deg),
            "pan_kp_min": str(self.tracker_control.pan_kp_min),
            "pan_kp_max": str(self.tracker_control.pan_kp_max),
            "tilt_kp_min": str(self.tracker_control.tilt_kp_min),
            "tilt_kp_max": str(self.tracker_control.tilt_kp_max),
            "pan_kd": str(self.tracker_control.pan_kd),
            "tilt_kd": str(self.tracker_control.tilt_kd),
            "pan_ki": str(self.tracker_control.pan_ki),
            "tilt_ki": str(self.tracker_control.tilt_ki),
            "pan_integral_limit_deg": str(self.tracker_control.pan_integral_limit_deg),
            "tilt_integral_limit_deg": str(self.tracker_control.tilt_integral_limit_deg),
            "pan_ff_gain": str(self.tracker_control.pan_ff_gain),
            "tilt_ff_gain": str(self.tracker_control.tilt_ff_gain),
            "motion_lead_static_deg": str(self.tracker_control.motion_lead_static_deg),
            "ff_min_rate_deg_s": str(self.tracker_control.ff_min_rate_deg_s),
            "ff_full_rate_deg_s": str(self.tracker_control.ff_full_rate_deg_s),
            "ff_rate_filter_tau_sec": str(self.tracker_control.ff_rate_filter_tau_sec),
            "ff_stability_rate_deg_s": str(self.tracker_control.ff_stability_rate_deg_s),
            "ff_confidence_ramp_sec": str(self.tracker_control.ff_confidence_ramp_sec),
            "tracker_jump_reject_deg": str(self.tracker_control.tracker_jump_reject_deg),
            "tracker_max_age_ms": str(self.tracker_control.tracker_max_age_ms),
            "authority_ramp_sec": str(self.tracker_control.authority_ramp_sec),
            "reacquire_dwell_ms": str(self.tracker_control.reacquire_dwell_ms),
            "release_deadband_pan_deg": str(self.tracker_control.release_deadband_pan_deg),
            "release_deadband_tilt_deg": str(self.tracker_control.release_deadband_tilt_deg),
            "min_command_delta_deg": str(self.tracker_control.min_command_delta_deg),
            "min_feedback_delta_deg": str(self.tracker_control.min_feedback_delta_deg),
            "pan_feedback_resolution_deg": str(self.tracker_control.pan_feedback_resolution_deg),
            "tilt_feedback_resolution_deg": str(self.tracker_control.tilt_feedback_resolution_deg),
            "pan_tracking_min_move_velocity_deg_s": str(self.tracker_control.pan_tracking_min_move_velocity_deg_s),
            "tilt_tracking_min_move_velocity_deg_s": str(self.tracker_control.tilt_tracking_min_move_velocity_deg_s),
            "integer_velocity_burst_min_deg_s": str(self.tracker_control.integer_velocity_burst_min_deg_s),
            "vector_dispatch_window_ms": str(self.tracker_control.vector_dispatch_window_ms),
            "vector_priority_rate_deg_s": str(self.tracker_control.vector_priority_rate_deg_s),
            "vector_rebalance_streak_threshold": str(self.tracker_control.vector_rebalance_streak_threshold),
            "vector_rebalance_score_margin": str(self.tracker_control.vector_rebalance_score_margin),
            "vector_max_wait_cycles": str(self.tracker_control.vector_max_wait_cycles),
            "vector_plan_hold_cycles": str(self.tracker_control.vector_plan_hold_cycles),
            "vector_plan_hold_min_error_deg": str(self.tracker_control.vector_plan_hold_min_error_deg),
            "vector_command_delta_scale": str(self.tracker_control.vector_command_delta_scale),
            "vector_command_delta_recent_ms": str(self.tracker_control.vector_command_delta_recent_ms),
            "vector_max_target_offset_deg": str(self.tracker_control.vector_max_target_offset_deg),
            "feedback_timeout_ms": str(self.tracker_control.feedback_timeout_ms),
            "drive_profile_enabled": str(self.tracker_control.drive_profile_enabled).lower(),
            "drive_profile_report_interval_sec": str(self.tracker_control.drive_profile_report_interval_sec),
            "drive_profile_sample_window": str(self.tracker_control.drive_profile_sample_window),
            "drive_profile_motion_threshold_deg": str(self.tracker_control.drive_profile_motion_threshold_deg),
        }
        cp["camera_telemetry"] = {
            "enabled": str(self.camera_telemetry.enabled).lower(),
            "group_addr": self.camera_telemetry.group_addr,
            "port": str(self.camera_telemetry.port),
            "iface": self.camera_telemetry.iface,
            "loopback": str(self.camera_telemetry.loopback).lower(),
            "staleness_ms": str(self.camera_telemetry.staleness_ms),
        }
        cp["imu_telemetry"] = {
            "enabled": str(self.imu_telemetry.enabled).lower(),
            "group_addr": self.imu_telemetry.group_addr,
            "port": str(self.imu_telemetry.port),
            "iface": self.imu_telemetry.iface,
            "loopback": str(self.imu_telemetry.loopback).lower(),
            "staleness_ms": str(self.imu_telemetry.staleness_ms),
            "root_topic": self.imu_telemetry.root_topic,
        }
        cp["wcs_status_multicast"] = {
            "enabled": str(self.wcs_status_multicast.enabled).lower(),
            "group_addr": self.wcs_status_multicast.group_addr,
            "port": str(self.wcs_status_multicast.port),
            "iface": self.wcs_status_multicast.iface,
            "loopback": str(self.wcs_status_multicast.loopback).lower(),
            "ttl": str(self.wcs_status_multicast.ttl),
            "cadence_ms": str(self.wcs_status_multicast.cadence_ms),
            "topic_id": str(self.wcs_status_multicast.topic_id),
            "source": self.wcs_status_multicast.source,
            "instance": self.wcs_status_multicast.instance,
        }
        Path(path).write_text(_to_ini_string(cp), encoding="utf-8")

def _to_ini_string(cp: configparser.ConfigParser) -> str:
    """@brief Render a populated ConfigParser instance into INI text."""
    from io import StringIO

    buf = StringIO()
    cp.write(buf)
    return buf.getvalue()


def _drive_limit_order_error(axis_name: str, drive: DriveSection) -> Optional[str]:
    min_deg = float(drive.min_deg)
    max_deg = float(drive.max_deg)
    if min_deg > max_deg:
        return f"{axis_name} CONFIG INVALID: min_deg ({min_deg:.3f}) > max_deg ({max_deg:.3f})"
    return None
