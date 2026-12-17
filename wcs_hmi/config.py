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
class TrackingSection:
    """@class TrackingSection @brief High-level vector tracking runtime settings."""
    mode: str = "vector"
    enabled: bool = False
    control_loop_hz: int = 50
    # Gate rate for the tracking requirement (D-01): the vector_control envelope
    # below must structurally support reaching this rate with margin, or
    # AppConfig.validate() will fail with an actionable error.
    required_max_rate_deg_s: float = 7.0
    # Feedback-age mode-transition thresholds (D-04). Previously duplicated as
    # independent 500_000us / 300_000us literals in vector_servo_controller.py.
    feedback_lost_timeout_ms: int = 500
    feedback_degraded_timeout_ms: int = 300


@dataclass
class TrackingGuardSection:
    """@class TrackingGuardSection @brief Divergence and reacquisition safety settings for tracker input."""
    enabled: bool = True
    reacquire_valid_frames: int = 6
    max_divergence_deg: float = 0.30
    max_axis_divergence_deg: float = 0.20
    # Must stay above tracking.required_max_rate_deg_s (validated below) or a
    # legitimate fast-moving target gets perpetually rejected as "diverged."
    # The old 2.0 deg/s default predated the 7 deg/s tracking requirement.
    max_divergence_rate_deg_s: float = 9.0
    reacquire_rate_scale: float = 0.35
    reacquire_accel_scale: float = 0.25
    reacquire_ramp_sec: float = 0.40


@dataclass
class TrackerSettleAlertSection:
    """@class TrackerSettleAlertSection @brief Audible cue settings when tracker slew settles near target."""
    enabled: bool = True
    error_threshold_deg: float = 0.8
    stable_dwell_ms: int = 1000
    beep_hz: int = 1000
    beep_duration_ms: int = 200


@dataclass
class CommandOutputSection:
    """@class CommandOutputSection @brief Tracker command emission cadence settings."""
    command_emit_min_period_sec: float = 0.03
    command_emit_max_period_sec: float = 0.10
    emit_only_on_quantum: bool = True
    pair_axis_commands: bool = True


@dataclass
class VectorControlSection:
    """@class VectorControlSection @brief Vector controller gains and motion limits."""
    vector_kp: float = 0.8
    vector_kd_opening: float = 0.25
    vector_ff: float = 0.65
    # Envelope raised from the historical 3.5/3.0/3.5/5.0 defaults so the
    # controller can structurally reach the 7 deg/s tracking requirement with
    # margin (D-01). The rate:accel:jerk ratios established by the original
    # tuning (~1:0.86:1.43) are preserved rather than scaled arbitrarily:
    #   accel  ~= 0.9  * rate   (was 3.0/3.5 = 0.857)
    #   decel  ~= 1.0  * rate   (was 3.5/3.5 = 1.0)
    #   jerk   ~= 1.43 * rate   (was 5.0/3.5 = 1.43)
    vector_max_rate_deg_s: float = 9.0
    vector_max_accel_deg_s2: float = 8.0
    vector_max_decel_deg_s2: float = 9.0
    vector_max_jerk_deg_s3: float = 13.0
    feedback_latency_ms: float = 0.0
    # Alpha-beta gains for the feedforward target-rate estimator (predicts
    # velocity + its rate of change instead of low-pass-filtering velocity
    # alone), so a curving/circling target's feedforward doesn't lag behind
    # its continuously-turning direction. alpha weights how much a fresh
    # velocity measurement corrects the prediction; beta weights how much it
    # corrects the tracked acceleration used to extrapolate the next predict.
    # _estimate_target_state (runtime.py) is a joint position+velocity
    # alpha-beta tracker: alpha weights how much a fresh absolute-position
    # measurement corrects the position estimate, beta weights how much it
    # corrects the tracked velocity. Unlike the rate-domain filter this
    # replaced, beta=0 is not a valid "disable" here -- with beta=0 the
    # velocity state never updates, so feedforward would be permanently
    # zero. Default beta follows Kalata's near-critical-damping relation
    # beta ~= alpha^2 / (2 - alpha) for the default alpha. Tune both against
    # a live tracking source, not these defaults.
    vector_ff_alpha: float = 0.20
    vector_ff_beta: float = 0.05


@dataclass
class QuantizationSection:
    """@class QuantizationSection @brief Command realisability and quantisation settings."""
    # 12-bit absolute encoder over 360 deg -> 360/4096 = 0.0879 deg/step (see AGENTS.md).
    angle_quantum_deg: float = 0.0879
    velocity_quantum_deg_s: float = 0.001
    accel_quantum_deg_s2: float = 0.01
    # Must stay >= angle_quantum_deg (enforced in validate()). Coarsened to
    # match the corrected physical quantum instead of the stale 0.01 deg value.
    min_effective_angle_deg: float = 0.0879
    min_effective_velocity_deg_s: float = 0.03
    min_effective_accel_deg_s2: float = 0.05


@dataclass
class VectorSettleSection:
    """@class VectorSettleSection @brief Near-zero settle and hold band settings."""
    settle_enter_error_deg: float = 0.20
    fine_settle_error_deg: float = 0.08
    hold_enter_error_deg: float = 0.03
    settle_rate_deg_s: float = 0.25
    fine_settle_rate_deg_s: float = 0.08
    settle_accel_deg_s2: float = 0.25
    fine_settle_accel_deg_s2: float = 0.10
    settle_jerk_deg_s3: float = 0.40
    # Must stay >= angle_quantum_deg (enforced in validate()); 0.09 clears the
    # 0.0879 deg encoder quantum with a small margin.
    direction_freeze_below_error_deg: float = 0.09
    # Direction-vector conditioning limits used by VectorServoController's
    # scalar-direction smoothing. These were previously read from this section
    # without ever being defined on it, which raised AttributeError whenever a
    # non-axis-locked direction update ran (pre-existing bug, fixed here).
    direction_reversal_confirm_deg: float = 0.15
    direction_max_rate_deg_s: float = 720.0
    direction_max_accel_deg_s2: float = 3600.0
    # D-09: CENTRE_HOLD blend weight and per-region rate floors, and the
    # reversal-confirm gate, formerly hardcoded magic numbers in
    # vector_servo_controller.py.
    centre_hold_target_blend_ratio: float = 0.75
    precision_track_rate_floor_deg_s: float = 0.10
    recovery_track_rate_floor_deg_s: float = 0.25
    reversal_confirm_error_gate_deg: float = 0.05
    reversal_confirm_error_gate_multiplier: float = 2.0


@dataclass
class TrackingDiagnosticsSection:
    """@class TrackingDiagnosticsSection @brief Logging and shadow-runtime settings."""
    log_control_ticks: bool = True
    log_no_emit_reasons: bool = True
    log_feedback_samples: bool = False


@dataclass
class CommandDispatchSection:
    """
    @class      CommandDispatchSection
    @brief      Pan/tilt dispatch-arbitration and pacing settings (D-07).
    @details    Governs which axis is dispatched when two axes both have a
                quantised command ready on the same control tick, and how
                aggressively the dispatcher paces re-sends. Defaults match the
                values previously hardcoded as class attributes on
                MainWindow so behavior is unchanged by moving them to config.
    """
    vector_window_ms: int = 10
    vector_priority_rate_deg_s: float = 4.0
    vector_max_wait_cycles: int = 2
    vector_plan_hold_cycles: int = 2
    vector_plan_hold_min_error_deg: float = 0.05
    vector_command_delta_scale: float = 0.65
    vector_command_delta_recent_ms: int = 120
    vector_max_target_offset_deg: float = 0.35
    dispatch_rebalance_streak_threshold: int = 2
    dispatch_rebalance_score_margin: float = 0.85
    feedback_slew_min_interval_ms: int = 20


@dataclass
class FeedbackFilterSection:
    """
    @class      FeedbackFilterSection
    @brief      Mount-feedback jump-rejection and velocity-fallback thresholds
                used by DriveState (D-10, D-11). This is filtering/threshold
                logic layered on top of already-decoded feedback samples; it
                does not touch multicast message parsing.
    """
    # D-10: implausible-jump rejection kinematic allowance (_should_reject_feedback_sample).
    jump_reject_resolution_allowance_deg: float = 0.10
    jump_reject_base_allowance_deg: float = 0.25
    jump_reject_rate_margin_multiplier: float = 4.0
    jump_reject_accel_margin_multiplier: float = 4.0
    jump_reject_command_buffer_ratio: float = 0.20
    # Clock-skew estimation and direct-delta acceptance (_feedback_time_ms_from_remote_utc).
    clock_skew_percentile: float = 0.20
    clock_direct_delta_accept_us: int = 250_000
    # D-11: velocity-fallback quantization-bug workaround (_apply_feedback_sample).
    # WHY: some LCU firmware builds quantize reported speed feedback to 0.0 while
    # the angle feedback keeps advancing; below this we substitute the
    # angle-derived velocity so the tracking loop still sees consistent motion.
    velocity_fallback_near_zero_speed_deg_s: float = 0.05
    velocity_fallback_min_derived_velocity_deg_s: float = 0.25
    velocity_fallback_min_delta_deg: float = 0.05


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


TD_MODES = ("AUTONOMOUS", "CENTRALISED")
TD_SCHEMAS = ("AUTO", "GEO3D", "GEO3D_ELEV", "GEO2D", "POLAR3D", "POLAR2D")
TD_ELEVATION_MEANINGS = ("height_above_ellipsoid", "height_above_reference")
TD_SELECTION_METRICS = ("angular_distance_from_current_pointing", "distance_from_mount")
TD_RECEIVER_MODES = ("UDP", "MULTICAST")
TD_MESSAGE_FORMATS = ("JSON",)
TD_POLAR_ORIGINS = ("MOUNT", "IMU", "REFERENCE")
TD_POSE_SOURCES = ("IMU", "STATIC")
TD_POLAR_BEARING_REFERENCES = ("TRUE_NORTH", "SHIP_RELATIVE")
TD_DATUMS = ("WGS84",)


@dataclass
class TargetDesignatorSection:
    """
    @class      TargetDesignatorSection
    @brief      Target Designator (TD) feature flag, ON/OFF state, workflow and motion settings.
    @note       `td_on` is the last ON/OFF state toggled from the panel button; it is
                persisted on every toggle and restored at startup.
    @note       Motion values are deg/s and deg/s^2 and must be whole numbers (the
                drive accepts integer velocity/acceleration only) that do not exceed
                the matching `[drive_pan]` / `[drive_tilt]` values.
    """
    feature_enabled: bool = False
    td_on: bool = False
    mode: str = "AUTONOMOUS"
    panel_monitor_enabled: bool = True
    panel_button_id: int = 82
    button_debounce_ms: int = 250
    drive_output_enabled: bool = False
    dry_run: bool = True
    popup_enabled: bool = True
    default_tilt_deg: float = 0.0
    arrival_tolerance_deg: float = 0.5
    move_timeout_s: float = 30.0
    selection_metric: str = "angular_distance_from_current_pointing"
    selection_debounce_ms: int = 100
    target_suppress_s: float = 30.0
    data_timeout_ms: int = 1000
    max_targets: int = 100
    pan_velocity: float = 6.0
    pan_accel: float = 8.0
    pan_decel: float = 8.0
    tilt_velocity: float = 5.0
    tilt_accel: float = 6.0
    tilt_decel: float = 6.0


@dataclass
class TdReceiverSection:
    """@class TdReceiverSection @brief TD target-input receiver (UDP unicast or multicast). Port 0 = unconfigured."""
    enabled: bool = False
    source_name: str = "RADAR1"
    receiver_mode: str = "MULTICAST"
    bind_ip: str = "0.0.0.0"
    port: int = 0
    multicast_group: str = ""
    iface: str = ""
    loopback: bool = True
    message_format: str = "JSON"
    schema: str = "AUTO"
    elevation_meaning: str = "height_above_ellipsoid"
    polar_origin: str = "MOUNT"
    max_packet_bytes: int = 65535
    auto_reconnect: bool = True
    reconnect_delay_ms: int = 1000


@dataclass
class TdReferenceSection:
    """
    @class      TdReferenceSection
    @brief      Datum, ship heading/position sources and mount geometry for TD.
    @details    The ship moves, so heading and mount position normally come live
                from the IMU (`heading_source` / `position_source` = IMU). The
                static values are a manual mode and, only when
                `fallback_to_static` is true, a flagged fallback.

                - `ref_*`     ship/platform reference position (datum origin); static.
                - `static_*`  manual mount position (pan/tilt centre), used for
                              position_source=STATIC or fallback. Legacy ini keys
                              `orig_*` are read when `static_*` is absent.
                - `static_heading_deg`  manual ship heading (legacy key
                              `mount_heading_deg`).
                - `pan_sign`  +1 when positive PAN is clockwise seen from above
                              (legacy key `pan_clockwise_positive`).
                - `mount_offset_*_m`  lever arm IMU -> mount in the ship frame.
                Each position is fully set or fully empty. Altitudes are WGS84
                ellipsoidal heights in metres. Live IMU values are never persisted.

                `orig_*`, `mount_heading_deg` and `pan_clockwise_positive` remain as
                read-only aliases kept equal to the canonical fields at load time.
    """
    datum: str = "WGS84"
    ref_latitude: Optional[float] = None
    ref_longitude: Optional[float] = None
    ref_altitude_m: Optional[float] = None
    orig_latitude: Optional[float] = None
    orig_longitude: Optional[float] = None
    orig_altitude_m: Optional[float] = None
    description: str = ""
    position_source: str = "IMU"
    mount_heading_deg: float = 0.0
    pan_clockwise_positive: bool = True
    heading_source: str = "IMU"
    static_heading_deg: float = 0.0
    static_latitude: Optional[float] = None
    static_longitude: Optional[float] = None
    static_altitude_m: Optional[float] = None
    fallback_to_static: bool = False
    imu_max_age_ms: int = 500
    require_gps_fix: bool = True
    heading_offset_deg: float = 0.0
    heading_sign: int = 1
    mount_offset_up_m: float = 1.255
    mount_offset_forward_m: float = 0.0
    mount_offset_starboard_m: float = 0.0
    mount_yaw_offset_deg: float = 0.0
    pan_sign: int = 1
    use_attitude_compensation: bool = False
    polar_bearing_reference: str = "TRUE_NORTH"


@dataclass
class TdDiagnosticsSection:
    """@class TdDiagnosticsSection @brief TD diagnostics multicast publisher (health + review metadata only)."""
    enabled: bool = True
    multicast_group: str = "239.255.2.10"
    multicast_port: int = 50110
    heartbeat_hz: float = 1.0
    iface: str = ""
    ttl: int = 1
    loopback: bool = True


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
    tracking: TrackingSection = field(default_factory=TrackingSection)
    tracking_guard: TrackingGuardSection = field(default_factory=TrackingGuardSection)
    tracker_settle_alert: TrackerSettleAlertSection = field(default_factory=TrackerSettleAlertSection)
    command_output: CommandOutputSection = field(default_factory=CommandOutputSection)
    vector_control: VectorControlSection = field(default_factory=VectorControlSection)
    quantization: QuantizationSection = field(default_factory=QuantizationSection)
    vector_settle: VectorSettleSection = field(default_factory=VectorSettleSection)
    tracking_diagnostics: TrackingDiagnosticsSection = field(default_factory=TrackingDiagnosticsSection)
    command_dispatch: CommandDispatchSection = field(default_factory=CommandDispatchSection)
    feedback_filter: FeedbackFilterSection = field(default_factory=FeedbackFilterSection)
    camera_telemetry: CameraTelemetrySection = field(default_factory=CameraTelemetrySection)
    imu_telemetry: ImuTelemetrySection = field(default_factory=ImuTelemetrySection)
    wcs_status_multicast: WcsStatusMulticastSection = field(default_factory=WcsStatusMulticastSection)
    target_designator: TargetDesignatorSection = field(default_factory=TargetDesignatorSection)
    td_receiver: TdReceiverSection = field(default_factory=TdReceiverSection)
    td_reference: TdReferenceSection = field(default_factory=TdReferenceSection)
    td_diagnostics: TdDiagnosticsSection = field(default_factory=TdDiagnosticsSection)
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
        cfg.tracking = TrackingSection(
            mode=_get_str(cp, "tracking", "mode", cfg.tracking.mode) or cfg.tracking.mode,
            enabled=_get_bool(cp, "tracking", "enabled", cfg.tracking.enabled),
            control_loop_hz=_get_int(cp, "tracking", "control_loop_hz", cfg.tracking.control_loop_hz),
            required_max_rate_deg_s=_get_float(
                cp, "tracking", "required_max_rate_deg_s", cfg.tracking.required_max_rate_deg_s
            ),
            feedback_lost_timeout_ms=_get_int(
                cp, "tracking", "feedback_lost_timeout_ms", cfg.tracking.feedback_lost_timeout_ms
            ),
            feedback_degraded_timeout_ms=_get_int(
                cp, "tracking", "feedback_degraded_timeout_ms", cfg.tracking.feedback_degraded_timeout_ms
            ),
        )
        cfg.tracking_guard = TrackingGuardSection(
            enabled=_get_bool(cp, "tracking_guard", "enabled", cfg.tracking_guard.enabled),
            reacquire_valid_frames=_get_int(
                cp, "tracking_guard", "reacquire_valid_frames", cfg.tracking_guard.reacquire_valid_frames
            ),
            max_divergence_deg=_get_float(
                cp, "tracking_guard", "max_divergence_deg", cfg.tracking_guard.max_divergence_deg
            ),
            max_axis_divergence_deg=_get_float(
                cp, "tracking_guard", "max_axis_divergence_deg", cfg.tracking_guard.max_axis_divergence_deg
            ),
            max_divergence_rate_deg_s=_get_float(
                cp, "tracking_guard", "max_divergence_rate_deg_s", cfg.tracking_guard.max_divergence_rate_deg_s
            ),
            reacquire_rate_scale=_get_float(
                cp, "tracking_guard", "reacquire_rate_scale", cfg.tracking_guard.reacquire_rate_scale
            ),
            reacquire_accel_scale=_get_float(
                cp, "tracking_guard", "reacquire_accel_scale", cfg.tracking_guard.reacquire_accel_scale
            ),
            reacquire_ramp_sec=_get_float(
                cp, "tracking_guard", "reacquire_ramp_sec", cfg.tracking_guard.reacquire_ramp_sec
            ),
        )
        cfg.tracker_settle_alert = TrackerSettleAlertSection(
            enabled=_get_bool(cp, "tracker_settle_alert", "enabled", cfg.tracker_settle_alert.enabled),
            error_threshold_deg=_get_float(
                cp, "tracker_settle_alert", "error_threshold_deg", cfg.tracker_settle_alert.error_threshold_deg
            ),
            stable_dwell_ms=_get_int(
                cp, "tracker_settle_alert", "stable_dwell_ms", cfg.tracker_settle_alert.stable_dwell_ms
            ),
            beep_hz=_get_int(cp, "tracker_settle_alert", "beep_hz", cfg.tracker_settle_alert.beep_hz),
            beep_duration_ms=_get_int(
                cp, "tracker_settle_alert", "beep_duration_ms", cfg.tracker_settle_alert.beep_duration_ms
            ),
        )
        cfg.command_output = CommandOutputSection(
            command_emit_min_period_sec=_get_float(cp, "command_output", "command_emit_min_period_sec", cfg.command_output.command_emit_min_period_sec),
            command_emit_max_period_sec=_get_float(cp, "command_output", "command_emit_max_period_sec", cfg.command_output.command_emit_max_period_sec),
            emit_only_on_quantum=_get_bool(cp, "command_output", "emit_only_on_quantum", cfg.command_output.emit_only_on_quantum),
            pair_axis_commands=_get_bool(cp, "command_output", "pair_axis_commands", cfg.command_output.pair_axis_commands),
        )
        cfg.vector_control = VectorControlSection(
            vector_kp=_get_float(cp, "vector_control", "vector_kp", cfg.vector_control.vector_kp),
            vector_kd_opening=_get_float(cp, "vector_control", "vector_kd_opening", cfg.vector_control.vector_kd_opening),
            vector_ff=_get_float(cp, "vector_control", "vector_ff", cfg.vector_control.vector_ff),
            vector_max_rate_deg_s=_get_float(cp, "vector_control", "vector_max_rate_deg_s", cfg.vector_control.vector_max_rate_deg_s),
            vector_max_accel_deg_s2=_get_float(cp, "vector_control", "vector_max_accel_deg_s2", cfg.vector_control.vector_max_accel_deg_s2),
            vector_max_decel_deg_s2=_get_float(cp, "vector_control", "vector_max_decel_deg_s2", cfg.vector_control.vector_max_decel_deg_s2),
            vector_max_jerk_deg_s3=_get_float(cp, "vector_control", "vector_max_jerk_deg_s3", cfg.vector_control.vector_max_jerk_deg_s3),
            feedback_latency_ms=_get_float(cp, "vector_control", "feedback_latency_ms", cfg.vector_control.feedback_latency_ms),
            vector_ff_alpha=_get_float(cp, "vector_control", "vector_ff_alpha", cfg.vector_control.vector_ff_alpha),
            vector_ff_beta=_get_float(cp, "vector_control", "vector_ff_beta", cfg.vector_control.vector_ff_beta),
        )
        cfg.quantization = QuantizationSection(
            angle_quantum_deg=_get_float(cp, "quantization", "angle_quantum_deg", cfg.quantization.angle_quantum_deg),
            velocity_quantum_deg_s=_get_float(cp, "quantization", "velocity_quantum_deg_s", cfg.quantization.velocity_quantum_deg_s),
            accel_quantum_deg_s2=_get_float(cp, "quantization", "accel_quantum_deg_s2", cfg.quantization.accel_quantum_deg_s2),
            min_effective_angle_deg=_get_float(cp, "quantization", "min_effective_angle_deg", cfg.quantization.min_effective_angle_deg),
            min_effective_velocity_deg_s=_get_float(cp, "quantization", "min_effective_velocity_deg_s", cfg.quantization.min_effective_velocity_deg_s),
            min_effective_accel_deg_s2=_get_float(cp, "quantization", "min_effective_accel_deg_s2", cfg.quantization.min_effective_accel_deg_s2),
        )
        cfg.vector_settle = VectorSettleSection(
            settle_enter_error_deg=_get_float(cp, "vector_settle", "settle_enter_error_deg", cfg.vector_settle.settle_enter_error_deg),
            fine_settle_error_deg=_get_float(cp, "vector_settle", "fine_settle_error_deg", cfg.vector_settle.fine_settle_error_deg),
            hold_enter_error_deg=_get_float(cp, "vector_settle", "hold_enter_error_deg", cfg.vector_settle.hold_enter_error_deg),
            settle_rate_deg_s=_get_float(cp, "vector_settle", "settle_rate_deg_s", cfg.vector_settle.settle_rate_deg_s),
            fine_settle_rate_deg_s=_get_float(cp, "vector_settle", "fine_settle_rate_deg_s", cfg.vector_settle.fine_settle_rate_deg_s),
            settle_accel_deg_s2=_get_float(cp, "vector_settle", "settle_accel_deg_s2", cfg.vector_settle.settle_accel_deg_s2),
            fine_settle_accel_deg_s2=_get_float(cp, "vector_settle", "fine_settle_accel_deg_s2", cfg.vector_settle.fine_settle_accel_deg_s2),
            settle_jerk_deg_s3=_get_float(cp, "vector_settle", "settle_jerk_deg_s3", cfg.vector_settle.settle_jerk_deg_s3),
            direction_freeze_below_error_deg=_get_float(cp, "vector_settle", "direction_freeze_below_error_deg", cfg.vector_settle.direction_freeze_below_error_deg),
            direction_reversal_confirm_deg=_get_float(cp, "vector_settle", "direction_reversal_confirm_deg", cfg.vector_settle.direction_reversal_confirm_deg),
            direction_max_rate_deg_s=_get_float(cp, "vector_settle", "direction_max_rate_deg_s", cfg.vector_settle.direction_max_rate_deg_s),
            direction_max_accel_deg_s2=_get_float(cp, "vector_settle", "direction_max_accel_deg_s2", cfg.vector_settle.direction_max_accel_deg_s2),
            centre_hold_target_blend_ratio=_get_float(cp, "vector_settle", "centre_hold_target_blend_ratio", cfg.vector_settle.centre_hold_target_blend_ratio),
            precision_track_rate_floor_deg_s=_get_float(cp, "vector_settle", "precision_track_rate_floor_deg_s", cfg.vector_settle.precision_track_rate_floor_deg_s),
            recovery_track_rate_floor_deg_s=_get_float(cp, "vector_settle", "recovery_track_rate_floor_deg_s", cfg.vector_settle.recovery_track_rate_floor_deg_s),
            reversal_confirm_error_gate_deg=_get_float(cp, "vector_settle", "reversal_confirm_error_gate_deg", cfg.vector_settle.reversal_confirm_error_gate_deg),
            reversal_confirm_error_gate_multiplier=_get_float(cp, "vector_settle", "reversal_confirm_error_gate_multiplier", cfg.vector_settle.reversal_confirm_error_gate_multiplier),
        )
        cfg.tracking_diagnostics = TrackingDiagnosticsSection(
            log_control_ticks=_get_bool(cp, "tracking_diagnostics", "log_control_ticks", cfg.tracking_diagnostics.log_control_ticks),
            log_no_emit_reasons=_get_bool(cp, "tracking_diagnostics", "log_no_emit_reasons", cfg.tracking_diagnostics.log_no_emit_reasons),
            log_feedback_samples=_get_bool(cp, "tracking_diagnostics", "log_feedback_samples", cfg.tracking_diagnostics.log_feedback_samples),
        )
        cfg.command_dispatch = CommandDispatchSection(
            vector_window_ms=_get_int(cp, "command_dispatch", "vector_window_ms", cfg.command_dispatch.vector_window_ms),
            vector_priority_rate_deg_s=_get_float(cp, "command_dispatch", "vector_priority_rate_deg_s", cfg.command_dispatch.vector_priority_rate_deg_s),
            vector_max_wait_cycles=_get_int(cp, "command_dispatch", "vector_max_wait_cycles", cfg.command_dispatch.vector_max_wait_cycles),
            vector_plan_hold_cycles=_get_int(cp, "command_dispatch", "vector_plan_hold_cycles", cfg.command_dispatch.vector_plan_hold_cycles),
            vector_plan_hold_min_error_deg=_get_float(cp, "command_dispatch", "vector_plan_hold_min_error_deg", cfg.command_dispatch.vector_plan_hold_min_error_deg),
            vector_command_delta_scale=_get_float(cp, "command_dispatch", "vector_command_delta_scale", cfg.command_dispatch.vector_command_delta_scale),
            vector_command_delta_recent_ms=_get_int(cp, "command_dispatch", "vector_command_delta_recent_ms", cfg.command_dispatch.vector_command_delta_recent_ms),
            vector_max_target_offset_deg=_get_float(cp, "command_dispatch", "vector_max_target_offset_deg", cfg.command_dispatch.vector_max_target_offset_deg),
            dispatch_rebalance_streak_threshold=_get_int(cp, "command_dispatch", "dispatch_rebalance_streak_threshold", cfg.command_dispatch.dispatch_rebalance_streak_threshold),
            dispatch_rebalance_score_margin=_get_float(cp, "command_dispatch", "dispatch_rebalance_score_margin", cfg.command_dispatch.dispatch_rebalance_score_margin),
            feedback_slew_min_interval_ms=_get_int(cp, "command_dispatch", "feedback_slew_min_interval_ms", cfg.command_dispatch.feedback_slew_min_interval_ms),
        )
        cfg.feedback_filter = FeedbackFilterSection(
            jump_reject_resolution_allowance_deg=_get_float(cp, "feedback_filter", "jump_reject_resolution_allowance_deg", cfg.feedback_filter.jump_reject_resolution_allowance_deg),
            jump_reject_base_allowance_deg=_get_float(cp, "feedback_filter", "jump_reject_base_allowance_deg", cfg.feedback_filter.jump_reject_base_allowance_deg),
            jump_reject_rate_margin_multiplier=_get_float(cp, "feedback_filter", "jump_reject_rate_margin_multiplier", cfg.feedback_filter.jump_reject_rate_margin_multiplier),
            jump_reject_accel_margin_multiplier=_get_float(cp, "feedback_filter", "jump_reject_accel_margin_multiplier", cfg.feedback_filter.jump_reject_accel_margin_multiplier),
            jump_reject_command_buffer_ratio=_get_float(cp, "feedback_filter", "jump_reject_command_buffer_ratio", cfg.feedback_filter.jump_reject_command_buffer_ratio),
            clock_skew_percentile=_get_float(cp, "feedback_filter", "clock_skew_percentile", cfg.feedback_filter.clock_skew_percentile),
            clock_direct_delta_accept_us=_get_int(cp, "feedback_filter", "clock_direct_delta_accept_us", cfg.feedback_filter.clock_direct_delta_accept_us),
            velocity_fallback_near_zero_speed_deg_s=_get_float(cp, "feedback_filter", "velocity_fallback_near_zero_speed_deg_s", cfg.feedback_filter.velocity_fallback_near_zero_speed_deg_s),
            velocity_fallback_min_derived_velocity_deg_s=_get_float(cp, "feedback_filter", "velocity_fallback_min_derived_velocity_deg_s", cfg.feedback_filter.velocity_fallback_min_derived_velocity_deg_s),
            velocity_fallback_min_delta_deg=_get_float(cp, "feedback_filter", "velocity_fallback_min_delta_deg", cfg.feedback_filter.velocity_fallback_min_delta_deg),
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
        _load_td_sections(cp, cfg)
        cfg.validate()
        return cfg

    def validate(self) -> List[str]:
        errors: List[str] = []
        for axis_name, drive in (("PAN", self.drive_pan), ("TILT", self.drive_tilt)):
            error = _drive_limit_order_error(axis_name, drive)
            if error:
                errors.append(error)
        errors.extend(_tracking_config_errors(self))
        errors.extend(td_config_errors(self))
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
        cp["tracking"] = {
            "mode": self.tracking.mode,
            "enabled": str(self.tracking.enabled).lower(),
            "control_loop_hz": str(self.tracking.control_loop_hz),
            "required_max_rate_deg_s": str(self.tracking.required_max_rate_deg_s),
            "feedback_lost_timeout_ms": str(self.tracking.feedback_lost_timeout_ms),
            "feedback_degraded_timeout_ms": str(self.tracking.feedback_degraded_timeout_ms),
        }
        cp["tracking_guard"] = {
            "enabled": str(self.tracking_guard.enabled).lower(),
            "reacquire_valid_frames": str(self.tracking_guard.reacquire_valid_frames),
            "max_divergence_deg": str(self.tracking_guard.max_divergence_deg),
            "max_axis_divergence_deg": str(self.tracking_guard.max_axis_divergence_deg),
            "max_divergence_rate_deg_s": str(self.tracking_guard.max_divergence_rate_deg_s),
            "reacquire_rate_scale": str(self.tracking_guard.reacquire_rate_scale),
            "reacquire_accel_scale": str(self.tracking_guard.reacquire_accel_scale),
            "reacquire_ramp_sec": str(self.tracking_guard.reacquire_ramp_sec),
        }
        cp["tracker_settle_alert"] = {
            "enabled": str(self.tracker_settle_alert.enabled).lower(),
            "error_threshold_deg": str(self.tracker_settle_alert.error_threshold_deg),
            "stable_dwell_ms": str(self.tracker_settle_alert.stable_dwell_ms),
            "beep_hz": str(self.tracker_settle_alert.beep_hz),
            "beep_duration_ms": str(self.tracker_settle_alert.beep_duration_ms),
        }
        cp["command_output"] = {
            "command_emit_min_period_sec": str(self.command_output.command_emit_min_period_sec),
            "command_emit_max_period_sec": str(self.command_output.command_emit_max_period_sec),
            "emit_only_on_quantum": str(self.command_output.emit_only_on_quantum).lower(),
            "pair_axis_commands": str(self.command_output.pair_axis_commands).lower(),
        }
        cp["vector_control"] = {
            "vector_kp": str(self.vector_control.vector_kp),
            "vector_kd_opening": str(self.vector_control.vector_kd_opening),
            "vector_ff": str(self.vector_control.vector_ff),
            "vector_max_rate_deg_s": str(self.vector_control.vector_max_rate_deg_s),
            "vector_max_accel_deg_s2": str(self.vector_control.vector_max_accel_deg_s2),
            "vector_max_decel_deg_s2": str(self.vector_control.vector_max_decel_deg_s2),
            "vector_max_jerk_deg_s3": str(self.vector_control.vector_max_jerk_deg_s3),
            "feedback_latency_ms": str(self.vector_control.feedback_latency_ms),
            "vector_ff_alpha": str(self.vector_control.vector_ff_alpha),
            "vector_ff_beta": str(self.vector_control.vector_ff_beta),
        }
        cp["quantization"] = {
            "angle_quantum_deg": str(self.quantization.angle_quantum_deg),
            "velocity_quantum_deg_s": str(self.quantization.velocity_quantum_deg_s),
            "accel_quantum_deg_s2": str(self.quantization.accel_quantum_deg_s2),
            "min_effective_angle_deg": str(self.quantization.min_effective_angle_deg),
            "min_effective_velocity_deg_s": str(self.quantization.min_effective_velocity_deg_s),
            "min_effective_accel_deg_s2": str(self.quantization.min_effective_accel_deg_s2),
        }
        cp["vector_settle"] = {
            "settle_enter_error_deg": str(self.vector_settle.settle_enter_error_deg),
            "fine_settle_error_deg": str(self.vector_settle.fine_settle_error_deg),
            "hold_enter_error_deg": str(self.vector_settle.hold_enter_error_deg),
            "settle_rate_deg_s": str(self.vector_settle.settle_rate_deg_s),
            "fine_settle_rate_deg_s": str(self.vector_settle.fine_settle_rate_deg_s),
            "settle_accel_deg_s2": str(self.vector_settle.settle_accel_deg_s2),
            "fine_settle_accel_deg_s2": str(self.vector_settle.fine_settle_accel_deg_s2),
            "settle_jerk_deg_s3": str(self.vector_settle.settle_jerk_deg_s3),
            "direction_freeze_below_error_deg": str(self.vector_settle.direction_freeze_below_error_deg),
            "direction_reversal_confirm_deg": str(self.vector_settle.direction_reversal_confirm_deg),
            "direction_max_rate_deg_s": str(self.vector_settle.direction_max_rate_deg_s),
            "direction_max_accel_deg_s2": str(self.vector_settle.direction_max_accel_deg_s2),
            "centre_hold_target_blend_ratio": str(self.vector_settle.centre_hold_target_blend_ratio),
            "precision_track_rate_floor_deg_s": str(self.vector_settle.precision_track_rate_floor_deg_s),
            "recovery_track_rate_floor_deg_s": str(self.vector_settle.recovery_track_rate_floor_deg_s),
            "reversal_confirm_error_gate_deg": str(self.vector_settle.reversal_confirm_error_gate_deg),
            "reversal_confirm_error_gate_multiplier": str(self.vector_settle.reversal_confirm_error_gate_multiplier),
        }
        cp["tracking_diagnostics"] = {
            "log_control_ticks": str(self.tracking_diagnostics.log_control_ticks).lower(),
            "log_no_emit_reasons": str(self.tracking_diagnostics.log_no_emit_reasons).lower(),
            "log_feedback_samples": str(self.tracking_diagnostics.log_feedback_samples).lower(),
        }
        cp["command_dispatch"] = {
            "vector_window_ms": str(self.command_dispatch.vector_window_ms),
            "vector_priority_rate_deg_s": str(self.command_dispatch.vector_priority_rate_deg_s),
            "vector_max_wait_cycles": str(self.command_dispatch.vector_max_wait_cycles),
            "vector_plan_hold_cycles": str(self.command_dispatch.vector_plan_hold_cycles),
            "vector_plan_hold_min_error_deg": str(self.command_dispatch.vector_plan_hold_min_error_deg),
            "vector_command_delta_scale": str(self.command_dispatch.vector_command_delta_scale),
            "vector_command_delta_recent_ms": str(self.command_dispatch.vector_command_delta_recent_ms),
            "vector_max_target_offset_deg": str(self.command_dispatch.vector_max_target_offset_deg),
            "dispatch_rebalance_streak_threshold": str(self.command_dispatch.dispatch_rebalance_streak_threshold),
            "dispatch_rebalance_score_margin": str(self.command_dispatch.dispatch_rebalance_score_margin),
            "feedback_slew_min_interval_ms": str(self.command_dispatch.feedback_slew_min_interval_ms),
        }
        cp["feedback_filter"] = {
            "jump_reject_resolution_allowance_deg": str(self.feedback_filter.jump_reject_resolution_allowance_deg),
            "jump_reject_base_allowance_deg": str(self.feedback_filter.jump_reject_base_allowance_deg),
            "jump_reject_rate_margin_multiplier": str(self.feedback_filter.jump_reject_rate_margin_multiplier),
            "jump_reject_accel_margin_multiplier": str(self.feedback_filter.jump_reject_accel_margin_multiplier),
            "jump_reject_command_buffer_ratio": str(self.feedback_filter.jump_reject_command_buffer_ratio),
            "clock_skew_percentile": str(self.feedback_filter.clock_skew_percentile),
            "clock_direct_delta_accept_us": str(self.feedback_filter.clock_direct_delta_accept_us),
            "velocity_fallback_near_zero_speed_deg_s": str(self.feedback_filter.velocity_fallback_near_zero_speed_deg_s),
            "velocity_fallback_min_derived_velocity_deg_s": str(self.feedback_filter.velocity_fallback_min_derived_velocity_deg_s),
            "velocity_fallback_min_delta_deg": str(self.feedback_filter.velocity_fallback_min_delta_deg),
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
        _save_td_sections(cp, self)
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


def _tracking_config_errors(cfg: AppConfig) -> List[str]:
    errors: List[str] = []
    if str(cfg.tracking.mode or "").strip().lower() != "vector":
        errors.append(f"TRACKING CONFIG INVALID: mode must be 'vector', got '{cfg.tracking.mode}'.")
    if int(cfg.tracking.control_loop_hz) <= 0:
        errors.append("TRACKING CONFIG INVALID: control_loop_hz must be > 0.")
    if int(cfg.tracking_guard.reacquire_valid_frames) <= 0:
        errors.append("TRACKING CONFIG INVALID: reacquire_valid_frames must be > 0.")
    if float(cfg.tracking_guard.max_divergence_deg) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: max_divergence_deg must be > 0.")
    if float(cfg.tracking_guard.max_axis_divergence_deg) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: max_axis_divergence_deg must be > 0.")
    if float(cfg.tracking_guard.max_divergence_rate_deg_s) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: max_divergence_rate_deg_s must be > 0.")
    if float(cfg.tracking_guard.max_axis_divergence_deg) > float(cfg.tracking_guard.max_divergence_deg):
        errors.append("TRACKING CONFIG INVALID: max_axis_divergence_deg must be <= max_divergence_deg.")
    if not 0.0 <= float(cfg.tracking_guard.reacquire_rate_scale) <= 1.0:
        errors.append("TRACKING CONFIG INVALID: reacquire_rate_scale must be between 0 and 1.")
    if not 0.0 <= float(cfg.tracking_guard.reacquire_accel_scale) <= 1.0:
        errors.append("TRACKING CONFIG INVALID: reacquire_accel_scale must be between 0 and 1.")
    if float(cfg.tracking_guard.reacquire_ramp_sec) < 0.0:
        errors.append("TRACKING CONFIG INVALID: reacquire_ramp_sec must be >= 0.")
    if float(cfg.tracker_settle_alert.error_threshold_deg) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: tracker_settle_alert.error_threshold_deg must be > 0.")
    if int(cfg.tracker_settle_alert.stable_dwell_ms) <= 0:
        errors.append("TRACKING CONFIG INVALID: tracker_settle_alert.stable_dwell_ms must be > 0.")
    if int(cfg.tracker_settle_alert.beep_hz) <= 0:
        errors.append("TRACKING CONFIG INVALID: tracker_settle_alert.beep_hz must be > 0.")
    if int(cfg.tracker_settle_alert.beep_duration_ms) <= 0:
        errors.append("TRACKING CONFIG INVALID: tracker_settle_alert.beep_duration_ms must be > 0.")

    min_emit = float(cfg.command_output.command_emit_min_period_sec)
    max_emit = float(cfg.command_output.command_emit_max_period_sec)
    if min_emit <= 0.0:
        errors.append("TRACKING CONFIG INVALID: command_emit_min_period_sec must be > 0.")
    if max_emit < min_emit:
        errors.append("TRACKING CONFIG INVALID: command_emit_max_period_sec must be >= command_emit_min_period_sec.")

    if float(cfg.quantization.angle_quantum_deg) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: angle_quantum_deg must be > 0.")
    if float(cfg.quantization.velocity_quantum_deg_s) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: velocity_quantum_deg_s must be > 0.")
    if float(cfg.quantization.accel_quantum_deg_s2) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: accel_quantum_deg_s2 must be > 0.")
    if float(cfg.quantization.min_effective_angle_deg) < float(cfg.quantization.angle_quantum_deg):
        errors.append("TRACKING CONFIG INVALID: min_effective_angle_deg must be >= angle_quantum_deg.")
    if float(cfg.quantization.min_effective_velocity_deg_s) < float(cfg.quantization.velocity_quantum_deg_s):
        errors.append("TRACKING CONFIG INVALID: min_effective_velocity_deg_s must be >= velocity_quantum_deg_s.")
    if float(cfg.quantization.min_effective_accel_deg_s2) < float(cfg.quantization.accel_quantum_deg_s2):
        errors.append("TRACKING CONFIG INVALID: min_effective_accel_deg_s2 must be >= accel_quantum_deg_s2.")

    if float(cfg.vector_control.vector_max_rate_deg_s) < 0.0:
        errors.append("TRACKING CONFIG INVALID: vector_max_rate_deg_s must be >= 0.")
    if float(cfg.vector_control.vector_max_accel_deg_s2) < 0.0:
        errors.append("TRACKING CONFIG INVALID: vector_max_accel_deg_s2 must be >= 0.")
    if float(cfg.vector_control.vector_max_decel_deg_s2) < 0.0:
        errors.append("TRACKING CONFIG INVALID: vector_max_decel_deg_s2 must be >= 0.")
    if float(cfg.vector_control.vector_max_jerk_deg_s3) < 0.0:
        errors.append("TRACKING CONFIG INVALID: vector_max_jerk_deg_s3 must be >= 0.")
    if float(cfg.vector_control.feedback_latency_ms) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_latency_ms must be >= 0.")
    if not 0.0 < float(cfg.vector_control.vector_ff_alpha) <= 1.0:
        errors.append("TRACKING CONFIG INVALID: vector_ff_alpha must be in (0, 1].")
    if not 0.0 < float(cfg.vector_control.vector_ff_beta) <= 1.0:
        errors.append(
            "TRACKING CONFIG INVALID: vector_ff_beta must be in (0, 1]. "
            "The target-state estimator's velocity is a state nudged by beta "
            "on each position update; beta=0 permanently freezes it at zero, "
            "which would zero out feedforward entirely."
        )

    if float(cfg.vector_settle.settle_enter_error_deg) < float(cfg.vector_settle.fine_settle_error_deg):
        errors.append("TRACKING CONFIG INVALID: settle_enter_error_deg must be >= fine_settle_error_deg.")
    if float(cfg.vector_settle.fine_settle_error_deg) < float(cfg.vector_settle.hold_enter_error_deg):
        errors.append("TRACKING CONFIG INVALID: fine_settle_error_deg must be >= hold_enter_error_deg.")

    # D-01: the configured vector_control envelope must plausibly reach the
    # tracking requirement rate. "Plausibly reach" means the rate ceiling
    # itself must meet the requirement (accel/jerk only bound how fast the
    # ceiling is approached, not whether it can be reached at all).
    if float(cfg.tracking.required_max_rate_deg_s) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: required_max_rate_deg_s must be > 0.")
    if float(cfg.vector_control.vector_max_rate_deg_s) < float(cfg.tracking.required_max_rate_deg_s):
        errors.append(
            "TRACKING CONFIG INVALID: vector_max_rate_deg_s "
            f"({float(cfg.vector_control.vector_max_rate_deg_s):.3f}) is below "
            f"tracking.required_max_rate_deg_s ({float(cfg.tracking.required_max_rate_deg_s):.3f}); "
            "the controller cannot structurally track the required rate. Raise "
            "vector_max_rate_deg_s (and accel/jerk proportionally) or lower "
            "required_max_rate_deg_s."
        )
    if float(cfg.tracking_guard.max_divergence_rate_deg_s) < float(cfg.tracking.required_max_rate_deg_s):
        errors.append(
            "TRACKING CONFIG INVALID: tracking_guard.max_divergence_rate_deg_s "
            f"({float(cfg.tracking_guard.max_divergence_rate_deg_s):.3f}) is below "
            f"tracking.required_max_rate_deg_s ({float(cfg.tracking.required_max_rate_deg_s):.3f}); "
            "a legitimate target moving at the required rate would be "
            "perpetually rejected as a divergence jump. Raise "
            "max_divergence_rate_deg_s or lower required_max_rate_deg_s."
        )

    # D-04: mode-transition timeouts must be ordered and positive.
    if int(cfg.tracking.feedback_lost_timeout_ms) <= 0:
        errors.append("TRACKING CONFIG INVALID: feedback_lost_timeout_ms must be > 0.")
    if int(cfg.tracking.feedback_degraded_timeout_ms) <= 0:
        errors.append("TRACKING CONFIG INVALID: feedback_degraded_timeout_ms must be > 0.")
    if int(cfg.tracking.feedback_degraded_timeout_ms) >= int(cfg.tracking.feedback_lost_timeout_ms):
        errors.append(
            "TRACKING CONFIG INVALID: feedback_degraded_timeout_ms must be < feedback_lost_timeout_ms."
        )

    # D-05: direction_freeze_below_error_deg must be a real, positive value.
    # A hardcoded code-side floor previously overrode operator configuration
    # silently; the floor is now expressed here so an out-of-range value is a
    # visible, actionable config error instead. Anything finer than one
    # encoder quantum cannot be resolved by the mount, so treat the quantum as
    # the practical minimum.
    if float(cfg.vector_settle.direction_freeze_below_error_deg) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: direction_freeze_below_error_deg must be > 0.")
    elif float(cfg.vector_settle.direction_freeze_below_error_deg) < float(cfg.quantization.angle_quantum_deg):
        errors.append(
            "TRACKING CONFIG INVALID: direction_freeze_below_error_deg "
            f"({float(cfg.vector_settle.direction_freeze_below_error_deg):.4f}) must be >= "
            f"angle_quantum_deg ({float(cfg.quantization.angle_quantum_deg):.4f}); a freeze band finer "
            "than one encoder step cannot be resolved by the mount."
        )
    if float(cfg.vector_settle.direction_reversal_confirm_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: direction_reversal_confirm_deg must be >= 0.")
    if float(cfg.vector_settle.direction_max_rate_deg_s) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: direction_max_rate_deg_s must be > 0.")
    if float(cfg.vector_settle.direction_max_accel_deg_s2) <= 0.0:
        errors.append("TRACKING CONFIG INVALID: direction_max_accel_deg_s2 must be > 0.")
    if not 0.0 < float(cfg.vector_settle.centre_hold_target_blend_ratio) <= 1.0:
        errors.append("TRACKING CONFIG INVALID: centre_hold_target_blend_ratio must be in (0, 1].")
    if float(cfg.vector_settle.precision_track_rate_floor_deg_s) < 0.0:
        errors.append("TRACKING CONFIG INVALID: precision_track_rate_floor_deg_s must be >= 0.")
    if float(cfg.vector_settle.recovery_track_rate_floor_deg_s) < 0.0:
        errors.append("TRACKING CONFIG INVALID: recovery_track_rate_floor_deg_s must be >= 0.")
    if float(cfg.vector_settle.reversal_confirm_error_gate_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: reversal_confirm_error_gate_deg must be >= 0.")
    if float(cfg.vector_settle.reversal_confirm_error_gate_multiplier) < 0.0:
        errors.append("TRACKING CONFIG INVALID: reversal_confirm_error_gate_multiplier must be >= 0.")

    if int(cfg.command_dispatch.vector_window_ms) < 0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_window_ms must be >= 0.")
    if float(cfg.command_dispatch.vector_priority_rate_deg_s) < 0.0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_priority_rate_deg_s must be >= 0.")
    if int(cfg.command_dispatch.vector_max_wait_cycles) < 0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_max_wait_cycles must be >= 0.")
    if int(cfg.command_dispatch.vector_plan_hold_cycles) < 0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_plan_hold_cycles must be >= 0.")
    if float(cfg.command_dispatch.vector_plan_hold_min_error_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_plan_hold_min_error_deg must be >= 0.")
    if float(cfg.command_dispatch.vector_command_delta_scale) < 0.0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_command_delta_scale must be >= 0.")
    if int(cfg.command_dispatch.vector_command_delta_recent_ms) < 0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_command_delta_recent_ms must be >= 0.")
    if float(cfg.command_dispatch.vector_max_target_offset_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.vector_max_target_offset_deg must be >= 0.")
    if int(cfg.command_dispatch.dispatch_rebalance_streak_threshold) < 0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.dispatch_rebalance_streak_threshold must be >= 0.")
    if float(cfg.command_dispatch.dispatch_rebalance_score_margin) < 0.0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.dispatch_rebalance_score_margin must be >= 0.")
    if int(cfg.command_dispatch.feedback_slew_min_interval_ms) < 0:
        errors.append("TRACKING CONFIG INVALID: command_dispatch.feedback_slew_min_interval_ms must be >= 0.")

    if float(cfg.feedback_filter.jump_reject_resolution_allowance_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.jump_reject_resolution_allowance_deg must be >= 0.")
    if float(cfg.feedback_filter.jump_reject_base_allowance_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.jump_reject_base_allowance_deg must be >= 0.")
    if float(cfg.feedback_filter.jump_reject_rate_margin_multiplier) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.jump_reject_rate_margin_multiplier must be >= 0.")
    if float(cfg.feedback_filter.jump_reject_accel_margin_multiplier) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.jump_reject_accel_margin_multiplier must be >= 0.")
    if float(cfg.feedback_filter.jump_reject_command_buffer_ratio) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.jump_reject_command_buffer_ratio must be >= 0.")
    if not 0.0 <= float(cfg.feedback_filter.clock_skew_percentile) <= 1.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.clock_skew_percentile must be between 0 and 1.")
    if int(cfg.feedback_filter.clock_direct_delta_accept_us) < 0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.clock_direct_delta_accept_us must be >= 0.")
    if float(cfg.feedback_filter.velocity_fallback_near_zero_speed_deg_s) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.velocity_fallback_near_zero_speed_deg_s must be >= 0.")
    if float(cfg.feedback_filter.velocity_fallback_min_derived_velocity_deg_s) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.velocity_fallback_min_derived_velocity_deg_s must be >= 0.")
    if float(cfg.feedback_filter.velocity_fallback_min_delta_deg) < 0.0:
        errors.append("TRACKING CONFIG INVALID: feedback_filter.velocity_fallback_min_delta_deg must be >= 0.")
    return errors



# ---------------------------------------------------------------------------
# Target Designator (TD) configuration helpers
# ---------------------------------------------------------------------------


def _get_opt_float(cp: configparser.ConfigParser, section: str, key: str, default: Optional[float]) -> Optional[float]:
    """@brief Read an optional float; an empty value means "not set" (None)."""
    if not cp.has_option(section, key):
        return default
    raw = cp.get(section, key).strip()
    if not raw:
        return None
    try:
        return float(raw)
    except ValueError:
        # Keep a sentinel that validation reports instead of silently using a default.
        return float("nan")


def _get_choice(cp: configparser.ConfigParser, section: str, key: str, default: str, *, upper: bool = True) -> str:
    """@brief Read a string choice, normalised; validation reports unsupported values."""
    value = _get_str(cp, section, key, default)
    if not value:
        return default
    return value.upper() if upper else value.lower()


def _fmt_opt_float(value: Optional[float]) -> str:
    return "" if value is None else str(float(value))


def _load_td_sections(cp: configparser.ConfigParser, cfg: "AppConfig") -> None:
    """@brief Populate the TD sections; every key falls back to a safe default."""
    s = "target_designator"
    d = cfg.target_designator
    cfg.target_designator = TargetDesignatorSection(
        feature_enabled=_get_bool(cp, s, "feature_enabled", d.feature_enabled),
        td_on=_get_bool(cp, s, "td_on", d.td_on),
        mode=_get_choice(cp, s, "mode", d.mode),
        panel_monitor_enabled=_get_bool(cp, s, "panel_monitor_enabled", d.panel_monitor_enabled),
        panel_button_id=_get_int(cp, s, "panel_button_id", d.panel_button_id),
        button_debounce_ms=_get_int(cp, s, "button_debounce_ms", d.button_debounce_ms),
        drive_output_enabled=_get_bool(cp, s, "drive_output_enabled", d.drive_output_enabled),
        dry_run=_get_bool(cp, s, "dry_run", d.dry_run),
        popup_enabled=_get_bool(cp, s, "popup_enabled", d.popup_enabled),
        default_tilt_deg=_get_float(cp, s, "default_tilt_deg", d.default_tilt_deg),
        arrival_tolerance_deg=_get_float(cp, s, "arrival_tolerance_deg", d.arrival_tolerance_deg),
        move_timeout_s=_get_float(cp, s, "move_timeout_s", d.move_timeout_s),
        selection_metric=_get_choice(cp, s, "selection_metric", d.selection_metric, upper=False),
        selection_debounce_ms=_get_int(cp, s, "selection_debounce_ms", d.selection_debounce_ms),
        target_suppress_s=_get_float(cp, s, "target_suppress_s", d.target_suppress_s),
        data_timeout_ms=_get_int(cp, s, "data_timeout_ms", d.data_timeout_ms),
        max_targets=_get_int(cp, s, "max_targets", d.max_targets),
        pan_velocity=_get_float(cp, s, "pan_velocity", d.pan_velocity),
        pan_accel=_get_float(cp, s, "pan_accel", d.pan_accel),
        pan_decel=_get_float(cp, s, "pan_decel", d.pan_decel),
        tilt_velocity=_get_float(cp, s, "tilt_velocity", d.tilt_velocity),
        tilt_accel=_get_float(cp, s, "tilt_accel", d.tilt_accel),
        tilt_decel=_get_float(cp, s, "tilt_decel", d.tilt_decel),
    )
    s = "td_receiver"
    r = cfg.td_receiver
    cfg.td_receiver = TdReceiverSection(
        enabled=_get_bool(cp, s, "enabled", r.enabled),
        source_name=_get_str(cp, s, "source_name", r.source_name),
        receiver_mode=_get_choice(cp, s, "receiver_mode", r.receiver_mode),
        bind_ip=_get_str(cp, s, "bind_ip", r.bind_ip),
        port=_get_int(cp, s, "port", r.port),
        multicast_group=_get_str(cp, s, "multicast_group", r.multicast_group),
        iface=_get_str(cp, s, "iface", r.iface),
        loopback=_get_bool(cp, s, "loopback", r.loopback),
        message_format=_get_choice(cp, s, "message_format", r.message_format),
        schema=_get_choice(cp, s, "schema", r.schema),
        elevation_meaning=_get_choice(cp, s, "elevation_meaning", r.elevation_meaning, upper=False),
        polar_origin=_get_choice(cp, s, "polar_origin", r.polar_origin),
        max_packet_bytes=_get_int(cp, s, "max_packet_bytes", r.max_packet_bytes),
        auto_reconnect=_get_bool(cp, s, "auto_reconnect", r.auto_reconnect),
        reconnect_delay_ms=_get_int(cp, s, "reconnect_delay_ms", r.reconnect_delay_ms),
    )
    s = "td_reference"
    p = cfg.td_reference
    # Legacy keys (orig_*, mount_heading_deg, pan_clockwise_positive) are read only
    # when the new key is absent; the aliases are then kept equal to the new fields.
    static_lat = _get_opt_float(cp, s, "static_latitude", _get_opt_float(cp, s, "orig_latitude", p.static_latitude))
    static_lon = _get_opt_float(cp, s, "static_longitude", _get_opt_float(cp, s, "orig_longitude", p.static_longitude))
    static_alt = _get_opt_float(cp, s, "static_altitude_m", _get_opt_float(cp, s, "orig_altitude_m", p.static_altitude_m))
    static_heading = _get_float(cp, s, "static_heading_deg", _get_float(cp, s, "mount_heading_deg", p.static_heading_deg))
    legacy_cw = _get_bool(cp, s, "pan_clockwise_positive", p.pan_sign >= 0)
    pan_sign = _get_int(cp, s, "pan_sign", 1 if legacy_cw else -1)
    position_source = _get_choice(cp, s, "position_source", p.position_source)
    cfg.td_reference = TdReferenceSection(
        datum=_get_choice(cp, s, "datum", p.datum),
        ref_latitude=_get_opt_float(cp, s, "ref_latitude", p.ref_latitude),
        ref_longitude=_get_opt_float(cp, s, "ref_longitude", p.ref_longitude),
        ref_altitude_m=_get_opt_float(cp, s, "ref_altitude_m", p.ref_altitude_m),
        orig_latitude=static_lat,
        orig_longitude=static_lon,
        orig_altitude_m=static_alt,
        description=_get_str(cp, s, "description", p.description),
        position_source=position_source,
        mount_heading_deg=static_heading,
        pan_clockwise_positive=pan_sign >= 0,
        heading_source=_get_choice(cp, s, "heading_source", p.heading_source),
        static_heading_deg=static_heading,
        static_latitude=static_lat,
        static_longitude=static_lon,
        static_altitude_m=static_alt,
        fallback_to_static=_get_bool(cp, s, "fallback_to_static", p.fallback_to_static),
        imu_max_age_ms=_get_int(cp, s, "imu_max_age_ms", p.imu_max_age_ms),
        require_gps_fix=_get_bool(cp, s, "require_gps_fix", p.require_gps_fix),
        heading_offset_deg=_get_float(cp, s, "heading_offset_deg", p.heading_offset_deg),
        heading_sign=_get_int(cp, s, "heading_sign", p.heading_sign),
        mount_offset_up_m=_get_float(cp, s, "mount_offset_up_m", p.mount_offset_up_m),
        mount_offset_forward_m=_get_float(cp, s, "mount_offset_forward_m", p.mount_offset_forward_m),
        mount_offset_starboard_m=_get_float(cp, s, "mount_offset_starboard_m", p.mount_offset_starboard_m),
        mount_yaw_offset_deg=_get_float(cp, s, "mount_yaw_offset_deg", p.mount_yaw_offset_deg),
        pan_sign=pan_sign,
        use_attitude_compensation=_get_bool(cp, s, "use_attitude_compensation", p.use_attitude_compensation),
        polar_bearing_reference=_get_choice(cp, s, "polar_bearing_reference", p.polar_bearing_reference),
    )
    s = "td_diagnostics"
    g = cfg.td_diagnostics
    cfg.td_diagnostics = TdDiagnosticsSection(
        enabled=_get_bool(cp, s, "enabled", g.enabled),
        multicast_group=_get_str(cp, s, "multicast_group", g.multicast_group),
        multicast_port=_get_int(cp, s, "multicast_port", g.multicast_port),
        heartbeat_hz=_get_float(cp, s, "heartbeat_hz", g.heartbeat_hz),
        iface=_get_str(cp, s, "iface", g.iface),
        ttl=_get_int(cp, s, "ttl", g.ttl),
        loopback=_get_bool(cp, s, "loopback", g.loopback),
    )


def _save_td_sections(cp: configparser.ConfigParser, cfg: "AppConfig") -> None:
    td = cfg.target_designator
    cp["target_designator"] = {
        "feature_enabled": str(bool(td.feature_enabled)).lower(),
        "td_on": str(bool(td.td_on)).lower(),
        "mode": str(td.mode),
        "panel_monitor_enabled": str(bool(td.panel_monitor_enabled)).lower(),
        "panel_button_id": str(int(td.panel_button_id)),
        "button_debounce_ms": str(int(td.button_debounce_ms)),
        "drive_output_enabled": str(bool(td.drive_output_enabled)).lower(),
        "dry_run": str(bool(td.dry_run)).lower(),
        "popup_enabled": str(bool(td.popup_enabled)).lower(),
        "default_tilt_deg": str(float(td.default_tilt_deg)),
        "arrival_tolerance_deg": str(float(td.arrival_tolerance_deg)),
        "move_timeout_s": str(float(td.move_timeout_s)),
        "selection_metric": str(td.selection_metric),
        "selection_debounce_ms": str(int(td.selection_debounce_ms)),
        "target_suppress_s": str(float(td.target_suppress_s)),
        "data_timeout_ms": str(int(td.data_timeout_ms)),
        "max_targets": str(int(td.max_targets)),
        "pan_velocity": str(float(td.pan_velocity)),
        "pan_accel": str(float(td.pan_accel)),
        "pan_decel": str(float(td.pan_decel)),
        "tilt_velocity": str(float(td.tilt_velocity)),
        "tilt_accel": str(float(td.tilt_accel)),
        "tilt_decel": str(float(td.tilt_decel)),
    }
    rx = cfg.td_receiver
    cp["td_receiver"] = {
        "enabled": str(bool(rx.enabled)).lower(),
        "source_name": str(rx.source_name),
        "receiver_mode": str(rx.receiver_mode),
        "bind_ip": str(rx.bind_ip),
        "port": str(int(rx.port)),
        "multicast_group": str(rx.multicast_group),
        "iface": str(rx.iface),
        "loopback": str(bool(rx.loopback)).lower(),
        "message_format": str(rx.message_format),
        "schema": str(rx.schema),
        "elevation_meaning": str(rx.elevation_meaning),
        "polar_origin": str(rx.polar_origin),
        "max_packet_bytes": str(int(rx.max_packet_bytes)),
        "auto_reconnect": str(bool(rx.auto_reconnect)).lower(),
        "reconnect_delay_ms": str(int(rx.reconnect_delay_ms)),
    }
    ref = cfg.td_reference
    cp["td_reference"] = {
        "datum": str(ref.datum),
        "ref_latitude": _fmt_opt_float(ref.ref_latitude),
        "ref_longitude": _fmt_opt_float(ref.ref_longitude),
        "ref_altitude_m": _fmt_opt_float(ref.ref_altitude_m),
        "description": str(ref.description),
        "heading_source": str(ref.heading_source),
        "position_source": str(ref.position_source),
        "static_heading_deg": str(float(ref.static_heading_deg)),
        "static_latitude": _fmt_opt_float(ref.static_latitude),
        "static_longitude": _fmt_opt_float(ref.static_longitude),
        "static_altitude_m": _fmt_opt_float(ref.static_altitude_m),
        "fallback_to_static": str(bool(ref.fallback_to_static)).lower(),
        "imu_max_age_ms": str(int(ref.imu_max_age_ms)),
        "require_gps_fix": str(bool(ref.require_gps_fix)).lower(),
        "heading_offset_deg": str(float(ref.heading_offset_deg)),
        "heading_sign": str(int(ref.heading_sign)),
        "mount_offset_up_m": str(float(ref.mount_offset_up_m)),
        "mount_offset_forward_m": str(float(ref.mount_offset_forward_m)),
        "mount_offset_starboard_m": str(float(ref.mount_offset_starboard_m)),
        "mount_yaw_offset_deg": str(float(ref.mount_yaw_offset_deg)),
        "pan_sign": str(int(ref.pan_sign)),
        "use_attitude_compensation": str(bool(ref.use_attitude_compensation)).lower(),
        "polar_bearing_reference": str(ref.polar_bearing_reference),
    }
    dg = cfg.td_diagnostics
    cp["td_diagnostics"] = {
        "enabled": str(bool(dg.enabled)).lower(),
        "multicast_group": str(dg.multicast_group),
        "multicast_port": str(int(dg.multicast_port)),
        "heartbeat_hz": str(float(dg.heartbeat_hz)),
        "iface": str(dg.iface),
        "ttl": str(int(dg.ttl)),
        "loopback": str(bool(dg.loopback)).lower(),
    }


def _is_ipv4(text: str) -> bool:
    import ipaddress

    try:
        ipaddress.IPv4Address(str(text).strip())
        return True
    except ValueError:
        return False


def _is_ipv4_multicast(text: str) -> bool:
    import ipaddress

    try:
        return ipaddress.IPv4Address(str(text).strip()).is_multicast
    except ValueError:
        return False


def _finite(value: object) -> bool:
    import math

    try:
        return math.isfinite(float(value))  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return False


def _whole(value: float) -> bool:
    return _finite(value) and abs(float(value) - round(float(value))) < 1e-9


def td_position_state(lat: Optional[float], lon: Optional[float], alt: Optional[float]) -> str:
    """@brief Return 'SET', 'EMPTY' or 'PARTIAL' for a TD reference position."""
    values = (lat, lon, alt)
    if all(v is None for v in values):
        return "EMPTY"
    if all(v is not None for v in values):
        return "SET"
    return "PARTIAL"


def td_config_errors(cfg: "AppConfig") -> List[str]:
    """
    @brief      Validate every TD setting. Returns a list of human-readable errors.
    @details    Invalid TD values block saving (like every other section) and stop the
                TD manager from starting; they never change values silently.
    """
    errors: List[str] = []
    p = "TD CONFIG INVALID: "
    td = cfg.target_designator
    rx = cfg.td_receiver
    ref = cfg.td_reference
    dg = cfg.td_diagnostics

    if str(td.mode) not in TD_MODES:
        errors.append(f"{p}mode must be one of {', '.join(TD_MODES)} (got '{td.mode}').")
    if not 1 <= int(td.panel_button_id) <= 65535:
        errors.append(f"{p}panel_button_id must be 1..65535.")
    if not 0 <= int(td.button_debounce_ms) <= 5000:
        errors.append(f"{p}button_debounce_ms must be 0..5000.")
    if not _finite(td.default_tilt_deg):
        errors.append(f"{p}default_tilt_deg must be a finite number.")
    if not _finite(td.arrival_tolerance_deg) or float(td.arrival_tolerance_deg) < float(cfg.quantization.angle_quantum_deg):
        errors.append(
            f"{p}arrival_tolerance_deg must be >= angle_quantum_deg ({float(cfg.quantization.angle_quantum_deg):.4f}); "
            "a tolerance finer than one encoder step can never be confirmed."
        )
    if not _finite(td.move_timeout_s) or not 1.0 <= float(td.move_timeout_s) <= 600.0:
        errors.append(f"{p}move_timeout_s must be 1..600.")
    if str(td.selection_metric) not in TD_SELECTION_METRICS:
        errors.append(f"{p}selection_metric must be one of {', '.join(TD_SELECTION_METRICS)}.")
    if not 0 <= int(td.selection_debounce_ms) <= 5000:
        errors.append(f"{p}selection_debounce_ms must be 0..5000.")
    if not _finite(td.target_suppress_s) or not 0.0 <= float(td.target_suppress_s) <= 3600.0:
        errors.append(f"{p}target_suppress_s must be 0..3600.")
    if not 50 <= int(td.data_timeout_ms) <= 600_000:
        errors.append(f"{p}data_timeout_ms must be 50..600000.")
    if not 1 <= int(td.max_targets) <= 10_000:
        errors.append(f"{p}max_targets must be 1..10000.")
    for axis, drive, vel, acc, dec in (
        ("pan", cfg.drive_pan, td.pan_velocity, td.pan_accel, td.pan_decel),
        ("tilt", cfg.drive_tilt, td.tilt_velocity, td.tilt_accel, td.tilt_decel),
    ):
        for name, value, limit in (
            ("velocity", vel, drive.velocity),
            ("accel", acc, drive.accel),
            ("decel", dec, drive.decel),
        ):
            key = f"{axis}_{name}"
            if not _finite(value) or float(value) <= 0.0:
                errors.append(f"{p}{key} must be > 0.")
            elif not _whole(value):
                errors.append(f"{p}{key} must be a whole number (drive accepts integer motion values only).")
            elif float(value) > float(limit):
                errors.append(f"{p}{key} ({float(value):g}) exceeds [drive_{axis}] {name} ({float(limit):g}).")

    if rx.receiver_mode not in TD_RECEIVER_MODES:
        errors.append(f"{p}td_receiver.receiver_mode must be UDP or MULTICAST.")
    if not 0 <= int(rx.port) <= 65535:
        errors.append(f"{p}td_receiver.port must be 0 (unconfigured) or 1..65535.")
    if str(rx.bind_ip).strip() and not _is_ipv4(rx.bind_ip):
        errors.append(f"{p}td_receiver.bind_ip '{rx.bind_ip}' is not a valid IPv4 address.")
    if str(rx.iface).strip() and not _is_ipv4(rx.iface):
        errors.append(f"{p}td_receiver.iface '{rx.iface}' is not a valid IPv4 address.")
    if rx.receiver_mode == "MULTICAST" and str(rx.multicast_group).strip() and not _is_ipv4_multicast(rx.multicast_group):
        errors.append(f"{p}td_receiver.multicast_group '{rx.multicast_group}' is not an IPv4 multicast address (224.0.0.0/4).")
    if bool(rx.enabled) and int(rx.port) > 0 and rx.receiver_mode == "MULTICAST" and not str(rx.multicast_group).strip():
        errors.append(f"{p}td_receiver.multicast_group is required in MULTICAST mode.")
    if rx.message_format not in TD_MESSAGE_FORMATS:
        errors.append(f"{p}td_receiver.message_format must be JSON.")
    if rx.schema not in TD_SCHEMAS:
        errors.append(f"{p}td_receiver.schema must be one of {', '.join(TD_SCHEMAS)}.")
    if rx.elevation_meaning not in TD_ELEVATION_MEANINGS:
        errors.append(f"{p}td_receiver.elevation_meaning must be one of {', '.join(TD_ELEVATION_MEANINGS)}.")
    if rx.polar_origin not in TD_POLAR_ORIGINS:
        errors.append(f"{p}td_receiver.polar_origin must be one of {', '.join(TD_POLAR_ORIGINS)}.")
    if not 64 <= int(rx.max_packet_bytes) <= 65535:
        errors.append(f"{p}td_receiver.max_packet_bytes must be 64..65535.")
    if not 100 <= int(rx.reconnect_delay_ms) <= 60_000:
        errors.append(f"{p}td_receiver.reconnect_delay_ms must be 100..60000.")

    if ref.datum not in TD_DATUMS:
        errors.append(f"{p}td_reference.datum '{ref.datum}' is not supported (WGS84 only).")
    for label, lat, lon, alt in (
        ("reference (ref_*)", ref.ref_latitude, ref.ref_longitude, ref.ref_altitude_m),
        ("static mount (static_*)", ref.static_latitude, ref.static_longitude, ref.static_altitude_m),
    ):
        state = td_position_state(lat, lon, alt)
        if state == "PARTIAL":
            errors.append(f"{p}td_reference {label} position must set latitude, longitude and altitude together, or leave all empty.")
            continue
        if state == "EMPTY":
            continue
        if not _finite(lat) or not -90.0 <= float(lat) <= 90.0:  # type: ignore[arg-type]
            errors.append(f"{p}td_reference {label} latitude must be -90..90.")
        if not _finite(lon) or not -180.0 <= float(lon) <= 180.0:  # type: ignore[arg-type]
            errors.append(f"{p}td_reference {label} longitude must be -180..180.")
        if not _finite(alt) or not -1000.0 <= float(alt) <= 100_000.0:  # type: ignore[arg-type]
            errors.append(f"{p}td_reference {label} altitude_m must be -1000..100000.")
    for key in ("heading_source", "position_source"):
        if str(getattr(ref, key)) not in TD_POSE_SOURCES:
            errors.append(f"{p}td_reference.{key} must be IMU or STATIC (got '{getattr(ref, key)}').")
    for key in ("static_heading_deg", "heading_offset_deg", "mount_yaw_offset_deg"):
        value = getattr(ref, key)
        if not _finite(value) or not -360.0 <= float(value) <= 360.0:
            errors.append(f"{p}td_reference.{key} must be -360..360.")
    for key in ("heading_sign", "pan_sign"):
        if int(getattr(ref, key)) not in (1, -1):
            errors.append(f"{p}td_reference.{key} must be 1 or -1.")
    if not 50 <= int(ref.imu_max_age_ms) <= 10_000:
        errors.append(f"{p}td_reference.imu_max_age_ms must be 50..10000.")
    for key in ("mount_offset_up_m", "mount_offset_forward_m", "mount_offset_starboard_m"):
        value = getattr(ref, key)
        if not _finite(value) or abs(float(value)) > 200.0:
            errors.append(f"{p}td_reference.{key} must be -200..200 m.")
    if str(ref.polar_bearing_reference) not in TD_POLAR_BEARING_REFERENCES:
        errors.append(f"{p}td_reference.polar_bearing_reference must be TRUE_NORTH or SHIP_RELATIVE.")
    if rx.polar_origin == "REFERENCE" and (
        td_position_state(ref.ref_latitude, ref.ref_longitude, ref.ref_altitude_m) != "SET"
        or td_position_state(ref.static_latitude, ref.static_longitude, ref.static_altitude_m) != "SET"
        or str(ref.position_source) != "STATIC"
    ):
        errors.append(
            f"{p}td_receiver.polar_origin=REFERENCE needs position_source=STATIC and both reference and "
            "static mount positions (a fixed sensor position is not supported on a moving ship)."
        )

    if not _is_ipv4_multicast(dg.multicast_group):
        errors.append(f"{p}td_diagnostics.multicast_group '{dg.multicast_group}' is not an IPv4 multicast address.")
    if not 1 <= int(dg.multicast_port) <= 65535:
        errors.append(f"{p}td_diagnostics.multicast_port must be 1..65535.")
    if not _finite(dg.heartbeat_hz) or not 0.1 <= float(dg.heartbeat_hz) <= 10.0:
        errors.append(f"{p}td_diagnostics.heartbeat_hz must be 0.1..10.")
    if str(dg.iface).strip() and not _is_ipv4(dg.iface):
        errors.append(f"{p}td_diagnostics.iface '{dg.iface}' is not a valid IPv4 address.")
    if not 0 <= int(dg.ttl) <= 255:
        errors.append(f"{p}td_diagnostics.ttl must be 0..255.")
    if (
        rx.receiver_mode == "MULTICAST"
        and int(rx.port) == int(dg.multicast_port)
        and str(rx.multicast_group).strip() == str(dg.multicast_group).strip()
    ):
        errors.append(f"{p}td_receiver and td_diagnostics must not share the same group:port.")
    return errors


def update_ini_keys(path: str, section: str, updates: Dict[str, str]) -> None:
    """
    @brief      Update a few keys of one INI section in place, preserving everything else.
    @details    Unlike @ref AppConfig.save this rewrites only the matching `key = value`
                lines (or appends missing keys/section). Comments, ordering, unknown
                sections and all other values are kept unchanged. The file is
                replaced atomically.
    """
    import os
    import re

    target = Path(path)
    raw = target.read_bytes() if target.exists() else b""
    has_bom = raw.startswith(b"\xef\xbb\xbf")
    text = raw.decode("utf-8-sig")
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.splitlines()
    section_norm = section.strip().lower()
    pending = {str(k).strip().lower(): str(v) for k, v in updates.items()}
    header_re = re.compile(r"^\s*\[([^\]]+)\]\s*$")
    key_re = re.compile(r"^(\s*)([^=:\s;#][^=:]*?)(\s*[=:]\s*)(.*)$")

    def _flush_pending(out_lines: List[str], after_index: Optional[int]) -> None:
        insert_at = (after_index + 1) if after_index is not None else len(out_lines)
        for key, value in list(pending.items()):
            out_lines.insert(insert_at, f"{key} = {value}")
            insert_at += 1
        pending.clear()

    in_section = False
    section_found = False
    last_key_index: Optional[int] = None
    out: List[str] = []
    for line in lines:
        header = header_re.match(line)
        if header:
            if in_section and pending:
                _flush_pending(out, last_key_index)
            in_section = header.group(1).strip().lower() == section_norm
            out.append(line)
            if in_section:
                section_found = True
                last_key_index = len(out) - 1
            continue
        if in_section:
            match = key_re.match(line)
            if match and match.group(2).strip().lower() in pending:
                key = match.group(2).strip().lower()
                out.append(f"{match.group(1)}{match.group(2)}{match.group(3)}{pending.pop(key)}")
                last_key_index = len(out) - 1
                continue
            if match:
                out.append(line)
                last_key_index = len(out) - 1
                continue
        out.append(line)
    if pending:
        if section_found:
            _flush_pending(out, last_key_index)
        else:
            if out and out[-1].strip():
                out.append("")
            out.append(f"[{section}]")
            out.extend(f"{key} = {value}" for key, value in pending.items())
            pending.clear()
    body = newline.join(out) + newline
    data = (b"\xef\xbb\xbf" if has_bom else b"") + body.encode("utf-8")
    tmp = target.with_name(target.name + ".td_tmp")
    tmp.write_bytes(data)
    os.replace(str(tmp), str(target))
