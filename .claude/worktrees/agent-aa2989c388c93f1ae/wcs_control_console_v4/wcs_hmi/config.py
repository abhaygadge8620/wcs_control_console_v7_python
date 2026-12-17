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
    pan_actual_deg_path: str = "axes.PAN.state.target_pos"
    tilt_actual_deg_path: str = "axes.TILT.state.target_pos"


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


@dataclass
class TrackerControlSection:
    """
    @class      TrackerControlSection
    @brief      Operator-tunable tracker slewing parameters.
    @details    This section controls tracker update cadence, deadband behavior,
                validity limits, feedback gating, command shaping, and legacy
                compatibility fields retained from earlier IMM experiments.
    @note       Speed and acceleration limits are percentages of the configured
                drive limits, not absolute engineering values.
    """
    update_period_ms: int = 80
    deadband_px: float = 6.0
    command_gain_pct: float = 35.0
    max_position_step_deg: float = 0.08
    tracker_target_lead_limit_deg: float = 1.2
    max_speed_pct: float = 20.0
    max_accel_pct: float = 15.0
    max_command_delta_deg: float = 0.03
    tracker_max_age_ms: int = 250
    tracker_min_command_interval_ms: int = 60
    tracker_feedback_max_age_ms: int = 150
    tracker_require_feedback_after_command: bool = True
    target_arrival_tol_deg: float = 1.0
    disable_arrival_tolerance: bool = False
    target_deadband_deg: float = 0.15
    target_hold_band_deg: float = 0.25
    lowpass_alpha: float = 0.20
    tracker_pan_invert: bool = False
    tracker_tilt_invert: bool = False
    measurement_noise_px: float = 8.0
    q_stationary: float = 0.8
    q_velocity: float = 4.0
    q_acceleration: float = 12.0
    p_stay_stationary: float = 0.92
    p_stay_velocity: float = 0.90
    p_stay_acceleration: float = 0.80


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
    camera_telemetry: CameraTelemetrySection = field(default_factory=CameraTelemetrySection)
    imu_telemetry: ImuTelemetrySection = field(default_factory=ImuTelemetrySection)
    wcs_status_multicast: WcsStatusMulticastSection = field(default_factory=WcsStatusMulticastSection)
    tracker_control: TrackerControlSection = field(default_factory=TrackerControlSection)
    config_errors: List[str] = field(default_factory=list)

    @staticmethod
    def load(path: str) -> "AppConfig":
        """
        @brief      Load configuration from an INI file on disk.
        @details    This factory method builds an AppConfig instance using defaults
                    first and then overlays any values present in the provided INI
                    file. Invalid or missing values fall back to safe defaults so
                    startup remains robust even when configuration is incomplete.
        @param[in]  path str Absolute or relative path to the INI file.
        @return     AppConfig Fully populated configuration object.
        @note       Every helper in this module is designed to fail soft rather than
                    aborting startup because of a single malformed field.
        """
        cp = configparser.ConfigParser()
        cp.read(path, encoding="utf-8")

        cfg = AppConfig()
        cfg.app.simulated_telemetry = _get_bool(cp, "app", "simulated_telemetry", cfg.app.simulated_telemetry)
        cfg.app.log_dir = _get_str(cp, "app", "log_dir", cfg.app.log_dir)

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
        cfg.tracker_control = TrackerControlSection(
            update_period_ms=_get_int(cp, "tracker_control", "update_period_ms", cfg.tracker_control.update_period_ms),
            deadband_px=_get_float(cp, "tracker_control", "deadband_px", cfg.tracker_control.deadband_px),
            command_gain_pct=_get_float(cp, "tracker_control", "command_gain_pct", cfg.tracker_control.command_gain_pct),
            max_position_step_deg=_get_float(
                cp, "tracker_control", "max_position_step_deg", cfg.tracker_control.max_position_step_deg
            ),
            tracker_target_lead_limit_deg=_get_float(
                cp,
                "tracker_control",
                "tracker_target_lead_limit_deg",
                cfg.tracker_control.tracker_target_lead_limit_deg,
            ),
            max_speed_pct=_get_float(cp, "tracker_control", "max_speed_pct", cfg.tracker_control.max_speed_pct),
            max_accel_pct=_get_float(cp, "tracker_control", "max_accel_pct", cfg.tracker_control.max_accel_pct),
            max_command_delta_deg=_get_float(
                cp, "tracker_control", "max_command_delta_deg", cfg.tracker_control.max_command_delta_deg
            ),
            tracker_max_age_ms=_get_int(
                cp, "tracker_control", "tracker_max_age_ms", cfg.tracker_control.tracker_max_age_ms
            ),
            tracker_min_command_interval_ms=_get_int(
                cp,
                "tracker_control",
                "tracker_min_command_interval_ms",
                cfg.tracker_control.tracker_min_command_interval_ms,
            ),
            tracker_feedback_max_age_ms=_get_int(
                cp,
                "tracker_control",
                "tracker_feedback_max_age_ms",
                cfg.tracker_control.tracker_feedback_max_age_ms,
            ),
            tracker_require_feedback_after_command=_get_bool(
                cp,
                "tracker_control",
                "tracker_require_feedback_after_command",
                cfg.tracker_control.tracker_require_feedback_after_command,
            ),
            target_arrival_tol_deg=_get_float(
                cp, "tracker_control", "target_arrival_tol_deg", cfg.tracker_control.target_arrival_tol_deg
            ),
            disable_arrival_tolerance=_get_bool(
                cp, "tracker_control", "disable_arrival_tolerance", cfg.tracker_control.disable_arrival_tolerance
            ),
            target_deadband_deg=_get_float(
                cp, "tracker_control", "target_deadband_deg", cfg.tracker_control.target_deadband_deg
            ),
            target_hold_band_deg=_get_float(
                cp, "tracker_control", "target_hold_band_deg", cfg.tracker_control.target_hold_band_deg
            ),
            lowpass_alpha=_get_float(cp, "tracker_control", "lowpass_alpha", cfg.tracker_control.lowpass_alpha),
            tracker_pan_invert=_get_bool(
                cp, "tracker_control", "tracker_pan_invert", cfg.tracker_control.tracker_pan_invert
            ),
            tracker_tilt_invert=_get_bool(
                cp, "tracker_control", "tracker_tilt_invert", cfg.tracker_control.tracker_tilt_invert
            ),
            measurement_noise_px=_get_float(
                cp, "tracker_control", "measurement_noise_px", cfg.tracker_control.measurement_noise_px
            ),
            q_stationary=_get_float(cp, "tracker_control", "q_stationary", cfg.tracker_control.q_stationary),
            q_velocity=_get_float(cp, "tracker_control", "q_velocity", cfg.tracker_control.q_velocity),
            q_acceleration=_get_float(cp, "tracker_control", "q_acceleration", cfg.tracker_control.q_acceleration),
            p_stay_stationary=_get_float(
                cp, "tracker_control", "p_stay_stationary", cfg.tracker_control.p_stay_stationary
            ),
            p_stay_velocity=_get_float(cp, "tracker_control", "p_stay_velocity", cfg.tracker_control.p_stay_velocity),
            p_stay_acceleration=_get_float(
                cp, "tracker_control", "p_stay_acceleration", cfg.tracker_control.p_stay_acceleration
            ),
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
        cp["tracker_control"] = {
            "update_period_ms": str(self.tracker_control.update_period_ms),
            "command_gain_pct": str(self.tracker_control.command_gain_pct),
            "max_position_step_deg": str(self.tracker_control.max_position_step_deg),
            "tracker_target_lead_limit_deg": str(self.tracker_control.tracker_target_lead_limit_deg),
            "max_speed_pct": str(self.tracker_control.max_speed_pct),
            "max_accel_pct": str(self.tracker_control.max_accel_pct),
            "max_command_delta_deg": str(self.tracker_control.max_command_delta_deg),
            "tracker_max_age_ms": str(self.tracker_control.tracker_max_age_ms),
            "tracker_min_command_interval_ms": str(self.tracker_control.tracker_min_command_interval_ms),
            "tracker_feedback_max_age_ms": str(self.tracker_control.tracker_feedback_max_age_ms),
            "tracker_require_feedback_after_command": str(
                self.tracker_control.tracker_require_feedback_after_command
            ).lower(),
            "target_arrival_tol_deg": str(self.tracker_control.target_arrival_tol_deg),
            "disable_arrival_tolerance": str(self.tracker_control.disable_arrival_tolerance).lower(),
            "target_deadband_deg": str(self.tracker_control.target_deadband_deg),
            "target_hold_band_deg": str(self.tracker_control.target_hold_band_deg),
            "lowpass_alpha": str(self.tracker_control.lowpass_alpha),
            "tracker_pan_invert": str(self.tracker_control.tracker_pan_invert).lower(),
            "tracker_tilt_invert": str(self.tracker_control.tracker_tilt_invert).lower(),
            "deadband_px": str(self.tracker_control.deadband_px),
            "measurement_noise_px": str(self.tracker_control.measurement_noise_px),
            "q_stationary": str(self.tracker_control.q_stationary),
            "q_velocity": str(self.tracker_control.q_velocity),
            "q_acceleration": str(self.tracker_control.q_acceleration),
            "p_stay_stationary": str(self.tracker_control.p_stay_stationary),
            "p_stay_velocity": str(self.tracker_control.p_stay_velocity),
            "p_stay_acceleration": str(self.tracker_control.p_stay_acceleration),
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
