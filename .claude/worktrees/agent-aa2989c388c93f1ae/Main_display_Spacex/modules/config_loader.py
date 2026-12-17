from __future__ import annotations

import configparser
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

from modules.tracker_measurement import TrackerOutputSettings


CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.ini"


def _parse_tuple(value: str, cast=int) -> Tuple:
    parts = [cast(part.strip()) for part in value.split(",") if part.strip()]
    return tuple(parts)


def _get(parser: configparser.ConfigParser, section: str, option: str, fallback, getter: str = "get"):
    if not parser.has_section(section):
        return fallback
    if not parser.has_option(section, option):
        return fallback
    method = getattr(parser, getter)
    return method(section, option)


@dataclass(frozen=True)
class AppSettings:
    console_debug: bool = False


@dataclass(frozen=True)
class WindowSettings:
    frame_width: int = 1920
    frame_height: int = 1080
    fov_horizontal: float = 83.1
    fov_vertical: float = 53.0
    branding_text: str = "CROSSHAIR"
    branding_slogan: str = "AIR DEFENCE SYSTEM"
    highgui_mouse_bindings: bool = True
    show_tracker_telemetry: bool = True
    show_imu_gps: bool = True
    artificial_horizon_enabled: bool = False
    star_field_enabled: bool = False
    adsb_overlay_enabled: bool = False
    adsb_cue_overlay_enabled: bool = True
    hud_adaptive_text_contrast: bool = True
    hud_text_outline_enabled: bool = False
    graticule_modes: Tuple[str, ...] = (
        "Horizontal",
        "Vertical",
        "Both",
        "Crosshair",
        "CircleCrosshair",
        "Blank",
    )
    default_graticule_mode: str = "Blank"
    status_blink_hz: float = 2.0
    ui_poll_interval_sec: float = 0.10


@dataclass(frozen=True)
class TrackerSettings:
    udp_ip: str = "0.0.0.0"
    udp_port: int = 5005
    invert_pan_axis: bool = False
    invert_tilt_axis: bool = True
    mount_yaw_deg: float = 0.0
    mount_pitch_deg: float = 0.0
    alpha: float = 0.3
    udp_timeout: float = 0.5
    udp_bufsize: int = 1024
    adsb_guard_deg: float = 2.0
    lost_frame_threshold: int = 100


@dataclass(frozen=True)
class VideoSettings:
    retry_interval_sec: float = 5.0
    open_timeout_sec: float = 10.0
    frame_timeout_sec: float = 2.0
    frozen_frame_timeout_sec: float = 3.0
    internal_enumeration_wait_sec: float = 5.0
    default_source: str = ""
    default_source_index: int = 0
    internal_source_index: int = -1
    internal_source_name: str = ""
    v4l2_width: int = 0
    v4l2_height: int = 0
    v4l2_fourcc: str = ""
    source_labels: Tuple[str, ...] = (
        "SDI",
        "RTSP:LOW_LIGHT",
        "RTSP:DAY",
        "RTSP:THERMAL",
    )
    source_paths: Tuple[str, ...] = (
        "/dev/video0",
        "rtsp://192.168.1.103:554/day1",
        "rtsp://192.168.1.103:554/day2",
        "rtsp://192.168.1.103:554/thermal",
    )


@dataclass(frozen=True)
class MissileSettings:
    initial_states: Tuple[int, ...] = (0, 1, 2, 5)
    led_total: int = 30
    led_update_interval: float = 1.0
    led_enabled: bool = True


@dataclass(frozen=True)
class CameraTelemetrySettings:
    group_ip: str = "239.255.2.4"
    port: int = 50104


@dataclass(frozen=True)
class CameraGeometrySettings:
    day_offset_mm: Tuple[float, float] = (0.0, 0.0)
    low_light_offset_mm: Tuple[float, float] = (0.0, 0.0)
    thermal_offset_mm: Tuple[float, float] = (0.0, 0.0)


@dataclass(frozen=True)
class SpotLightSettings:
    beamwidth_deg: float = 1.0
    min_range_m: float = 100.0
    max_range_m: float = 10000.0
    m1_offset_mm: Tuple[float, float] = (220.0, 70.0)
    m2_offset_mm: Tuple[float, float] = (-220.0, 70.0)
    m3_offset_mm: Tuple[float, float] = (220.0, -70.0)
    m4_offset_mm: Tuple[float, float] = (-220.0, -70.0)


@dataclass(frozen=True)
class DriveTelemetrySettings:
    group_ip: str = "239.255.0.1"
    port: int = 50100


@dataclass(frozen=True)
class ImuTelemetrySettings:
    group_ip: str = "239.255.0.2"
    port: int = 50000
    iface: str = ""


@dataclass(frozen=True)
class ImuHudRowSettings:
    label: str = "ROLL"
    value_path: str = "nav_para1.euler_deg.0"
    value_format: str = "signed_deg"


@dataclass(frozen=True)
class ImuHudSectionSettings:
    title: str = "MOTION"
    rows: Tuple[ImuHudRowSettings, ...] = (
        ImuHudRowSettings(label="ROLL", value_path="nav_para1.euler_deg.0", value_format="signed_deg"),
        ImuHudRowSettings(label="PITCH", value_path="nav_para1.euler_deg.1", value_format="signed_deg"),
        ImuHudRowSettings(label="YAW", value_path="nav_para1.euler_deg.2", value_format="unsigned_deg"),
    )


@dataclass(frozen=True)
class ImuHudSettings:
    primary: ImuHudSectionSettings = ImuHudSectionSettings()
    secondary: ImuHudSectionSettings = ImuHudSectionSettings(
        title="NAV",
        rows=(
            ImuHudRowSettings(label="COG", value_path="gps_para.cog_deg", value_format="unsigned_deg"),
            ImuHudRowSettings(label="SOG", value_path="gps_para.sog_kn", value_format="knots"),
        ),
    )


@dataclass(frozen=True)
class ExternalTrackSettings:
    enabled: bool = True
    group_ip: str = "239.255.2.5"
    port: int = 50105
    ttl: int = 1


@dataclass(frozen=True)
class AdsbSettings:
    enabled: bool = False
    udp_host: str = "0.0.0.0"
    udp_port: int = 30003
    max_track_age_sec: float = 15.0
    max_radius_km: float = 20.0
    display_smoothing_sec: float = 0.35
    display_prediction_hold_sec: float = 10.0
    display_drop_after_sec: float = 10.0
    geometry_mode: str = "ecef"
    altitude_shim_enabled: bool = True
    qnh_hpa: float = 1013.25
    baro_bias_ft: float = 0.0
    geoid_sep_m: float = 0.0
    clamp_ft_min: float = -2000.0
    clamp_ft_max: float = 60000.0
    ppi_north_up: bool = True
    ppi_center_x: int = -1
    ppi_center_y: int = -1
    ppi_radius_km: float = 20.0
    ppi_pixels_per_km: float = 0.0
    ppi_diameter_px: int = 0
    ppi_opacity: float = 0.75
    ppi_ring_count: int = 3
    ppi_show_labels: bool = True
    cue_enabled: bool = True
    cue_guard_margin_deg: float = 2.0
    cue_box_width_px: int = 140
    cue_box_height_px: int = 140


@dataclass(frozen=True)
class PanelIoSettings:
    group_ip: str = "239.255.2.3"
    port: int = 50103
    iface: str = ""
    staleness_ms: int = 1500


@dataclass(frozen=True)
class JoystickDropSettings:
    enabled: bool = True
    group_ip: str = "239.255.2.2"
    port: int = 50101
    iface: str = ""
    staleness_ms: int = 1500
    button_index: int = 5


@dataclass(frozen=True)
class TrackerTelemetryPublishSettings:
    enabled: bool = True
    group_ip: str = "239.255.2.6"
    port: int = 50106
    ttl: int = 1
    iface: str = ""
    loopback: bool = True
    period_sec: float = 0.1


@dataclass(frozen=True)
class LocalTrackerSettings:
    enabled: bool = True
    algorithm: str = "csrt"
    processing_scale: float = 0.5
    update_interval_frames: int = 2
    trail_persistence_sec: float = 5.0
    trail_max_points: int = 64
    max_failed_frames: int = 10
    jump_reject_min_px: float = 60.0
    jump_reject_factor: float = 2.5
    panel_drop_enabled: bool = True
    panel_drop_input_name: str = "DROP"


@dataclass(frozen=True)
class ManualTrackSettings:
    default_box_width_px: int = 20
    default_box_height_px: int = 20


@dataclass(frozen=True)
class WcsStatusReceiveSettings:
    enabled: bool = True
    group_ip: str = "239.255.2.7"
    port: int = 50107
    iface: str = ""
    staleness_ms: int = 2000


@dataclass(frozen=True)
class CceStatusReceiveSettings:
    enabled: bool = True
    group_ip: str = "239.255.0.8"
    port: int = 50108
    iface: str = ""
    staleness_ms: int = 2000
    bcu_request_flash_period_ms: int = 500


@dataclass(frozen=True)
class UlmSettings:
    first_left: bool = False
    first_right: bool = False
    second_left: bool = False
    second_right: bool = False


@dataclass(frozen=True)
class AstropySettings:
    iers_auto_max_age_days: Optional[float] = 30.0


@dataclass(frozen=True)
class AppConfig:
    app: AppSettings
    window: WindowSettings
    tracker: TrackerSettings
    video: VideoSettings
    missile: MissileSettings
    camera_telemetry: CameraTelemetrySettings
    camera_geometry: CameraGeometrySettings
    spot_light: SpotLightSettings
    drive_telemetry: DriveTelemetrySettings
    imu_telemetry: ImuTelemetrySettings
    imu_hud: ImuHudSettings
    external_track: ExternalTrackSettings
    adsb: AdsbSettings
    panel_io: PanelIoSettings
    joystick_drop: JoystickDropSettings
    tracker_telemetry_publish: TrackerTelemetryPublishSettings
    tracker_output: TrackerOutputSettings
    local_tracker: LocalTrackerSettings
    manual_track: ManualTrackSettings
    wcs_status_receive: WcsStatusReceiveSettings
    cce_status_receive: CceStatusReceiveSettings
    ulm: UlmSettings
    astropy: AstropySettings


def _parse_optional_float(value, fallback: Optional[float]) -> Optional[float]:
    if value is None:
        return fallback
    text = str(value).strip()
    if not text:
        return fallback
    if text.lower() == "none":
        return None
    try:
        return float(text)
    except (TypeError, ValueError):
        return fallback


def _parse_imu_hud_rows(value: str, fallback: Tuple[ImuHudRowSettings, ...]) -> Tuple[ImuHudRowSettings, ...]:
    rows = []
    for entry in str(value or "").split(","):
        entry = entry.strip()
        if not entry:
            continue
        parts = [part.strip() for part in entry.split("|")]
        if len(parts) < 2:
            continue
        label = parts[0] or "VALUE"
        value_path = parts[1]
        value_format = parts[2] if len(parts) >= 3 and parts[2] else "text"
        rows.append(
            ImuHudRowSettings(
                label=label,
                value_path=value_path,
                value_format=value_format,
            )
        )
    return tuple(rows) if rows else fallback


def load_app_config(path: Path = CONFIG_PATH) -> AppConfig:
    parser = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
    if path.exists():
        parser.read(path)

    app_defaults = AppSettings()
    app = AppSettings(
        console_debug=_get(parser, "app", "console_debug", app_defaults.console_debug, getter="getboolean"),
    )

    window_defaults = WindowSettings()
    graticule_value = _get(
        parser,
        "window",
        "graticule_modes",
        ",".join(window_defaults.graticule_modes),
    )
    window = WindowSettings(
        frame_width=_get(parser, "window", "frame_width", window_defaults.frame_width, getter="getint"),
        frame_height=_get(parser, "window", "frame_height", window_defaults.frame_height, getter="getint"),
        fov_horizontal=_get(parser, "window", "fov_horizontal", window_defaults.fov_horizontal, getter="getfloat"),
        fov_vertical=_get(parser, "window", "fov_vertical", window_defaults.fov_vertical, getter="getfloat"),
        branding_text=_get(parser, "window", "branding_text", window_defaults.branding_text).strip(),
        branding_slogan=_get(parser, "window", "branding_slogan", window_defaults.branding_slogan).strip(),
        highgui_mouse_bindings=_get(parser, "window", "highgui_mouse_bindings", window_defaults.highgui_mouse_bindings, getter="getboolean"),
        show_tracker_telemetry=_get(parser, "window", "show_tracker_telemetry", window_defaults.show_tracker_telemetry, getter="getboolean"),
        show_imu_gps=_get(parser, "window", "show_imu_gps", window_defaults.show_imu_gps, getter="getboolean"),
        artificial_horizon_enabled=_get(parser, "window", "artificial_horizon_enabled", window_defaults.artificial_horizon_enabled, getter="getboolean"),
        star_field_enabled=_get(parser, "window", "star_field_enabled", window_defaults.star_field_enabled, getter="getboolean"),
        adsb_overlay_enabled=_get(parser, "window", "adsb_overlay_enabled", window_defaults.adsb_overlay_enabled, getter="getboolean"),
        adsb_cue_overlay_enabled=_get(parser, "window", "adsb_cue_overlay_enabled", window_defaults.adsb_cue_overlay_enabled, getter="getboolean"),
        hud_adaptive_text_contrast=_get(parser, "window", "hud_adaptive_text_contrast", window_defaults.hud_adaptive_text_contrast, getter="getboolean"),
        hud_text_outline_enabled=_get(parser, "window", "hud_text_outline_enabled", window_defaults.hud_text_outline_enabled, getter="getboolean"),
        graticule_modes=tuple(mode.strip() for mode in graticule_value.split(",") if mode.strip()),
        default_graticule_mode=_get(parser, "window", "default_graticule_mode", window_defaults.default_graticule_mode),
        status_blink_hz=_get(parser, "window", "status_blink_hz", window_defaults.status_blink_hz, getter="getfloat"),
        ui_poll_interval_sec=_get(parser, "window", "ui_poll_interval_sec", window_defaults.ui_poll_interval_sec, getter="getfloat"),
    )

    tracker_defaults = TrackerSettings()
    tracker = TrackerSettings(
        udp_ip=_get(parser, "tracker", "udp_ip", tracker_defaults.udp_ip),
        udp_port=_get(parser, "tracker", "udp_port", tracker_defaults.udp_port, getter="getint"),
        invert_pan_axis=_get(parser, "tracker", "invert_pan_axis", tracker_defaults.invert_pan_axis, getter="getboolean"),
        invert_tilt_axis=_get(parser, "tracker", "invert_tilt_axis", tracker_defaults.invert_tilt_axis, getter="getboolean"),
        mount_yaw_deg=_get(parser, "tracker", "mount_yaw_deg", tracker_defaults.mount_yaw_deg, getter="getfloat"),
        mount_pitch_deg=_get(parser, "tracker", "mount_pitch_deg", tracker_defaults.mount_pitch_deg, getter="getfloat"),
        alpha=_get(parser, "tracker", "alpha", tracker_defaults.alpha, getter="getfloat"),
        udp_timeout=_get(parser, "tracker", "udp_timeout", tracker_defaults.udp_timeout, getter="getfloat"),
        udp_bufsize=_get(parser, "tracker", "udp_bufsize", tracker_defaults.udp_bufsize, getter="getint"),
        adsb_guard_deg=_get(parser, "tracker", "adsb_guard_deg", tracker_defaults.adsb_guard_deg, getter="getfloat"),
        lost_frame_threshold=_get(parser, "tracker", "lost_frame_threshold", tracker_defaults.lost_frame_threshold, getter="getint"),
    )

    video_defaults = VideoSettings()
    video_labels = tuple(
        part.strip()
        for part in _get(parser, "video", "source_labels", ",".join(video_defaults.source_labels)).split(",")
        if part.strip()
    )
    video_paths = tuple(
        part.strip()
        for part in _get(parser, "video", "source_paths", ",".join(video_defaults.source_paths)).split(",")
        if part.strip()
    )
    if not video_labels or not video_paths or len(video_labels) != len(video_paths):
        video_labels = video_defaults.source_labels
        video_paths = video_defaults.source_paths
    default_source_index = _get(
        parser,
        "video",
        "default_source_index",
        video_defaults.default_source_index,
        getter="getint",
    )
    if default_source_index < 0 or default_source_index >= len(video_paths):
        default_source_index = video_defaults.default_source_index
    default_source = _get(
        parser,
        "video",
        "default_source",
        video_defaults.default_source,
    ).strip()
    internal_source_index = _get(
        parser,
        "video",
        "internal_source_index",
        video_defaults.internal_source_index,
        getter="getint",
    )
    internal_source_name = _get(
        parser,
        "video",
        "internal_source_name",
        video_defaults.internal_source_name,
    ).strip()
    video = VideoSettings(
        retry_interval_sec=_get(parser, "video", "retry_interval_sec", video_defaults.retry_interval_sec, getter="getfloat"),
        open_timeout_sec=_get(parser, "video", "open_timeout_sec", video_defaults.open_timeout_sec, getter="getfloat"),
        frame_timeout_sec=_get(parser, "video", "frame_timeout_sec", video_defaults.frame_timeout_sec, getter="getfloat"),
        frozen_frame_timeout_sec=_get(parser, "video", "frozen_frame_timeout_sec", video_defaults.frozen_frame_timeout_sec, getter="getfloat"),
        internal_enumeration_wait_sec=_get(parser, "video", "internal_enumeration_wait_sec", video_defaults.internal_enumeration_wait_sec, getter="getfloat"),
        default_source=default_source,
        default_source_index=default_source_index,
        internal_source_index=internal_source_index,
        internal_source_name=internal_source_name,
        v4l2_width=_get(parser, "video", "v4l2_width", video_defaults.v4l2_width, getter="getint"),
        v4l2_height=_get(parser, "video", "v4l2_height", video_defaults.v4l2_height, getter="getint"),
        v4l2_fourcc=_get(parser, "video", "v4l2_fourcc", video_defaults.v4l2_fourcc).strip(),
        source_labels=video_labels,
        source_paths=video_paths,
    )

    missile_defaults = MissileSettings()
    missile_initial_states = _parse_tuple(
        _get(parser, "missile", "initial_states", ",".join(map(str, missile_defaults.initial_states))),
        int,
    )
    if not missile_initial_states:
        missile_initial_states = missile_defaults.initial_states

    missile = MissileSettings(
        initial_states=missile_initial_states,
        led_total=_get(parser, "missile", "led_total", missile_defaults.led_total, getter="getint"),
        led_update_interval=_get(parser, "missile", "led_update_interval", missile_defaults.led_update_interval, getter="getfloat"),
        led_enabled=_get(parser, "missile", "led_enabled", missile_defaults.led_enabled, getter="getboolean"),
    )

    camera_telemetry_defaults = CameraTelemetrySettings()
    camera_telemetry = CameraTelemetrySettings(
        group_ip=_get(parser, "camera_telemetry", "group_ip", camera_telemetry_defaults.group_ip),
        port=_get(parser, "camera_telemetry", "port", camera_telemetry_defaults.port, getter="getint"),
    )

    camera_geometry_defaults = CameraGeometrySettings()
    day_offset_mm = _parse_tuple(
        _get(
            parser,
            "camera_geometry",
            "day_offset_mm",
            ",".join(map(str, camera_geometry_defaults.day_offset_mm)),
        ),
        float,
    )
    low_light_offset_mm = _parse_tuple(
        _get(
            parser,
            "camera_geometry",
            "low_light_offset_mm",
            ",".join(map(str, camera_geometry_defaults.low_light_offset_mm)),
        ),
        float,
    )
    thermal_offset_mm = _parse_tuple(
        _get(
            parser,
            "camera_geometry",
            "thermal_offset_mm",
            ",".join(map(str, camera_geometry_defaults.thermal_offset_mm)),
        ),
        float,
    )
    if len(day_offset_mm) != 2:
        day_offset_mm = camera_geometry_defaults.day_offset_mm
    if len(low_light_offset_mm) != 2:
        low_light_offset_mm = camera_geometry_defaults.low_light_offset_mm
    if len(thermal_offset_mm) != 2:
        thermal_offset_mm = camera_geometry_defaults.thermal_offset_mm
    camera_geometry = CameraGeometrySettings(
        day_offset_mm=(float(day_offset_mm[0]), float(day_offset_mm[1])),
        low_light_offset_mm=(float(low_light_offset_mm[0]), float(low_light_offset_mm[1])),
        thermal_offset_mm=(float(thermal_offset_mm[0]), float(thermal_offset_mm[1])),
    )

    spot_light_defaults = SpotLightSettings()
    m1_offset_mm = _parse_tuple(
        _get(
            parser,
            "spot_light",
            "m1_offset_mm",
            ",".join(map(str, spot_light_defaults.m1_offset_mm)),
        ),
        float,
    )
    m2_offset_mm = _parse_tuple(
        _get(
            parser,
            "spot_light",
            "m2_offset_mm",
            ",".join(map(str, spot_light_defaults.m2_offset_mm)),
        ),
        float,
    )
    m3_offset_mm = _parse_tuple(
        _get(
            parser,
            "spot_light",
            "m3_offset_mm",
            ",".join(map(str, spot_light_defaults.m3_offset_mm)),
        ),
        float,
    )
    m4_offset_mm = _parse_tuple(
        _get(
            parser,
            "spot_light",
            "m4_offset_mm",
            ",".join(map(str, spot_light_defaults.m4_offset_mm)),
        ),
        float,
    )
    if len(m1_offset_mm) != 2:
        m1_offset_mm = spot_light_defaults.m1_offset_mm
    if len(m2_offset_mm) != 2:
        m2_offset_mm = spot_light_defaults.m2_offset_mm
    if len(m3_offset_mm) != 2:
        m3_offset_mm = spot_light_defaults.m3_offset_mm
    if len(m4_offset_mm) != 2:
        m4_offset_mm = spot_light_defaults.m4_offset_mm
    min_range_m = float(
        _get(
            parser,
            "spot_light",
            "min_range_m",
            spot_light_defaults.min_range_m,
            getter="getfloat",
        )
    )
    max_range_m = float(
        _get(
            parser,
            "spot_light",
            "max_range_m",
            spot_light_defaults.max_range_m,
            getter="getfloat",
        )
    )
    if max_range_m < min_range_m:
        min_range_m, max_range_m = max_range_m, min_range_m
    spot_light = SpotLightSettings(
        beamwidth_deg=float(
            _get(
                parser,
                "spot_light",
                "beamwidth_deg",
                spot_light_defaults.beamwidth_deg,
                getter="getfloat",
            )
        ),
        min_range_m=min_range_m,
        max_range_m=max_range_m,
        m1_offset_mm=(float(m1_offset_mm[0]), float(m1_offset_mm[1])),
        m2_offset_mm=(float(m2_offset_mm[0]), float(m2_offset_mm[1])),
        m3_offset_mm=(float(m3_offset_mm[0]), float(m3_offset_mm[1])),
        m4_offset_mm=(float(m4_offset_mm[0]), float(m4_offset_mm[1])),
    )

    drive_telemetry_defaults = DriveTelemetrySettings()
    drive_telemetry = DriveTelemetrySettings(
        group_ip=_get(parser, "drive_telemetry", "group_ip", drive_telemetry_defaults.group_ip),
        port=_get(parser, "drive_telemetry", "port", drive_telemetry_defaults.port, getter="getint"),
    )

    imu_telemetry_defaults = ImuTelemetrySettings()
    imu_telemetry = ImuTelemetrySettings(
        group_ip=_get(parser, "imu_telemetry", "group_ip", imu_telemetry_defaults.group_ip),
        port=_get(parser, "imu_telemetry", "port", imu_telemetry_defaults.port, getter="getint"),
        iface=_get(parser, "imu_telemetry", "iface", imu_telemetry_defaults.iface).strip(),
    )

    imu_hud_defaults = ImuHudSettings()
    imu_hud = ImuHudSettings(
        primary=ImuHudSectionSettings(
            title=_get(parser, "imu_hud", "primary_title", imu_hud_defaults.primary.title).strip() or imu_hud_defaults.primary.title,
            rows=_parse_imu_hud_rows(
                _get(
                    parser,
                    "imu_hud",
                    "primary_rows",
                    ",".join(
                        f"{row.label}|{row.value_path}|{row.value_format}"
                        for row in imu_hud_defaults.primary.rows
                    ),
                ),
                imu_hud_defaults.primary.rows,
            ),
        ),
        secondary=ImuHudSectionSettings(
            title=_get(parser, "imu_hud", "secondary_title", imu_hud_defaults.secondary.title).strip() or imu_hud_defaults.secondary.title,
            rows=_parse_imu_hud_rows(
                _get(
                    parser,
                    "imu_hud",
                    "secondary_rows",
                    ",".join(
                        f"{row.label}|{row.value_path}|{row.value_format}"
                        for row in imu_hud_defaults.secondary.rows
                    ),
                ),
                imu_hud_defaults.secondary.rows,
            ),
        ),
    )

    external_track_defaults = ExternalTrackSettings()
    external_track = ExternalTrackSettings(
        enabled=_get(parser, "external_track", "enabled", external_track_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "external_track", "group_ip", external_track_defaults.group_ip),
        port=_get(parser, "external_track", "port", external_track_defaults.port, getter="getint"),
        ttl=_get(parser, "external_track", "ttl", external_track_defaults.ttl, getter="getint"),
    )

    adsb_defaults = AdsbSettings()
    adsb = AdsbSettings(
        enabled=_get(parser, "adsb", "enabled", adsb_defaults.enabled, getter="getboolean"),
        udp_host=_get(parser, "adsb", "udp_host", adsb_defaults.udp_host).strip(),
        udp_port=_get(parser, "adsb", "udp_port", adsb_defaults.udp_port, getter="getint"),
        max_track_age_sec=_get(parser, "adsb", "max_track_age_sec", adsb_defaults.max_track_age_sec, getter="getfloat"),
        max_radius_km=_get(parser, "adsb", "max_radius_km", adsb_defaults.max_radius_km, getter="getfloat"),
        display_smoothing_sec=_get(parser, "adsb", "display_smoothing_sec", adsb_defaults.display_smoothing_sec, getter="getfloat"),
        display_prediction_hold_sec=_get(parser, "adsb", "display_prediction_hold_sec", adsb_defaults.display_prediction_hold_sec, getter="getfloat"),
        display_drop_after_sec=_get(parser, "adsb", "display_drop_after_sec", adsb_defaults.display_drop_after_sec, getter="getfloat"),
        geometry_mode=_get(parser, "adsb", "geometry_mode", adsb_defaults.geometry_mode).strip() or adsb_defaults.geometry_mode,
        altitude_shim_enabled=_get(parser, "adsb", "altitude_shim_enabled", adsb_defaults.altitude_shim_enabled, getter="getboolean"),
        qnh_hpa=_get(parser, "adsb", "qnh_hpa", adsb_defaults.qnh_hpa, getter="getfloat"),
        baro_bias_ft=_get(parser, "adsb", "baro_bias_ft", adsb_defaults.baro_bias_ft, getter="getfloat"),
        geoid_sep_m=_get(parser, "adsb", "geoid_sep_m", adsb_defaults.geoid_sep_m, getter="getfloat"),
        clamp_ft_min=_get(parser, "adsb", "clamp_ft_min", adsb_defaults.clamp_ft_min, getter="getfloat"),
        clamp_ft_max=_get(parser, "adsb", "clamp_ft_max", adsb_defaults.clamp_ft_max, getter="getfloat"),
        ppi_north_up=_get(parser, "adsb", "ppi_north_up", adsb_defaults.ppi_north_up, getter="getboolean"),
        ppi_center_x=_get(parser, "adsb", "ppi_center_x", adsb_defaults.ppi_center_x, getter="getint"),
        ppi_center_y=_get(parser, "adsb", "ppi_center_y", adsb_defaults.ppi_center_y, getter="getint"),
        ppi_radius_km=_get(parser, "adsb", "ppi_radius_km", adsb_defaults.ppi_radius_km, getter="getfloat"),
        ppi_pixels_per_km=_get(parser, "adsb", "ppi_pixels_per_km", adsb_defaults.ppi_pixels_per_km, getter="getfloat"),
        ppi_diameter_px=_get(parser, "adsb", "ppi_diameter_px", adsb_defaults.ppi_diameter_px, getter="getint"),
        ppi_opacity=_get(parser, "adsb", "ppi_opacity", adsb_defaults.ppi_opacity, getter="getfloat"),
        ppi_ring_count=_get(parser, "adsb", "ppi_ring_count", adsb_defaults.ppi_ring_count, getter="getint"),
        ppi_show_labels=_get(parser, "adsb", "ppi_show_labels", adsb_defaults.ppi_show_labels, getter="getboolean"),
        cue_enabled=_get(parser, "adsb", "cue_enabled", adsb_defaults.cue_enabled, getter="getboolean"),
        cue_guard_margin_deg=_get(parser, "adsb", "cue_guard_margin_deg", adsb_defaults.cue_guard_margin_deg, getter="getfloat"),
        cue_box_width_px=_get(parser, "adsb", "cue_box_width_px", adsb_defaults.cue_box_width_px, getter="getint"),
        cue_box_height_px=_get(parser, "adsb", "cue_box_height_px", adsb_defaults.cue_box_height_px, getter="getint"),
    )

    panel_io_defaults = PanelIoSettings()
    panel_io = PanelIoSettings(
        group_ip=_get(parser, "panel_io", "group_ip", panel_io_defaults.group_ip),
        port=_get(parser, "panel_io", "port", panel_io_defaults.port, getter="getint"),
        iface=_get(parser, "panel_io", "iface", panel_io_defaults.iface).strip(),
        staleness_ms=_get(parser, "panel_io", "staleness_ms", panel_io_defaults.staleness_ms, getter="getint"),
    )

    joystick_drop_defaults = JoystickDropSettings()
    joystick_drop = JoystickDropSettings(
        enabled=_get(parser, "joystick_drop", "enabled", joystick_drop_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "joystick_drop", "group_ip", joystick_drop_defaults.group_ip),
        port=_get(parser, "joystick_drop", "port", joystick_drop_defaults.port, getter="getint"),
        iface=_get(parser, "joystick_drop", "iface", joystick_drop_defaults.iface).strip(),
        staleness_ms=_get(parser, "joystick_drop", "staleness_ms", joystick_drop_defaults.staleness_ms, getter="getint"),
        button_index=_get(parser, "joystick_drop", "button_index", joystick_drop_defaults.button_index, getter="getint"),
    )

    tracker_telem_defaults = TrackerTelemetryPublishSettings()
    tracker_telemetry_publish = TrackerTelemetryPublishSettings(
        enabled=_get(parser, "tracker_telemetry_publish", "enabled", tracker_telem_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "tracker_telemetry_publish", "group_ip", tracker_telem_defaults.group_ip),
        port=_get(parser, "tracker_telemetry_publish", "port", tracker_telem_defaults.port, getter="getint"),
        ttl=_get(parser, "tracker_telemetry_publish", "ttl", tracker_telem_defaults.ttl, getter="getint"),
        iface=_get(parser, "tracker_telemetry_publish", "iface", tracker_telem_defaults.iface).strip(),
        loopback=_get(parser, "tracker_telemetry_publish", "loopback", tracker_telem_defaults.loopback, getter="getboolean"),
        period_sec=_get(parser, "tracker_telemetry_publish", "period_sec", tracker_telem_defaults.period_sec, getter="getfloat"),
    )

    tracker_output_defaults = TrackerOutputSettings()
    tracker_output = TrackerOutputSettings(
        jitter_reduction_mode=_get(parser, "tracker_output", "jitter_reduction_mode", tracker_output_defaults.jitter_reduction_mode).strip(),
        publish_mode=_get(parser, "tracker_output", "publish_mode", tracker_output_defaults.publish_mode).strip(),
        publish_cadence_hz=_get(parser, "tracker_output", "publish_cadence_hz", tracker_output_defaults.publish_cadence_hz, getter="getfloat"),
        publish_period_ms=_get(parser, "tracker_output", "publish_period_ms", tracker_output_defaults.publish_period_ms, getter="getint"),
        pixel_deadband_px=_get(parser, "tracker_output", "pixel_deadband_px", tracker_output_defaults.pixel_deadband_px, getter="getfloat"),
        pixel_hold_band_px=_get(parser, "tracker_output", "pixel_hold_band_px", tracker_output_defaults.pixel_hold_band_px, getter="getfloat"),
        angular_deadband_deg=_get(parser, "tracker_output", "angular_deadband_deg", tracker_output_defaults.angular_deadband_deg, getter="getfloat"),
        max_pan_error_deg=_get(parser, "tracker_output", "max_pan_error_deg", tracker_output_defaults.max_pan_error_deg, getter="getfloat"),
        max_tilt_error_deg=_get(parser, "tracker_output", "max_tilt_error_deg", tracker_output_defaults.max_tilt_error_deg, getter="getfloat"),
        measurement_lowpass_alpha=_get(parser, "tracker_output", "measurement_lowpass_alpha", tracker_output_defaults.measurement_lowpass_alpha, getter="getfloat"),
        max_measurement_jump_deg=_get(parser, "tracker_output", "max_measurement_jump_deg", tracker_output_defaults.max_measurement_jump_deg, getter="getfloat"),
        publish_when_lost=_get(parser, "tracker_output", "publish_when_lost", tracker_output_defaults.publish_when_lost, getter="getboolean"),
        lost_publish_period_ms=_get(parser, "tracker_output", "lost_publish_period_ms", tracker_output_defaults.lost_publish_period_ms, getter="getint"),
        stale_after_ms=_get(parser, "tracker_output", "stale_after_ms", tracker_output_defaults.stale_after_ms, getter="getint"),
        include_tracker_metadata=_get(parser, "tracker_output", "include_tracker_metadata", tracker_output_defaults.include_tracker_metadata, getter="getboolean"),
        tracker_pan_invert=_get(parser, "tracker_output", "tracker_pan_invert", tracker_output_defaults.tracker_pan_invert, getter="getboolean"),
        tracker_tilt_invert=_get(parser, "tracker_output", "tracker_tilt_invert", tracker_output_defaults.tracker_tilt_invert, getter="getboolean"),
        one_euro_min_cutoff_hz=_get(parser, "tracker_output", "one_euro_min_cutoff_hz", tracker_output_defaults.one_euro_min_cutoff_hz, getter="getfloat"),
        one_euro_beta=_get(parser, "tracker_output", "one_euro_beta", tracker_output_defaults.one_euro_beta, getter="getfloat"),
        one_euro_derivative_cutoff_hz=_get(parser, "tracker_output", "one_euro_derivative_cutoff_hz", tracker_output_defaults.one_euro_derivative_cutoff_hz, getter="getfloat"),
    )

    local_tracker_defaults = LocalTrackerSettings()
    local_tracker = LocalTrackerSettings(
        enabled=_get(parser, "local_tracker", "enabled", local_tracker_defaults.enabled, getter="getboolean"),
        algorithm=_get(parser, "local_tracker", "algorithm", local_tracker_defaults.algorithm).strip(),
        processing_scale=_get(parser, "local_tracker", "processing_scale", local_tracker_defaults.processing_scale, getter="getfloat"),
        update_interval_frames=_get(parser, "local_tracker", "update_interval_frames", local_tracker_defaults.update_interval_frames, getter="getint"),
        trail_persistence_sec=_get(parser, "local_tracker", "trail_persistence_sec", local_tracker_defaults.trail_persistence_sec, getter="getfloat"),
        trail_max_points=_get(parser, "local_tracker", "trail_max_points", local_tracker_defaults.trail_max_points, getter="getint"),
        max_failed_frames=_get(parser, "local_tracker", "max_failed_frames", local_tracker_defaults.max_failed_frames, getter="getint"),
        jump_reject_min_px=_get(parser, "local_tracker", "jump_reject_min_px", local_tracker_defaults.jump_reject_min_px, getter="getfloat"),
        jump_reject_factor=_get(parser, "local_tracker", "jump_reject_factor", local_tracker_defaults.jump_reject_factor, getter="getfloat"),
        panel_drop_enabled=_get(parser, "local_tracker", "panel_drop_enabled", local_tracker_defaults.panel_drop_enabled, getter="getboolean"),
        panel_drop_input_name=_get(parser, "local_tracker", "panel_drop_input_name", local_tracker_defaults.panel_drop_input_name).strip(),
    )

    manual_track_defaults = ManualTrackSettings()
    manual_track = ManualTrackSettings(
        default_box_width_px=max(
            4,
            _get(
                parser,
                "manual_track",
                "default_box_width_px",
                manual_track_defaults.default_box_width_px,
                getter="getint",
            ),
        ),
        default_box_height_px=max(
            4,
            _get(
                parser,
                "manual_track",
                "default_box_height_px",
                manual_track_defaults.default_box_height_px,
                getter="getint",
            ),
        ),
    )

    wcs_status_defaults = WcsStatusReceiveSettings()
    wcs_status_receive = WcsStatusReceiveSettings(
        enabled=_get(parser, "wcs_status_receive", "enabled", wcs_status_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "wcs_status_receive", "group_ip", wcs_status_defaults.group_ip),
        port=_get(parser, "wcs_status_receive", "port", wcs_status_defaults.port, getter="getint"),
        iface=_get(parser, "wcs_status_receive", "iface", wcs_status_defaults.iface).strip(),
        staleness_ms=_get(parser, "wcs_status_receive", "staleness_ms", wcs_status_defaults.staleness_ms, getter="getint"),
    )

    cce_status_defaults = CceStatusReceiveSettings()
    cce_status_receive = CceStatusReceiveSettings(
        enabled=_get(parser, "cce_status_receive", "enabled", cce_status_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "cce_status_receive", "group_ip", cce_status_defaults.group_ip),
        port=_get(parser, "cce_status_receive", "port", cce_status_defaults.port, getter="getint"),
        iface=_get(parser, "cce_status_receive", "iface", cce_status_defaults.iface).strip(),
        staleness_ms=_get(parser, "cce_status_receive", "staleness_ms", cce_status_defaults.staleness_ms, getter="getint"),
        bcu_request_flash_period_ms=max(
            1,
            _get(
                parser,
                "cce_status_receive",
                "bcu_request_flash_period_ms",
                cce_status_defaults.bcu_request_flash_period_ms,
                getter="getint",
            ),
        ),
    )

    ulm_defaults = UlmSettings()
    ulm = UlmSettings(
        first_left=_get(parser, "ULM", "First_Left", ulm_defaults.first_left, getter="getboolean"),
        first_right=_get(parser, "ULM", "First_Right", ulm_defaults.first_right, getter="getboolean"),
        second_left=_get(parser, "ULM", "Second_Left", ulm_defaults.second_left, getter="getboolean"),
        second_right=_get(parser, "ULM", "Second_Right", ulm_defaults.second_right, getter="getboolean"),
    )

    astropy_defaults = AstropySettings()
    astropy = AstropySettings(
        iers_auto_max_age_days=_parse_optional_float(
            _get(
                parser,
                "astropy",
                "iers_auto_max_age_days",
                astropy_defaults.iers_auto_max_age_days,
            ),
            astropy_defaults.iers_auto_max_age_days,
        ),
    )

    # ensure graticule_modes fallback is not empty
    if not window.graticule_modes:
        window = WindowSettings(
            frame_width=window.frame_width,
            frame_height=window.frame_height,
            fov_horizontal=window.fov_horizontal,
            fov_vertical=window.fov_vertical,
            branding_text=window.branding_text,
            branding_slogan=window.branding_slogan,
            highgui_mouse_bindings=window.highgui_mouse_bindings,
            show_tracker_telemetry=window.show_tracker_telemetry,
            show_imu_gps=window.show_imu_gps,
            artificial_horizon_enabled=window.artificial_horizon_enabled,
            star_field_enabled=window.star_field_enabled,
            adsb_overlay_enabled=window.adsb_overlay_enabled,
            adsb_cue_overlay_enabled=window.adsb_cue_overlay_enabled,
            hud_adaptive_text_contrast=window.hud_adaptive_text_contrast,
            hud_text_outline_enabled=window.hud_text_outline_enabled,
            graticule_modes=WindowSettings().graticule_modes,
            default_graticule_mode=window.default_graticule_mode,
            status_blink_hz=window.status_blink_hz,
            ui_poll_interval_sec=window.ui_poll_interval_sec,
        )

    return AppConfig(
        app=app,
        window=window,
        tracker=tracker,
        video=video,
        missile=missile,
        camera_telemetry=camera_telemetry,
        camera_geometry=camera_geometry,
        spot_light=spot_light,
        drive_telemetry=drive_telemetry,
        imu_telemetry=imu_telemetry,
        imu_hud=imu_hud,
        external_track=external_track,
        adsb=adsb,
        panel_io=panel_io,
        joystick_drop=joystick_drop,
        tracker_telemetry_publish=tracker_telemetry_publish,
        tracker_output=tracker_output,
        local_tracker=local_tracker,
        manual_track=manual_track,
        wcs_status_receive=wcs_status_receive,
        cce_status_receive=cce_status_receive,
        ulm=ulm,
        astropy=astropy,
    )
