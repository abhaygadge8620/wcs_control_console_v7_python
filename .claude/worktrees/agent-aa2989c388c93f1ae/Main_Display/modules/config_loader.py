from __future__ import annotations

import configparser
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple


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
class WindowSettings:
    frame_width: int = 1920
    frame_height: int = 1080
    fov_horizontal: float = 83.1
    fov_vertical: float = 53.0
    highgui_mouse_bindings: bool = True
    show_tracker_telemetry: bool = True
    show_imu_gps: bool = True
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


@dataclass(frozen=True)
class TrackerSettings:
    udp_ip: str = "0.0.0.0"
    udp_port: int = 5005
    invert_pan_axis: bool = False
    invert_tilt_axis: bool = True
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
    default_source: str = ""
    default_source_index: int = 0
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
class DriveTelemetrySettings:
    group_ip: str = "239.255.0.1"
    port: int = 50100


@dataclass(frozen=True)
class ImuTelemetrySettings:
    group_ip: str = "239.255.0.2"
    port: int = 50000


@dataclass(frozen=True)
class ExternalTrackSettings:
    enabled: bool = True
    group_ip: str = "239.255.2.5"
    port: int = 50105
    ttl: int = 1


@dataclass(frozen=True)
class TrackerTelemetryPublishSettings:
    enabled: bool = True
    group_ip: str = "239.255.2.6"
    port: int = 50106
    ttl: int = 1
    period_sec: float = 0.1


@dataclass(frozen=True)
class AppConfig:
    window: WindowSettings
    tracker: TrackerSettings
    video: VideoSettings
    missile: MissileSettings
    camera_telemetry: CameraTelemetrySettings
    camera_geometry: CameraGeometrySettings
    drive_telemetry: DriveTelemetrySettings
    imu_telemetry: ImuTelemetrySettings
    external_track: ExternalTrackSettings
    tracker_telemetry_publish: TrackerTelemetryPublishSettings


def load_app_config(path: Path = CONFIG_PATH) -> AppConfig:
    parser = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
    if path.exists():
        parser.read(path)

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
        highgui_mouse_bindings=_get(parser, "window", "highgui_mouse_bindings", window_defaults.highgui_mouse_bindings, getter="getboolean"),
        show_tracker_telemetry=_get(parser, "window", "show_tracker_telemetry", window_defaults.show_tracker_telemetry, getter="getboolean"),
        show_imu_gps=_get(parser, "window", "show_imu_gps", window_defaults.show_imu_gps, getter="getboolean"),
        graticule_modes=tuple(mode.strip() for mode in graticule_value.split(",") if mode.strip()),
        default_graticule_mode=_get(parser, "window", "default_graticule_mode", window_defaults.default_graticule_mode),
        status_blink_hz=_get(parser, "window", "status_blink_hz", window_defaults.status_blink_hz, getter="getfloat"),
    )

    tracker_defaults = TrackerSettings()
    tracker = TrackerSettings(
        udp_ip=_get(parser, "tracker", "udp_ip", tracker_defaults.udp_ip),
        udp_port=_get(parser, "tracker", "udp_port", tracker_defaults.udp_port, getter="getint"),
        invert_pan_axis=_get(parser, "tracker", "invert_pan_axis", tracker_defaults.invert_pan_axis, getter="getboolean"),
        invert_tilt_axis=_get(parser, "tracker", "invert_tilt_axis", tracker_defaults.invert_tilt_axis, getter="getboolean"),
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
    video = VideoSettings(
        retry_interval_sec=_get(parser, "video", "retry_interval_sec", video_defaults.retry_interval_sec, getter="getfloat"),
        open_timeout_sec=_get(parser, "video", "open_timeout_sec", video_defaults.open_timeout_sec, getter="getfloat"),
        frame_timeout_sec=_get(parser, "video", "frame_timeout_sec", video_defaults.frame_timeout_sec, getter="getfloat"),
        frozen_frame_timeout_sec=_get(parser, "video", "frozen_frame_timeout_sec", video_defaults.frozen_frame_timeout_sec, getter="getfloat"),
        default_source=default_source,
        default_source_index=default_source_index,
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

    drive_telemetry_defaults = DriveTelemetrySettings()
    drive_telemetry = DriveTelemetrySettings(
        group_ip=_get(parser, "drive_telemetry", "group_ip", drive_telemetry_defaults.group_ip),
        port=_get(parser, "drive_telemetry", "port", drive_telemetry_defaults.port, getter="getint"),
    )

    imu_telemetry_defaults = ImuTelemetrySettings()
    imu_telemetry = ImuTelemetrySettings(
        group_ip=_get(parser, "imu_telemetry", "group_ip", imu_telemetry_defaults.group_ip),
        port=_get(parser, "imu_telemetry", "port", imu_telemetry_defaults.port, getter="getint"),
    )

    external_track_defaults = ExternalTrackSettings()
    external_track = ExternalTrackSettings(
        enabled=_get(parser, "external_track", "enabled", external_track_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "external_track", "group_ip", external_track_defaults.group_ip),
        port=_get(parser, "external_track", "port", external_track_defaults.port, getter="getint"),
        ttl=_get(parser, "external_track", "ttl", external_track_defaults.ttl, getter="getint"),
    )

    tracker_telem_defaults = TrackerTelemetryPublishSettings()
    tracker_telemetry_publish = TrackerTelemetryPublishSettings(
        enabled=_get(parser, "tracker_telemetry_publish", "enabled", tracker_telem_defaults.enabled, getter="getboolean"),
        group_ip=_get(parser, "tracker_telemetry_publish", "group_ip", tracker_telem_defaults.group_ip),
        port=_get(parser, "tracker_telemetry_publish", "port", tracker_telem_defaults.port, getter="getint"),
        ttl=_get(parser, "tracker_telemetry_publish", "ttl", tracker_telem_defaults.ttl, getter="getint"),
        period_sec=_get(parser, "tracker_telemetry_publish", "period_sec", tracker_telem_defaults.period_sec, getter="getfloat"),
    )

    # ensure graticule_modes fallback is not empty
    if not window.graticule_modes:
        window = WindowSettings(
            frame_width=window.frame_width,
            frame_height=window.frame_height,
            fov_horizontal=window.fov_horizontal,
            fov_vertical=window.fov_vertical,
            highgui_mouse_bindings=window.highgui_mouse_bindings,
            show_tracker_telemetry=window.show_tracker_telemetry,
            show_imu_gps=window.show_imu_gps,
            graticule_modes=WindowSettings().graticule_modes,
            default_graticule_mode=window.default_graticule_mode,
            status_blink_hz=window.status_blink_hz,
        )

    return AppConfig(
        window=window,
        tracker=tracker,
        video=video,
        missile=missile,
        camera_telemetry=camera_telemetry,
        camera_geometry=camera_geometry,
        drive_telemetry=drive_telemetry,
        imu_telemetry=imu_telemetry,
        external_track=external_track,
        tracker_telemetry_publish=tracker_telemetry_publish,
    )
