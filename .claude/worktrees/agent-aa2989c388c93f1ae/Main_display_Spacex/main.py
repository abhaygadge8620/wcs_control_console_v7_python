import configparser
import os
import platform
import time
import numpy as np
import math
import queue
import threading
import sys
import traceback
from datetime import datetime, timedelta, timezone
from pathlib import Path

_CONFIG_PATH = Path(__file__).resolve().parent / "config.ini"
APP_VERSION = "0.1.18"


def _configure_opencv_ui_backend() -> None:
    if platform.system().lower() != "linux":
        return

    parser = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
    if _CONFIG_PATH.exists():
        parser.read(_CONFIG_PATH)

    backend = parser.get("window", "linux_opencv_ui_backend", fallback="auto").strip().upper()
    if not backend or backend == "AUTO":
        return

    if backend == "GTK":
        backend = "GTK3"

    if backend not in {"GTK3", "GTK2", "QT"}:
        print(f"[WARN] Unsupported linux_opencv_ui_backend={backend!r}; using OpenCV default backend selection.")
        return

    os.environ["OPENCV_UI_BACKEND"] = backend
    if backend.startswith("GTK"):
        os.environ.setdefault("OPENCV_UI_PRIORITY_LIST", "GTK3,GTK2,GTK")


_configure_opencv_ui_backend()

import cv2

from modules.context_menu import ContextMenuManager
from modules.video_manager import VideoManager
from modules.video_sources import (
    LocalVideoSourceScanner,
    default_source_prefers_internal,
    load_configured_sources,
    merge_local_sources,
    resolve_default_source_index,
)
from modules.window_manager import WindowManager
from modules.missile_manager import MissileManager
from modules.config_loader import load_app_config
from modules.external_track_sender import ExternalTrackCommandSender
from modules.multicast_telemetry import (
    CameraMulticastTelemetryReceiver,
    CceStatusMulticastReceiver,
    CceStatusSnapshot,
    DriveMulticastTelemetryReceiver,
    ImuMulticastReceiver,
    TrackerTelemetrySnapshot,
    WcsStatusMulticastReceiver,
)
from modules.panel_io import PanelIoController
from modules.panel_io import PanelSnapshot
from modules.joystick_drop_listener import JoystickDropListener
from modules.tracker_telemetry_publisher import TrackerTelemetryPublisher
from modules.tracker_motion_estimator import TrackerMotionEstimator
from modules.drive_motion_estimator import DriveMotionEstimator
from modules.target_velocity_estimator import TargetVelocityEstimator
from modules.local_tracker import AsyncLocalTrackerController, LocalTrackerSettings as RuntimeLocalTrackerSettings
from modules.adsb_tracker import ADSBTrackerModule
star_field_import_error = None
try:
    from modules import star_field
except Exception as exc:
    star_field = None
    star_field_import_error = str(exc)
    print(f"[STAR FIELD IMPORT ERROR] python={sys.executable}")
    print(traceback.format_exc())


GBUTTON1_ID = 82
GBUTTON1_LED_ID = 88
GBUTTON3_ID = 84
GBUTTON3_LED_ID = 90
SOURCE_NOTICE_SEC = 2.0
SDI_CANVAS_RESOLUTION = (2048, 1080)
KEY_F1_CODES = {7340032, 0x700000, 65470}
KEY_F3_CODES = {7471104, 0x720000, 65472}
KEY_MENU_CODES = {ord("m"), ord("M"), 121}

TRACK_CAMERA_NAMES = {
    1: "THERMAL",
    2: "LOW LIGHT",
    3: "DAY",
}

TRACK_MODE_NAMES = {
    0x01: "PERSON",
    0x02: "VEHICLE",
}

TRACK_TYPE_NAMES = {
    0x01: "CORRELATION",
    0x02: "EDGE",
    0x03: "CENTROID",
}

DETECTION_MODE_NAMES = {
    0x03: "DRONE",
    0x04: "AIRCRAFT",
    0x05: "NONE",
    0x06: "ALL",
    0x07: "BIRD",
    0x08: "FIGHTER JET",
}

ARTICLE_SLOT_LAYOUT = (
    ("M1.4", "first_tier", "left", "outer"),
    ("M1.2", "first_tier", "left", "inner"),
    ("M1.1", "first_tier", "right", "inner"),
    ("M1.3", "first_tier", "right", "outer"),
    ("M2.4", "second_tier", "left", "outer"),
    ("M2.2", "second_tier", "left", "inner"),
    ("M2.1", "second_tier", "right", "inner"),
    ("M2.3", "second_tier", "right", "outer"),
)

BCU_GROUP_LAYOUT = (
    ("TOP_LFT", "second_tier", "left"),
    ("TOP_RGHT", "second_tier", "right"),
    ("BTM_LFT", "first_tier", "left"),
    ("BTM_RGHT", "first_tier", "right"),
)

ARTICLE_SLOT_TO_OVERLAY_OFFSET_KEY = {
    "M1.4": "M2",
    "M1.2": "M2",
    "M1.1": "M1",
    "M1.3": "M1",
    "M2.4": "M4",
    "M2.2": "M4",
    "M2.1": "M3",
    "M2.3": "M3",
}

ULM_TIER_VISIBILITY_KEYS = (
    ("first_left", "First_Left"),
    ("first_right", "First_Right"),
    ("second_left", "Second_Left"),
    ("second_right", "Second_Right"),
)


def resolve_active_camera_key(source_label, source_path):
    label = str(source_label or "").upper()
    path = str(source_path or "").upper()
    combined = f"{label} {path}"
    if "THERMAL" in combined:
        return "thermal"
    if "LOW_LIGHT" in combined or "LOW LIGHT" in combined:
        return "low_light"
    # Legacy RTSP names still use day1/day2 in some deployments.
    if "DAY1" in combined or "DAY 1" in combined:
        return "low_light"
    if "DAY2" in combined or "DAY 2" in combined:
        return "day"
    return "unknown"


def resolve_effective_camera_key(source_label, source_path, tracker_track_cam_id, previous_camera_key):
    source_camera_key = resolve_active_camera_key(source_label, source_path)
    if source_camera_key != "unknown":
        return source_camera_key

    if is_sdi_source(source_label, source_path):
        tracker_camera_key = track_cam_id_to_camera_key(tracker_track_cam_id)
        if tracker_camera_key != "unknown":
            return tracker_camera_key

    if previous_camera_key and previous_camera_key != "unknown":
        return previous_camera_key

    return "unknown"


def get_active_camera_fov_deg(tracker_snapshot, camera_key):
    if camera_key == "thermal":
        return float(tracker_snapshot.thermal_fov_deg)
    if camera_key == "day":
        return float(tracker_snapshot.day_fov_deg)
    if camera_key == "low_light":
        return float(tracker_snapshot.low_light_fov_deg)
    return None


def _build_cce_article_statuses(cce_status: CceStatusSnapshot | None, *, fresh: bool) -> dict[str, str]:
    statuses = {label: "NONE" for label, *_ in ARTICLE_SLOT_LAYOUT}
    if not fresh or cce_status is None:
        return statuses

    for label, *_ in ARTICLE_SLOT_LAYOUT:
        station_state = str(cce_status.station_states.get(label.upper(), "NONE") or "NONE").upper()
        statuses[label] = station_state if station_state in {"NONE", "AVL", "ACTIVE", "MISFIRE"} else "NONE"

    selected_location = str(cce_status.selected_article_location or "NONE").upper()
    selected_status = str(cce_status.selected_article_status or "NONE").upper()
    if selected_location in statuses and selected_status in {"NONE", "AVL", "ACTIVE", "MISFIRE"}:
        statuses[selected_location] = selected_status
    return statuses


def _build_cce_bcu_statuses(cce_status: CceStatusSnapshot | None, *, fresh: bool) -> dict[str, str]:
    statuses = {group_label: "----" for group_label, *_ in BCU_GROUP_LAYOUT}
    if not fresh or cce_status is None:
        return statuses

    for group_label, tier_name, side_name in BCU_GROUP_LAYOUT:
        tier = getattr(cce_status, tier_name, None)
        count = -1 if tier is None else int(getattr(tier, f"{side_name}_bcu_count", -1))
        if count < 0:
            statuses[group_label] = "----"
        else:
            statuses[group_label] = str(count)
    return statuses


def _should_start_bcu_puncture_timer(
    previous_article_statuses: dict[str, str] | None,
    current_article_statuses: dict[str, str],
    *,
    previous_bcu_request: bool | None,
    current_bcu_request: bool,
) -> bool:
    if previous_article_statuses is None or previous_bcu_request is None:
        return False
    if not previous_bcu_request or current_bcu_request:
        return False

    for slot_label, current_status in current_article_statuses.items():
        previous_status = str(previous_article_statuses.get(slot_label, "NONE") or "NONE").upper()
        current_status_text = str(current_status or "NONE").upper()
        if previous_status == "AVL" and current_status_text == "ACTIVE":
            return True
    return False


def _articles_activated_from_avl(
    previous_article_statuses: dict[str, str] | None,
    current_article_statuses: dict[str, str],
) -> tuple[str, ...]:
    if previous_article_statuses is None:
        return ()

    activated_articles: list[str] = []
    for slot_label, current_status in current_article_statuses.items():
        previous_status = str(previous_article_statuses.get(slot_label, "NONE") or "NONE").upper()
        current_status_text = str(current_status or "NONE").upper()
        if previous_status == "AVL" and current_status_text == "ACTIVE":
            activated_articles.append(str(slot_label).upper())
    return tuple(activated_articles)


def get_selected_article_reticle_offset_mm(spot_light_cfg, selected_article_label: str):
    article_label = str(selected_article_label or "").strip().upper()
    offset_key = ARTICLE_SLOT_TO_OVERLAY_OFFSET_KEY.get(article_label)
    if not offset_key:
        return None
    spotlight_offsets_mm = get_spotlight_offsets_mm(spot_light_cfg)
    return spotlight_offsets_mm.get(offset_key)


def format_tracker_mode(track_mode):
    try:
        mode_value = int(track_mode)
    except (TypeError, ValueError):
        return "OFF"
    if mode_value != 0:
        return "TRACKING"
    return "OFF"


def format_tracker_type(track_type):
    try:
        type_value = int(track_type)
    except (TypeError, ValueError):
        return "NA"
    return TRACK_TYPE_NAMES.get(type_value, "NA")


def format_detection_mode(detection_mode):
    try:
        detection_value = int(detection_mode)
    except (TypeError, ValueError):
        return "NA"
    return DETECTION_MODE_NAMES.get(detection_value, "NA")


def get_display_fov_deg(tracker_snapshot, camera_key, window_manager):
    active_fov = get_active_camera_fov_deg(tracker_snapshot, camera_key)
    if active_fov is not None and float(active_fov) > 0.0:
        return float(active_fov)

    try:
        window_fov = float(getattr(window_manager, "FOV_H", 0.0) or 0.0)
    except Exception:
        window_fov = 0.0
    if window_fov > 0.0:
        return window_fov

    return 1.0


def _first_numeric(mapping, *keys, default=0.0):
    if not isinstance(mapping, dict):
        return float(default)
    for key in keys:
        value = mapping.get(key)
        if value is None or isinstance(value, bool):
            continue
        try:
            return float(value)
        except Exception:
            continue
    return float(default)


def _resolve_mapping_path(mapping, path):
    if not isinstance(mapping, dict):
        return None
    current = mapping
    for token in str(path or "").split("."):
        token = token.strip()
        if not token:
            return None
        if isinstance(current, dict):
            if token in current:
                current = current[token]
                continue
            lowered = token.lower()
            matched_key = next((key for key in current.keys() if str(key).lower() == lowered), None)
            if matched_key is None:
                return None
            current = current[matched_key]
            continue
        if isinstance(current, (list, tuple)):
            try:
                index = int(token)
            except Exception:
                return None
            if index < 0 or index >= len(current):
                return None
            current = current[index]
            continue
        return None
    return current


def _first_numeric_path(mapping, *paths, default=0.0):
    for path in paths:
        value = _resolve_mapping_path(mapping, path)
        if value is None or isinstance(value, bool):
            continue
        try:
            return float(value)
        except Exception:
            continue
    return float(default)


def _format_imu_hud_value(value, value_format: str) -> str:
    fmt = str(value_format or "text").strip().lower()
    if value is None:
        return "--"
    if fmt == "text":
        text = str(value).strip()
        return text or "--"
    try:
        number = float(value)
    except Exception:
        text = str(value).strip()
        return text or "--"
    if fmt == "signed_deg":
        return f"{number:+05.1f}" + "\N{DEGREE SIGN}"
    if fmt == "unsigned_deg":
        return f"{number:05.1f}" + "\N{DEGREE SIGN}"
    if fmt == "float1":
        return f"{number:04.1f}"
    if fmt == "float2":
        return f"{number:05.2f}"
    if fmt == "knots":
        return f"{number:04.1f} kn"
    if fmt == "int":
        return f"{int(round(number))}"
    if fmt == "lat":
        return f"{number:+08.4f}"
    if fmt == "lon":
        return f"{number:+09.4f}"
    return f"{number:.2f}"


def _build_imu_hud_section(snapshot: dict, section_cfg) -> dict:
    rows = []
    for row_cfg in section_cfg.rows:
        value = _resolve_mapping_path(snapshot, row_cfg.value_path)
        rows.append(
            {
                "label": str(row_cfg.label or "VALUE").upper(),
                "value": _format_imu_hud_value(value, row_cfg.value_format),
            }
        )
    return {
        "title": str(section_cfg.title or "IMU").upper(),
        "rows": rows,
    }


def _wrap_angle_delta_deg(value: float, target: float) -> float:
    return ((float(value) - float(target) + 180.0) % 360.0) - 180.0


def _horizontal_to_vertical_fov_deg(horizontal_fov_deg: float, source_resolution: tuple[int, int]) -> float:
    src_w = max(1.0, float(source_resolution[0]))
    src_h = max(1.0, float(source_resolution[1]))
    half_h_rad = math.radians(float(horizontal_fov_deg)) * 0.5
    return math.degrees(2.0 * math.atan(math.tan(half_h_rad) * (src_h / src_w)))


def _project_adsb_target_to_frame(
    *,
    target_bearing_deg: float,
    target_tilt_deg: float,
    heading_deg: float,
    pitch_deg: float,
    pan_deg: float,
    tilt_deg: float,
    mount_yaw_deg: float,
    mount_pitch_deg: float,
    horizontal_fov_deg: float,
    vertical_fov_deg: float,
    source_resolution: tuple[int, int],
) -> tuple[float, float, float, float]:
    cam_az_deg = (float(heading_deg) + float(mount_yaw_deg) + float(pan_deg)) % 360.0
    cam_alt_deg = float(pitch_deg) + float(mount_pitch_deg) - float(tilt_deg)
    rel_az_deg = _wrap_angle_delta_deg(float(target_bearing_deg), cam_az_deg)
    rel_alt_deg = float(target_tilt_deg) - cam_alt_deg
    src_w = max(1.0, float(source_resolution[0]))
    src_h = max(1.0, float(source_resolution[1]))
    half_w = src_w * 0.5
    half_h = src_h * 0.5
    x = half_w + half_w * (
        math.tan(math.radians(rel_az_deg)) / max(1e-6, math.tan(math.radians(horizontal_fov_deg) * 0.5))
    )
    y = half_h - half_h * (
        math.tan(math.radians(rel_alt_deg)) / max(1e-6, math.tan(math.radians(vertical_fov_deg) * 0.5))
    )
    return x, y, rel_az_deg, rel_alt_deg


def _build_adsb_cues(
    *,
    adsb_snapshot: dict,
    source_resolution: tuple[int, int],
    heading_deg: float,
    pitch_deg: float,
    pan_deg: float,
    tilt_deg: float,
    mount_yaw_deg: float,
    mount_pitch_deg: float,
    horizontal_fov_deg: float,
    guard_margin_deg: float,
    box_width_px: int,
    box_height_px: int,
) -> list[dict]:
    if not isinstance(adsb_snapshot, dict):
        return []
    vertical_fov_deg = _horizontal_to_vertical_fov_deg(horizontal_fov_deg, source_resolution)
    half_h = float(horizontal_fov_deg) * 0.5
    half_v = float(vertical_fov_deg) * 0.5
    guard = max(0.0, float(guard_margin_deg))
    src_w = max(1.0, float(source_resolution[0]))
    src_h = max(1.0, float(source_resolution[1]))
    cues: list[dict] = []
    for row in adsb_snapshot.get("aircraft", []):
        bearing_deg = row.get("bearing_deg")
        target_tilt_deg = row.get("tilt_deg")
        if bearing_deg is None or target_tilt_deg is None:
            continue
        point_x, point_y, rel_az_deg, rel_alt_deg = _project_adsb_target_to_frame(
            target_bearing_deg=float(bearing_deg),
            target_tilt_deg=float(target_tilt_deg),
            heading_deg=float(heading_deg),
            pitch_deg=float(pitch_deg),
            pan_deg=float(pan_deg),
            tilt_deg=float(tilt_deg),
            mount_yaw_deg=float(mount_yaw_deg),
            mount_pitch_deg=float(mount_pitch_deg),
            horizontal_fov_deg=float(horizontal_fov_deg),
            vertical_fov_deg=float(vertical_fov_deg),
            source_resolution=source_resolution,
        )
        if abs(rel_az_deg) > (half_h + guard) or abs(rel_alt_deg) > (half_v + guard):
            continue
        cues.append(
            {
                "remote_x": min(max(point_x, 0.0), src_w - 1.0),
                "remote_y": min(max(point_y, 0.0), src_h - 1.0),
                "squawk": row.get("squawk"),
                "callsign": row.get("callsign"),
                "range_km": row.get("range_km"),
                "box_width_px": int(box_width_px),
                "box_height_px": int(box_height_px),
            }
        )
    return cues


def _wcs_link_state_ok(links: dict, link_name: str) -> bool | None:
    if not isinstance(links, dict):
        return None
    link = links.get(link_name)
    if isinstance(link, dict):
        state = str(link.get("state") or link.get("status") or "").upper().strip()
    elif link is None:
        return None
    else:
        state = str(link).upper().strip()
    if not state:
        return None
    if state in {"OK", "GOOD", "CONNECTED", "ONLINE", "UP", "TRUE", "1"}:
        return True
    if state in {"STALE", "LOST", "DISABLED", "UNKNOWN", "DOWN", "FALSE", "0"}:
        return False
    return None


def _tracking_status_from_wcs(tracker_mode: str, axes: dict, *, estop_active: bool, motion_permitted: bool) -> str:
    mode = str(tracker_mode or "").upper().strip()
    if mode in {"OFF", "WAITING", "TRACKING", "HOLDING", "LOST_TRACK", "INVALID", "DISABLED"}:
        return mode
    if estop_active or not motion_permitted:
        return "NA"
    return "NA"


def _resolved_tracking_status_from_wcs(wcs_status) -> str:
    if wcs_status is None:
        return "NA"

    explicit_status = str(getattr(wcs_status, "control_tracking_status", "") or "").upper().strip()
    if explicit_status in {"LOCKED", "ALIGNING", "TRACKING", "HOLDING", "WAITING", "LOST_TRACK", "OFF", "DISABLED", "INVALID", "NA"}:
        return _tracking_status_from_wcs(
            explicit_status,
            getattr(wcs_status, "axes", {}) or {},
            estop_active=bool(getattr(wcs_status, "control_estop_active", False)),
            motion_permitted=bool(getattr(wcs_status, "control_motion_permitted", False)),
        )

    return _tracking_status_from_wcs(
        getattr(wcs_status, "control_tracker_mode", "OFF"),
        getattr(wcs_status, "axes", {}) or {},
        estop_active=bool(getattr(wcs_status, "control_estop_active", False)),
        motion_permitted=bool(getattr(wcs_status, "control_motion_permitted", False)),
    )


def _wcs_status_link_ok(wcs_status, *, fresh: bool) -> bool:
    return bool(fresh and wcs_status is not None)


def _wcs_drive_tracking_active(wcs_status, *, fresh: bool) -> bool:
    if not fresh or wcs_status is None:
        return False
    tracker_mode = str(getattr(wcs_status, "control_tracker_mode", "") or "").upper().strip()
    slew_source = str(getattr(wcs_status, "control_slew_source", "") or "").upper().strip()
    motion_permitted = bool(getattr(wcs_status, "control_motion_permitted", False))
    estop_active = bool(getattr(wcs_status, "control_estop_active", False))
    return (
        tracker_mode == "TRACKING"
        and slew_source == "TRACKER"
        and motion_permitted
        and not estop_active
    )


def _panel_input_active(panel_snapshot: PanelSnapshot, name: str) -> bool:
    state = panel_snapshot.inputs_by_name.get(str(name).upper().strip())
    if state is None:
        return False
    try:
        return int(state.value) != 0
    except Exception:
        return False


def _panel_skr_tgt_spd(panel_snapshot: PanelSnapshot) -> str:
    if _panel_input_active(panel_snapshot, "TARGET_SPEED_FAST"):
        return "FAST"
    if _panel_input_active(panel_snapshot, "TARGET_SPEED_SLOW"):
        return "SLOW"
    return "OFF"


def _panel_skr_chase(panel_snapshot: PanelSnapshot) -> str:
    if _panel_input_active(panel_snapshot, "CHASE_HEAD"):
        return "HEAD"
    if _panel_input_active(panel_snapshot, "CHASE_TAIL"):
        return "TAIL"
    return "OFF"


def _panel_skr_heat_fil(panel_snapshot: PanelSnapshot) -> str:
    return "ON" if _panel_input_active(panel_snapshot, "HEAT_FILTER_ON") else "OFF"


def _panel_engagement_status(panel_snapshot: PanelSnapshot) -> str:
    return "CMBT" if _panel_input_active(panel_snapshot, "COMBAT") else "STBY"


def _engagement_status_from_cce(
    cce_status: CceStatusSnapshot | None,
    *,
    fresh: bool,
) -> tuple[str, bool]:
    if not fresh or cce_status is None:
        return "STBY", False

    requested_mode = str(getattr(cce_status, "fcs_requested_mode", "UNKNOWN") or "UNKNOWN").upper().strip()
    confirmed_mode = str(getattr(cce_status, "fcs_confirmed_mode", "UNKNOWN") or "UNKNOWN").upper().strip()

    if requested_mode == "COMBAT" and confirmed_mode != "COMBAT":
        return "CMBT", True
    if confirmed_mode == "COMBAT":
        return "CMBT", False
    return "STBY", False


def _panel_launch_status(panel_snapshot: PanelSnapshot) -> str:
    return "ARMD" if _panel_input_active(panel_snapshot, "LAUNCH_KEY_EN") else "SAFE"


def track_cam_id_to_camera_key(track_cam_id):
    if int(track_cam_id) == 1:
        return "thermal"
    if int(track_cam_id) == 2:
        return "low_light"
    if int(track_cam_id) == 3:
        return "day"
    return "unknown"


def camera_key_to_track_cam_id(camera_key):
    if camera_key == "thermal":
        return 1
    if camera_key == "low_light":
        return 2
    if camera_key == "day":
        return 3
    return 0


def resolve_manual_track_cam_id(camera_key):
    cam_id = camera_key_to_track_cam_id(camera_key)
    if cam_id != 0:
        return cam_id
    return 3


def get_reticle_center_for_camera(tracker_snapshot, camera_key):
    if camera_key == "thermal":
        return tracker_snapshot.thermal_ret_x, tracker_snapshot.thermal_ret_y
    if camera_key == "low_light":
        return tracker_snapshot.low_light_ret_x, tracker_snapshot.low_light_ret_y
    if camera_key == "day":
        return tracker_snapshot.day_ret_x, tracker_snapshot.day_ret_y
    return 0, 0


def is_sdi_source(source_label, source_path):
    source_target = source_path[0] if isinstance(source_path, (tuple, list)) and source_path else source_path
    label = str(source_label or "").strip().upper()
    if label == "SDI" or label.startswith("SDI:"):
        return True
    if isinstance(source_target, str) and source_target.startswith("/dev/video"):
        return True
    return False


def camera_key_to_display_name(camera_key):
    if camera_key == "thermal":
        return "THERMAL"
    if camera_key == "low_light":
        return "LOW LIGHT"
    if camera_key == "day":
        return "DAY"
    return "UNKNOWN"


def resolve_coordinate_camera_key(source_label, source_path, tracker_snapshot, preferred_camera_key):
    source_camera_key = resolve_active_camera_key(source_label, source_path)
    if source_camera_key != "unknown":
        return source_camera_key

    if is_sdi_source(source_label, source_path):
        tracker_camera_key = "unknown"
        if tracker_snapshot is not None:
            tracker_camera_key = track_cam_id_to_camera_key(getattr(tracker_snapshot, "track_cam_id", 0))
        if tracker_camera_key != "unknown":
            return tracker_camera_key

    if preferred_camera_key and preferred_camera_key != "unknown":
        return preferred_camera_key

    return "unknown"


def resolve_tracker_camera_key_for_source(source_label, source_path, tracker_track_cam_id, fallback_camera_key):
    source_camera_key = resolve_active_camera_key(source_label, source_path)
    if not is_sdi_source(source_label, source_path):
        if source_camera_key != "unknown":
            return source_camera_key
        if fallback_camera_key and fallback_camera_key != "unknown":
            return fallback_camera_key
        return "unknown"

    tracker_camera_key = track_cam_id_to_camera_key(tracker_track_cam_id)
    if tracker_camera_key != "unknown":
        return tracker_camera_key
    if source_camera_key != "unknown":
        return source_camera_key
    if fallback_camera_key and fallback_camera_key != "unknown":
        return fallback_camera_key
    return "unknown"


def _snap_nearby_dimension(value: int) -> int:
    numeric = max(1, int(value))
    for standard in (640, 720, 1080, 1280, 1920, 2048, 3840):
        if abs(numeric - standard) <= 2:
            return standard
    return numeric


def get_remote_resolution_from_reticle(reticle_x: int, reticle_y: int, fallback_resolution):
    fallback_w, fallback_h = fallback_resolution
    width = max(1, reticle_x * 2) if reticle_x > 0 else fallback_w
    height = max(1, reticle_y * 2) if reticle_y > 0 else fallback_h
    return _snap_nearby_dimension(width), _snap_nearby_dimension(height)


def get_coordinate_resolution(source_label, source_path, tracker_snapshot, preferred_camera_key, fallback_resolution):
    coordinate_camera_key = resolve_coordinate_camera_key(
        source_label,
        source_path,
        tracker_snapshot,
        preferred_camera_key,
    )
    reticle_x, reticle_y = get_reticle_center_for_camera(tracker_snapshot, coordinate_camera_key)
    return get_remote_resolution_from_reticle(reticle_x, reticle_y, fallback_resolution)


def get_display_source_resolution(source_label, source_path, fallback_resolution):
    if is_sdi_source(source_label, source_path):
        return SDI_CANVAS_RESOLUTION
    return fallback_resolution


def get_display_source_label(source_label, source_path, tracker_snapshot, preferred_camera_key):
    base_label = str(source_label or "DAY").strip().upper()
    if not is_sdi_source(source_label, source_path):
        return base_label

    coordinate_camera_key = resolve_coordinate_camera_key(
        source_label,
        source_path,
        tracker_snapshot,
        preferred_camera_key,
    )
    if coordinate_camera_key == "unknown":
        return "SDI"
    return f"SDI:{camera_key_to_display_name(coordinate_camera_key)}"


def get_camera_offset_mm(camera_geometry_cfg, camera_key):
    if camera_key == "day":
        return tuple(camera_geometry_cfg.day_offset_mm)
    if camera_key == "low_light":
        return tuple(camera_geometry_cfg.low_light_offset_mm)
    if camera_key == "thermal":
        return tuple(camera_geometry_cfg.thermal_offset_mm)
    return (0.0, 0.0)


def get_spotlight_offsets_mm(spot_light_cfg):
    return {
        "M1": tuple(spot_light_cfg.m1_offset_mm),
        "M2": tuple(spot_light_cfg.m2_offset_mm),
        "M3": tuple(spot_light_cfg.m3_offset_mm),
        "M4": tuple(spot_light_cfg.m4_offset_mm),
    }


def is_rtsp_source(source_path):
    source_target = source_path[0] if isinstance(source_path, (tuple, list)) and source_path else source_path
    return isinstance(source_target, str) and source_target.lower().startswith("rtsp://")


def open_video_source(source_path, source_label):
    source_target = source_path[0] if isinstance(source_path, (tuple, list)) and source_path else source_path
    is_v4l2 = isinstance(source_target, str) and source_target.startswith("/dev/video")
    return VideoManager(
        source_path,
        name=source_label,
        low_latency=is_rtsp_source(source_path),
        buffer_size=1,
        drain_grabs=0 if is_v4l2 else 4,
        threaded=True,
        grab_latest=True,
        open_timeout_sec=2.5,
        frame_timeout_sec=2.0,
    )


def make_source_key(source):
    return f"{source.label}|{source.target!r}"


_VIDEO_UNAVAILABLE_BACKGROUND = None
_VIDEO_UNAVAILABLE_BACKGROUND_READY = False


def _load_video_unavailable_background():
    global _VIDEO_UNAVAILABLE_BACKGROUND, _VIDEO_UNAVAILABLE_BACKGROUND_READY
    if _VIDEO_UNAVAILABLE_BACKGROUND_READY:
        return _VIDEO_UNAVAILABLE_BACKGROUND

    background_path = Path(__file__).resolve().parent / "modules" / "background.png"
    background = None
    try:
        loaded = cv2.imread(str(background_path), cv2.IMREAD_COLOR)
        if loaded is not None and loaded.size > 0:
            background = loaded
    except Exception:
        background = None

    _VIDEO_UNAVAILABLE_BACKGROUND = background
    _VIDEO_UNAVAILABLE_BACKGROUND_READY = True
    return _VIDEO_UNAVAILABLE_BACKGROUND


def build_video_unavailable_frame(width, height, title, detail_lines):
    frame = None
    try:
        background = _load_video_unavailable_background()
        if background is not None and background.size > 0:
            frame = np.zeros((max(1, int(height)), max(1, int(width)), 3), dtype=np.uint8)
            bg_h, bg_w = background.shape[:2]
            frame_h, frame_w = frame.shape[:2]
            scale = min(float(frame_w) / float(max(1, bg_w)), float(frame_h) / float(max(1, bg_h)))
            scaled_w = max(1, int(round(bg_w * scale)))
            scaled_h = max(1, int(round(bg_h * scale)))
            scaled = cv2.resize(background, (scaled_w, scaled_h), interpolation=cv2.INTER_LINEAR)
            dst_x1 = max(0, (frame_w - scaled_w) // 2)
            dst_y1 = max(0, (frame_h - scaled_h) // 2)
            dst_x2 = min(frame_w, dst_x1 + scaled_w)
            dst_y2 = min(frame_h, dst_y1 + scaled_h)
            frame[dst_y1:dst_y2, dst_x1:dst_x2] = scaled[: dst_y2 - dst_y1, : dst_x2 - dst_x1]
    except Exception:
        frame = None

    if frame is None:
        frame = np.zeros((max(1, int(height)), max(1, int(width)), 3), dtype=np.uint8)
        frame[:] = (18, 18, 24)

    return frame


def main():
    print(f"[INFO] Main Display version {APP_VERSION}")
    app_config = load_app_config()
    if star_field is not None:
        star_field.set_astropy_config(
            iers_auto_max_age_days=app_config.astropy.iers_auto_max_age_days,
        )
    window_cfg = app_config.window
    tracker_cfg = app_config.tracker
    video_cfg = app_config.video
    missile_cfg = app_config.missile
    camera_telem_cfg = app_config.camera_telemetry
    camera_geometry_cfg = app_config.camera_geometry
    spot_light_cfg = app_config.spot_light
    drive_telem_cfg = app_config.drive_telemetry
    imu_telem_cfg = app_config.imu_telemetry
    external_track_cfg = app_config.external_track
    adsb_cfg = app_config.adsb
    panel_cfg = app_config.panel_io
    joystick_drop_cfg = app_config.joystick_drop
    tracker_telem_pub_cfg = app_config.tracker_telemetry_publish
    tracker_output_cfg = app_config.tracker_output
    local_tracker_cfg = app_config.local_tracker
    manual_track_cfg = app_config.manual_track
    wcs_status_cfg = app_config.wcs_status_receive
    cce_status_cfg = app_config.cce_status_receive
    ulm_cfg = app_config.ulm

    configured_sources = load_configured_sources(video_cfg)
    available_sources = tuple(configured_sources)
    pending_internal_default = default_source_prefers_internal(video_cfg)
    internal_enumeration_deadline = time.time() + max(0.0, float(getattr(video_cfg, "internal_enumeration_wait_sec", 5.0)))
    if pending_internal_default:
        current_source_index = -1
        current_source_label = "Searching internal camera..."
        current_source_path = None
    else:
        current_source_index = resolve_default_source_index(available_sources, configured_sources, video_cfg)
        current_source = available_sources[current_source_index]
        current_source_label = current_source.label
        current_source_path = current_source.target
    local_source_scanner = (
        LocalVideoSourceScanner(
            preferred_index=int(video_cfg.internal_source_index),
            preferred_name=video_cfg.internal_source_name,
        )
        if pending_internal_default
        else None
    )
    if local_source_scanner is not None:
        local_source_scanner.start()
    video = None

    if video is not None:
        cam_width, cam_height = video.get_resolution()
    else:
        cam_width = int(window_cfg.frame_width)
        cam_height = int(window_cfg.frame_height)

    window = WindowManager(
        (cam_width, cam_height),
        "Scorpion Advanced - Crosshair",
        settings=window_cfg,
        tracker_output_settings=tracker_output_cfg,
    )
    mouse_bindings_enabled = bool(window_cfg.highgui_mouse_bindings)
    window.create_window()
    context_menu = ContextMenuManager(text_outline_enabled=app_config.window.hud_text_outline_enabled)

    telemetry = CameraMulticastTelemetryReceiver(
        group_addr=camera_telem_cfg.group_ip,
        port=camera_telem_cfg.port,
        staleness_ms=tracker_output_cfg.stale_after_ms,
    )
    telemetry.start()
    drive_telemetry = DriveMulticastTelemetryReceiver(
        group_addr=drive_telem_cfg.group_ip,
        port=drive_telem_cfg.port,
        axis_tilt=1,
        axis_pan=2,
    )
    drive_telemetry.start()
    imu_telemetry = ImuMulticastReceiver(
        group_addr=imu_telem_cfg.group_ip,
        port=imu_telem_cfg.port,
        iface=imu_telem_cfg.iface,
    )
    imu_telemetry.start()
    wcs_status_receiver = WcsStatusMulticastReceiver(
        group_addr=wcs_status_cfg.group_ip,
        port=wcs_status_cfg.port,
        iface=wcs_status_cfg.iface,
        staleness_ms=wcs_status_cfg.staleness_ms,
    )
    if wcs_status_cfg.enabled:
        wcs_status_receiver.start()
    cce_status_receiver = CceStatusMulticastReceiver(
        group_addr=cce_status_cfg.group_ip,
        port=cce_status_cfg.port,
        iface=cce_status_cfg.iface,
        staleness_ms=cce_status_cfg.staleness_ms,
    )
    if cce_status_cfg.enabled:
        cce_status_receiver.start()
    external_track = ExternalTrackCommandSender(
        group_ip=external_track_cfg.group_ip,
        port=external_track_cfg.port,
        ttl=external_track_cfg.ttl,
        enabled=external_track_cfg.enabled,
    )
    tracker_telemetry_publisher = TrackerTelemetryPublisher(
        group_ip=tracker_telem_pub_cfg.group_ip,
        port=tracker_telem_pub_cfg.port,
        ttl=tracker_telem_pub_cfg.ttl,
        iface=tracker_telem_pub_cfg.iface,
        loopback=tracker_telem_pub_cfg.loopback,
        enabled=tracker_telem_pub_cfg.enabled,
        publish_mode=str(getattr(tracker_output_cfg, "publish_mode", "free_run") or "free_run"),
        publish_cadence_hz=float(getattr(tracker_output_cfg, "publish_cadence_hz", 50.0) or 50.0),
    )
    adsb_tracker = None
    if bool(adsb_cfg.enabled):
        adsb_tracker = ADSBTrackerModule(
            udp_host=adsb_cfg.udp_host,
            udp_port=adsb_cfg.udp_port,
            max_track_age_sec=adsb_cfg.max_track_age_sec,
            max_radius_km=adsb_cfg.max_radius_km,
        )
        adsb_tracker.set_geometry_mode(adsb_cfg.geometry_mode)
        adsb_tracker.configure_display_smoothing(
            smoothing_sec=adsb_cfg.display_smoothing_sec,
            prediction_hold_sec=adsb_cfg.display_prediction_hold_sec,
            drop_after_sec=adsb_cfg.display_drop_after_sec,
        )
        adsb_tracker.configure_altitude_shim(
            enabled=adsb_cfg.altitude_shim_enabled,
            qnh_hpa=adsb_cfg.qnh_hpa,
            baro_bias_ft=adsb_cfg.baro_bias_ft,
            geoid_sep_m=adsb_cfg.geoid_sep_m,
            clamp_ft=(adsb_cfg.clamp_ft_min, adsb_cfg.clamp_ft_max),
        )
        adsb_tracker.configure_ppi(
            enabled=True,
            north_up=adsb_cfg.ppi_north_up,
            center=(
                (adsb_cfg.ppi_center_x, adsb_cfg.ppi_center_y)
                if adsb_cfg.ppi_center_x >= 0 and adsb_cfg.ppi_center_y >= 0
                else None
            ),
            radius_km=adsb_cfg.ppi_radius_km,
            pixels_per_km=adsb_cfg.ppi_pixels_per_km if adsb_cfg.ppi_pixels_per_km > 0.0 else None,
            diameter_px=adsb_cfg.ppi_diameter_px if adsb_cfg.ppi_diameter_px > 0 else None,
            opacity=adsb_cfg.ppi_opacity,
            ring_count=adsb_cfg.ppi_ring_count,
            show_labels=adsb_cfg.ppi_show_labels,
        )
        adsb_tracker.start()
    local_tracker = AsyncLocalTrackerController(
        RuntimeLocalTrackerSettings(
            enabled=bool(local_tracker_cfg.enabled),
            algorithm=str(local_tracker_cfg.algorithm or "csrt"),
            processing_scale=float(local_tracker_cfg.processing_scale),
            update_interval_frames=int(local_tracker_cfg.update_interval_frames),
            trail_persistence_sec=float(local_tracker_cfg.trail_persistence_sec),
            trail_max_points=int(local_tracker_cfg.trail_max_points),
            max_failed_frames=int(local_tracker_cfg.max_failed_frames),
            jump_reject_min_px=float(local_tracker_cfg.jump_reject_min_px),
            jump_reject_factor=float(local_tracker_cfg.jump_reject_factor),
        )
    )
    tracker_estimator = TrackerMotionEstimator()
    drive_estimator = DriveMotionEstimator()
    target_velocity_estimator = TargetVelocityEstimator()
    panel_io = PanelIoController(
        group_addr=panel_cfg.group_ip,
        port=panel_cfg.port,
        iface=panel_cfg.iface,
        staleness_ms=panel_cfg.staleness_ms,
    )
    panel_io.start()
    joystick_drop = JoystickDropListener(
        enabled=bool(joystick_drop_cfg.enabled),
        group_addr=joystick_drop_cfg.group_ip,
        port=joystick_drop_cfg.port,
        iface=joystick_drop_cfg.iface,
        staleness_ms=joystick_drop_cfg.staleness_ms,
    )
    joystick_drop.start()

    missile_manager = MissileManager(settings=missile_cfg)
    missile_manager.missile_states = [0] * len(missile_manager.missile_states)
    missile_manager.led_active = 0
    missile_manager.led_running = False

    zero_datetime = datetime(1970, 1, 1, tzinfo=timezone.utc)
    ist_tz = timezone(timedelta(hours=5, minutes=30), name="IST")
    cached_hud_clock_second = None
    cached_hud_date = datetime.now(ist_tz).strftime("%d-%m-%Y")
    cached_hud_time = datetime.now(ist_tz).strftime("%H:%M:%S IST")
    cached_hud_fps_text = "59.94"
    fps = 0.0
    last_hud_fps_update = 0.0
    last_gbutton1_pressed = False
    last_gbutton3_pressed = False
    video_failure_reported = False
    source_notice_text = current_source_label
    source_notice_until = time.time() + SOURCE_NOTICE_SEC
    grid_notice_text = ""
    grid_notice_until = 0.0
    overlay_notice_text = ""
    overlay_notice_until = 0.0
    video_open_attempts = {}
    retired_open_attempts = []
    source_retry_after = {}
    should_quit = False
    ui_poll_interval_sec = 0.10
    panel_poll_interval_sec = 0.10
    joystick_poll_interval_sec = 0.10
    geometry_refresh_interval_sec = 1.00
    cached_panel_snapshot = PanelSnapshot(connected=False, description="", last_rx_time_ms=None)
    cached_joystick_drop_snapshot = joystick_drop.snapshot()
    cached_key = -1
    last_ui_poll_time = 0.0
    last_panel_poll_time = 0.0
    last_joystick_poll_time = 0.0
    last_geometry_refresh_time = 0.0
    last_panel_drop_pressed = False
    last_joystick_drop_pressed = False
    active_camera_key = resolve_active_camera_key(current_source_label, current_source_path)
    source_frame_resolution = (cam_width, cam_height)
    tracker_snapshot_for_actions = telemetry.get_tracker_snapshot()
    tracker_source_frame_for_actions = None
    manual_track_selection = {
        "armed": False,
        "selecting": False,
        "start": None,
        "current": None,
        "mode": None,
    }
    local_tracker_notice_reason = ""
    last_local_tracker_active = False

    def _configured_sdi_reference_resolution():
        ref_w = int(video_cfg.v4l2_width) if int(video_cfg.v4l2_width) > 0 else int(SDI_CANVAS_RESOLUTION[0])
        ref_h = int(video_cfg.v4l2_height) if int(video_cfg.v4l2_height) > 0 else int(SDI_CANVAS_RESOLUTION[1])
        return ref_w, ref_h

    def open_video_source_with_config(source_path, source_label):
        is_rtsp = is_rtsp_source(source_path)
        source_target = source_path[0] if isinstance(source_path, (tuple, list)) and source_path else source_path
        is_v4l2 = isinstance(source_target, str) and source_target.startswith("/dev/video")
        requested_width = int(video_cfg.v4l2_width) if is_v4l2 else 0
        requested_height = int(video_cfg.v4l2_height) if is_v4l2 else 0
        if is_v4l2 and is_sdi_source(source_label, source_path) and requested_width <= 0 and requested_height <= 0:
            requested_width, requested_height = _configured_sdi_reference_resolution()
        return VideoManager(
            source_path,
            name=source_label,
            low_latency=is_rtsp,
            buffer_size=1,
            drain_grabs=0 if is_v4l2 else 4,
            threaded=True,
            grab_latest=True,
            open_timeout_sec=float(video_cfg.open_timeout_sec),
            frame_timeout_sec=float(video_cfg.frame_timeout_sec),
            frozen_frame_timeout_sec=float(video_cfg.frozen_frame_timeout_sec) if is_v4l2 else 0.0,
            requested_width=requested_width,
            requested_height=requested_height,
            requested_fourcc=video_cfg.v4l2_fourcc if is_v4l2 else "",
        )

    def set_transient_notice(message, duration=SOURCE_NOTICE_SEC):
        nonlocal source_notice_text, source_notice_until
        source_notice_text = message
        source_notice_until = time.time() + float(duration)

    def set_grid_notice(mode_name, duration=SOURCE_NOTICE_SEC):
        nonlocal grid_notice_text, grid_notice_until
        grid_notice_text = f"Grid Selected: {mode_name}"
        grid_notice_until = time.time() + float(duration)

    def set_persistent_notice(message):
        nonlocal source_notice_text, source_notice_until
        source_notice_text = message
        source_notice_until = float("inf")

    def set_overlay_notice(message, duration=SOURCE_NOTICE_SEC):
        nonlocal overlay_notice_text, overlay_notice_until
        overlay_notice_text = str(message)
        overlay_notice_until = time.time() + float(duration)

    def clear_persistent_notice():
        nonlocal source_notice_until
        if source_notice_until == float("inf"):
            source_notice_until = 0.0

    def source_busy(source_index):
        if int(source_index) in video_open_attempts:
            return True
        busy_window_sec = max(1.0, float(video_cfg.open_timeout_sec) * 1.25)
        for attempt in retired_open_attempts:
            if int(attempt["source_index"]) != int(source_index):
                continue
            attempt_age = time.time() - float(attempt["started_at"])
            if attempt["thread"].is_alive() and attempt_age < busy_window_sec:
                return True
        return False

    def cleanup_retired_attempts():
        still_running = []
        cleanup_window_sec = max(5.0, float(video_cfg.open_timeout_sec) * max(4, len(available_sources)))
        for attempt in retired_open_attempts:
            result = None
            try:
                result = attempt["queue"].get_nowait()
            except queue.Empty:
                result = None
            if result is not None:
                status, payload = result
                if status == "ok" and payload is not None:
                    try:
                        payload.release()
                    except Exception:
                        pass
            attempt_age = time.time() - float(attempt["started_at"])
            if attempt["thread"].is_alive() and attempt_age < cleanup_window_sec:
                still_running.append(attempt)
        retired_open_attempts[:] = still_running

    def launch_video_open_attempt(source_index):
        if source_index < 0 or source_index >= len(available_sources):
            return False
        if source_busy(source_index):
            return False
        retry_after = float(source_retry_after.get(int(source_index), 0.0))
        if retry_after > time.time():
            return False

        source = available_sources[source_index]
        if source.target is None:
            return False

        result_queue = queue.Queue(maxsize=1)
        cancel_event = threading.Event()

        def worker():
            video_manager = None
            try:
                video_manager = open_video_source_with_config(source.target, source.label)
                if cancel_event.is_set():
                    if video_manager is not None:
                        video_manager.release()
                    result_queue.put_nowait(("cancelled", None))
                    return
                result_queue.put_nowait(("ok", video_manager))
            except Exception as exc:
                if video_manager is not None:
                    try:
                        video_manager.release()
                    except Exception:
                        pass
                result_queue.put_nowait(("err", str(exc)))

        attempt = {
            "source_index": int(source_index),
            "label": source.label,
            "path": source.target,
            "started_at": time.time(),
            "queue": result_queue,
            "cancel_event": cancel_event,
        }
        attempt["thread"] = threading.Thread(target=worker, daemon=True)
        video_open_attempts[int(source_index)] = attempt
        attempt["thread"].start()
        return True

    def launch_open_attempts(preferred_index=None, include_fallbacks=True):
        launched_any = False
        candidate_indexes = []
        if preferred_index is not None:
            candidate_indexes.append(int(preferred_index))
        if include_fallbacks:
            candidate_indexes.extend(index for index in range(len(available_sources)) if index != preferred_index)
        for source_index in candidate_indexes:
            launched_any = launch_video_open_attempt(source_index) or launched_any
        return launched_any

    def pick_next_ready_source_index(exclude_index=None):
        if not available_sources:
            return None
        start_index = current_source_index if current_source_index >= 0 else 0
        for offset in range(len(available_sources)):
            candidate_index = (start_index + offset) % len(available_sources)
            if exclude_index is not None and candidate_index == exclude_index:
                continue
            if available_sources[candidate_index].target is None:
                continue
            if source_busy(candidate_index):
                continue
            retry_after = float(source_retry_after.get(int(candidate_index), 0.0))
            if retry_after > time.time():
                continue
            return candidate_index
        return None

    def retire_open_attempt(source_index):
        attempt = video_open_attempts.pop(int(source_index), None)
        if attempt is None:
            return
        attempt["cancel_event"].set()
        retired_open_attempts.append(attempt)

    def retire_other_open_attempts(keep_source_index):
        for source_index in tuple(video_open_attempts.keys()):
            if int(source_index) == int(keep_source_index):
                continue
            retire_open_attempt(source_index)

    def mark_source_retry_backoff(source_index):
        source_retry_after[int(source_index)] = time.time() + max(0.1, float(video_cfg.retry_interval_sec))

    def move_to_source(source_index):
        nonlocal current_source_index, current_source, current_source_label, current_source_path, active_camera_key, video
        nonlocal video_failure_reported

        if source_index < 0 or source_index >= len(available_sources):
            return False

        current_source_index = source_index
        current_source = available_sources[current_source_index]
        current_source_label = current_source.label
        current_source_path = current_source.target
        source_camera_key = resolve_active_camera_key(current_source_label, current_source_path)
        if source_camera_key != "unknown":
            active_camera_key = source_camera_key
        video_failure_reported = False
        tracker_estimator.reset()
        _stop_local_tracker(reason="Video source changed")
        window.mark_tracker_measurement_lost(reason="camera_switch", camera_key=active_camera_key)
        window.set_active_camera_fov(None)
        _clear_manual_track_selection()
        if video is not None:
            video.release()
            video = None
        return True

    def handle_source_failure(reason_text):
        failed_label = current_source_label
        retire_other_open_attempts(-1)

        if is_sdi_source(current_source_label, current_source_path):
            source_retry_after.pop(int(current_source_index), None)
            set_persistent_notice(f"{failed_label} lost stream: {reason_text}. Reinitializing SDI capture")
            if launch_open_attempts(preferred_index=current_source_index, include_fallbacks=False):
                return

        mark_source_retry_backoff(current_source_index)

        if is_rtsp_source(current_source_path):
            set_persistent_notice(f"{failed_label} failed: {reason_text}. Retrying selected RTSP stream")
            return

        next_index = pick_next_ready_source_index(exclude_index=current_source_index)
        if next_index is not None:
            move_to_source(next_index)
            set_persistent_notice(f"{failed_label} failed: {reason_text}. Trying {current_source_label}")
            launch_open_attempts(preferred_index=next_index)
        else:
            set_persistent_notice(f"{failed_label} failed: {reason_text}. All sources failed, continuing rotation")

    def select_video_source(source_index):
        if source_index < 0 or source_index >= len(available_sources):
            return
        if source_index == current_source_index and (video is not None or source_busy(source_index)):
            return

        retire_other_open_attempts(-1)
        source_retry_after.pop(int(source_index), None)
        move_to_source(source_index)
        set_persistent_notice(f"Switching to {current_source_label} ({float(video_cfg.open_timeout_sec):.1f}s timeout)")
        launch_open_attempts(preferred_index=source_index, include_fallbacks=False)

    def select_next_video_source():
        if not available_sources:
            return

        start_index = current_source_index if current_source_index >= 0 else 0
        for offset in range(1, len(available_sources) + 1):
            candidate_index = (start_index + offset) % len(available_sources)
            if available_sources[candidate_index].target is None:
                continue
            select_video_source(candidate_index)
            return

    def select_grid_mode(mode_name):
        window.set_graticule_mode(mode_name)
        set_grid_notice(window.get_graticule_mode())

    def toggle_artificial_horizon_overlay():
        enabled = window.toggle_artificial_horizon()
        set_overlay_notice(f"ARTIFICIAL HORIZON {'ENABLED' if enabled else 'DISABLED'}")

    def toggle_star_field_overlay():
        enabled = window.toggle_star_field()
        if enabled and star_field is None:
            message = "STAR FIELD UNAVAILABLE"
            if star_field_import_error:
                message = f"STAR FIELD UNAVAILABLE: {star_field_import_error}"
            set_overlay_notice(message, duration=4.0)
            return
        set_overlay_notice(f"STAR FIELD {'ENABLED' if enabled else 'DISABLED'}")

    def toggle_adsb_overlay():
        enabled = window.toggle_adsb_overlay()
        if enabled and adsb_tracker is None:
            set_overlay_notice("ADSB OVERLAY UNAVAILABLE", duration=4.0)
            return
        set_overlay_notice(f"ADSB OVERLAY {'ENABLED' if enabled else 'DISABLED'}")

    def toggle_adsb_cue_overlay():
        enabled = window.toggle_adsb_cue_overlay()
        if enabled and adsb_tracker is None:
            set_overlay_notice("ADSB BOXES UNAVAILABLE", duration=4.0)
            return
        set_overlay_notice(f"ADSB BOXES {'ENABLED' if enabled else 'DISABLED'}")

    def toggle_spotlight_article_overlay(article_label: str):
        enabled = window.toggle_spotlight_article(article_label)
        set_overlay_notice(f"ARTICLE {str(article_label).upper()} {'ENABLED' if enabled else 'DISABLED'}")

    def request_quit():
        nonlocal should_quit
        should_quit = True

    def _clear_manual_track_selection():
        manual_track_selection["armed"] = False
        manual_track_selection["selecting"] = False
        manual_track_selection["start"] = None
        manual_track_selection["current"] = None
        manual_track_selection["mode"] = None

    def _local_track_source_bbox_from_selection(start_point, end_point):
        if start_point is None or end_point is None:
            return None
        source_start = window.map_display_point_to_remote(
            display_x=int(start_point[0]),
            display_y=int(start_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=source_frame_resolution,
        )
        source_end = window.map_display_point_to_remote(
            display_x=int(end_point[0]),
            display_y=int(end_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=source_frame_resolution,
        )
        if source_start is None or source_end is None:
            return None
        x1 = min(int(source_start[0]), int(source_end[0]))
        y1 = min(int(source_start[1]), int(source_end[1]))
        x2 = max(int(source_start[0]), int(source_end[0]))
        y2 = max(int(source_start[1]), int(source_end[1]))
        width = x2 - x1 + 1
        height = y2 - y1 + 1
        if width < 4 or height < 4:
            return None
        return x1, y1, width, height

    def _manual_track_default_box_size():
        return (
            max(4, int(getattr(manual_track_cfg, "default_box_width_px", 20) or 20)),
            max(4, int(getattr(manual_track_cfg, "default_box_height_px", 20) or 20)),
        )

    def _centered_box_within_bounds(center_x, center_y, box_width, box_height, bounds_resolution):
        if bounds_resolution is None:
            return None
        bounds_w, bounds_h = int(bounds_resolution[0]), int(bounds_resolution[1])
        if bounds_w <= 0 or bounds_h <= 0:
            return None

        width = max(1, min(int(box_width), bounds_w))
        height = max(1, min(int(box_height), bounds_h))
        center_x = min(max(0, int(center_x)), bounds_w - 1)
        center_y = min(max(0, int(center_y)), bounds_h - 1)

        x1 = center_x - (width // 2)
        y1 = center_y - (height // 2)
        x2 = x1 + width - 1
        y2 = y1 + height - 1

        if x1 < 0:
            x2 -= x1
            x1 = 0
        if y1 < 0:
            y2 -= y1
            y1 = 0
        if x2 >= bounds_w:
            shift = x2 - (bounds_w - 1)
            x1 = max(0, x1 - shift)
            x2 = bounds_w - 1
        if y2 >= bounds_h:
            shift = y2 - (bounds_h - 1)
            y1 = max(0, y1 - shift)
            y2 = bounds_h - 1

        return int(x1), int(y1), int(x2 - x1 + 1), int(y2 - y1 + 1)

    def _start_local_track_from_source_bbox(source_bbox, coordinate_camera_key, cam_id):
        nonlocal source_notice_text, source_notice_until

        if source_bbox is None:
            source_notice_text = "Local track failed: invalid selection"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return
        if tracker_source_frame_for_actions is None:
            source_notice_text = "Local track failed: no source frame"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        ok, message = local_tracker.start(
            tracker_source_frame_for_actions,
            source_bbox,
            camera_key=coordinate_camera_key,
            track_cam_id=cam_id,
            now_ms=current_time * 1000.0,
            camera_timestamp_us=int(
                getattr(tracker_snapshot_for_actions, "camera_timestamp_us", 0)
                or getattr(tracker_snapshot_for_actions, "owl_timestamp_us", 0)
                or 0
            ),
        )
        if ok:
            x1, y1, width, height = source_bbox
            source_notice_text = f"Track Local CAM {cam_id} B=({x1}, {y1}) {width}x{height}"
        else:
            source_notice_text = str(message)
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def _start_remote_track_from_remote_box(remote_box, cam_id):
        nonlocal source_notice_text, source_notice_until

        if remote_box is None:
            source_notice_text = "Manual track failed: invalid selection"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        remote_x1, remote_y1, remote_w, remote_h = remote_box
        if remote_w < 4 or remote_h < 4:
            source_notice_text = "Manual track failed: selection too small"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        remote_x2 = remote_x1 + remote_w - 1
        remote_y2 = remote_y1 + remote_h - 1
        center_x = remote_x1 + (remote_w // 2)
        center_y = remote_y1 + (remote_h // 2)
        box_payload = {
            "x1": remote_x1,
            "y1": remote_y1,
            "x2": remote_x2,
            "y2": remote_y2,
            "w": remote_w,
            "h": remote_h,
        }

        _stop_local_tracker(reason="Remote track requested")
        if external_track.send_start(cam_id, center_x, center_y, box=box_payload):
            source_notice_text = (
                f"Track Remote CAM {cam_id} C=({center_x}, {center_y}) "
                f"B=({remote_x1}, {remote_y1})-({remote_x2}, {remote_y2})"
            )
        else:
            source_notice_text = "Manual track failed: multicast send error"
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def _start_default_manual_track_at_point(selection_mode, display_point):
        nonlocal source_notice_text, source_notice_until

        if display_point is None:
            source_notice_text = "Manual track cancelled"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        selection_mode = str(selection_mode or "").strip().lower()
        coordinate_camera_key = _coordinate_camera_key()
        cam_id = resolve_manual_track_cam_id(coordinate_camera_key)
        default_box_width, default_box_height = _manual_track_default_box_size()

        if selection_mode == "local":
            source_point = window.map_display_point_to_remote(
                display_x=int(display_point[0]),
                display_y=int(display_point[1]),
                source_resolution=source_frame_resolution,
                remote_resolution=source_frame_resolution,
            )
            if source_point is None:
                source_notice_text = "Local track failed: selection outside active video area"
                source_notice_until = time.time() + SOURCE_NOTICE_SEC
                return
            source_bbox = _centered_box_within_bounds(
                source_point[0],
                source_point[1],
                default_box_width,
                default_box_height,
                source_frame_resolution,
            )
            _start_local_track_from_source_bbox(source_bbox, coordinate_camera_key, cam_id)
            return

        if selection_mode != "remote":
            return

        remote_resolution = _manual_track_remote_resolution()
        remote_point = window.map_display_point_to_remote(
            display_x=int(display_point[0]),
            display_y=int(display_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=remote_resolution,
            source_canvas_resolution=_source_canvas_resolution(),
        )
        if remote_point is None:
            source_notice_text = "Manual track failed: selection outside active video area"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return
        remote_box = _centered_box_within_bounds(
            remote_point[0],
            remote_point[1],
            default_box_width,
            default_box_height,
            remote_resolution,
        )
        _start_remote_track_from_remote_box(remote_box, cam_id)

    def _stop_local_tracker(*, reason: str = ""):
        nonlocal local_tracker_notice_reason
        if local_tracker.is_active():
            state = local_tracker.state
            loss_fov_deg = 0.0
            if tracker_snapshot_for_actions is not None:
                loss_fov_deg = get_active_camera_fov_deg(tracker_snapshot_for_actions, state.camera_key)
            window.mark_tracker_measurement_lost(
                reason=str(reason or "local_tracker_stopped").strip(),
                camera_key=state.camera_key,
                track_cam_id=int(state.track_cam_id),
                frame_width=int(source_frame_resolution[0]),
                frame_height=int(source_frame_resolution[1]),
                hfov_deg=float(loss_fov_deg or 0.0),
            )
            local_tracker.stop(reason=reason)
            local_tracker_notice_reason = str(reason or "")

    def _active_tracking_source(remote_overlay_available: bool) -> str:
        if manual_track_selection["armed"] and str(manual_track_selection.get("mode") or "").strip().lower() == "slew_point":
            return "slew_point"
        if local_tracker.is_active():
            return "local"
        if remote_overlay_available:
            return "remote"
        return "none"

    def _remote_tracker_overlay_available_for_actions() -> bool:
        snapshot = tracker_snapshot_for_actions
        if snapshot is None:
            return False
        tracker_box_available = bool(
            getattr(snapshot, "active", False)
            or (
                int(getattr(snapshot, "tracker_ret_x", 0) or 0) > 0
                and int(getattr(snapshot, "tracker_ret_y", 0) or 0) > 0
                and int(getattr(snapshot, "tracker_bb_w", 0) or 0) > 0
                and int(getattr(snapshot, "tracker_bb_h", 0) or 0) > 0
            )
        )
        if not tracker_box_available:
            return False
        return resolve_tracker_camera_key_for_source(
            current_source_label,
            current_source_path,
            getattr(snapshot, "track_cam_id", 0),
            active_camera_key,
        ) == active_camera_key

    def _build_local_tracker_publish_snapshot(base_tracker_snapshot, *, pan_deg: float, tilt_deg: float):
        bbox = local_tracker.get_bbox()
        if bbox is None:
            return None
        x, y, width, height = bbox
        center_x = x + (width // 2)
        center_y = y + (height // 2)
        state = local_tracker.state
        return TrackerTelemetrySnapshot(
            active=True,
            camera_id=int(state.track_cam_id),
            track_cam_id=int(state.track_cam_id),
            track_mode=1,
            track_type=0,
            detection_mode=0,
            tracker_ret_x=int(center_x),
            tracker_ret_y=int(center_y),
            tracker_bb_w=int(width),
            tracker_bb_h=int(height),
            tracker_pan_err=0,
            tracker_tilt_err=0,
            pan_deg=float(pan_deg),
            tilt_deg=float(tilt_deg),
            tracker_pan_offset_deg=0.0,
            tracker_tilt_offset_deg=0.0,
            thermal_ret_x=int(getattr(base_tracker_snapshot, "thermal_ret_x", 0) or 0),
            thermal_ret_y=int(getattr(base_tracker_snapshot, "thermal_ret_y", 0) or 0),
            thermal_fov_deg=float(getattr(base_tracker_snapshot, "thermal_fov_deg", 0.0) or 0.0),
            low_light_ret_x=int(getattr(base_tracker_snapshot, "low_light_ret_x", 0) or 0),
            low_light_ret_y=int(getattr(base_tracker_snapshot, "low_light_ret_y", 0) or 0),
            low_light_fov_deg=float(getattr(base_tracker_snapshot, "low_light_fov_deg", 0.0) or 0.0),
            day_ret_x=int(getattr(base_tracker_snapshot, "day_ret_x", 0) or 0),
            day_ret_y=int(getattr(base_tracker_snapshot, "day_ret_y", 0) or 0),
            day_fov_deg=float(getattr(base_tracker_snapshot, "day_fov_deg", 0.0) or 0.0),
            lrf_range_m=float(getattr(base_tracker_snapshot, "lrf_range_m", 0.0) or 0.0),
            updated_ms=float(state.updated_ms or current_time * 1000.0),
            owl_timestamp_us=int(
                getattr(state, "camera_timestamp_us", 0)
                or getattr(base_tracker_snapshot, "camera_timestamp_us", 0)
                or getattr(base_tracker_snapshot, "owl_timestamp_us", 0)
                or 0
            ),
            camera_timestamp_us=int(
                getattr(state, "camera_timestamp_us", 0)
                or getattr(base_tracker_snapshot, "camera_timestamp_us", 0)
                or getattr(base_tracker_snapshot, "owl_timestamp_us", 0)
                or 0
            ),
        )

    def _coordinate_camera_key():
        return resolve_coordinate_camera_key(
            current_source_label,
            current_source_path,
            tracker_snapshot_for_actions,
            active_camera_key,
        )

    def _manual_track_remote_resolution():
        coordinate_camera_key = _coordinate_camera_key()
        reticle_x, reticle_y = get_reticle_center_for_camera(tracker_snapshot_for_actions, coordinate_camera_key)
        return get_remote_resolution_from_reticle(reticle_x, reticle_y, source_frame_resolution)

    def _source_canvas_resolution():
        if is_sdi_source(current_source_label, current_source_path):
            return _configured_sdi_reference_resolution()
        return None

    def _finalize_manual_track_selection():
        nonlocal source_notice_text, source_notice_until

        selection_mode = str(manual_track_selection.get("mode") or "").strip().lower()
        coordinate_camera_key = _coordinate_camera_key()
        cam_id = resolve_manual_track_cam_id(coordinate_camera_key)
        start_point = manual_track_selection["start"]
        end_point = manual_track_selection["current"]
        _clear_manual_track_selection()

        if start_point is None or end_point is None:
            source_notice_text = "Manual track cancelled"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        if selection_mode == "local":
            source_bbox = _local_track_source_bbox_from_selection(start_point, end_point)
            _start_local_track_from_source_bbox(source_bbox, coordinate_camera_key, cam_id)
            return

        remote_resolution = _manual_track_remote_resolution()
        remote_start = window.map_display_point_to_remote(
            display_x=int(start_point[0]),
            display_y=int(start_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=remote_resolution,
            source_canvas_resolution=_source_canvas_resolution(),
        )
        remote_end = window.map_display_point_to_remote(
            display_x=int(end_point[0]),
            display_y=int(end_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=remote_resolution,
            source_canvas_resolution=_source_canvas_resolution(),
        )
        if remote_start is None or remote_end is None:
            source_notice_text = "Manual track failed: selection outside active video area"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        remote_x1 = min(int(remote_start[0]), int(remote_end[0]))
        remote_y1 = min(int(remote_start[1]), int(remote_end[1]))
        remote_x2 = max(int(remote_start[0]), int(remote_end[0]))
        remote_y2 = max(int(remote_start[1]), int(remote_end[1]))
        remote_w = remote_x2 - remote_x1 + 1
        remote_h = remote_y2 - remote_y1 + 1
        _start_remote_track_from_remote_box((remote_x1, remote_y1, remote_w, remote_h), cam_id)

    def _send_slew_to_point(display_point):
        nonlocal source_notice_text, source_notice_until

        if display_point is None:
            source_notice_text = "Slew to point cancelled"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        coordinate_camera_key = _coordinate_camera_key()
        cam_id = resolve_manual_track_cam_id(coordinate_camera_key)
        remote_resolution = _manual_track_remote_resolution()
        remote_point = window.map_display_point_to_remote(
            display_x=int(display_point[0]),
            display_y=int(display_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=remote_resolution,
            source_canvas_resolution=_source_canvas_resolution(),
        )
        if remote_point is None:
            source_notice_text = "Slew to point failed: selection outside active video area"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        center_x = int(remote_point[0])
        center_y = int(remote_point[1])
        _stop_local_tracker(reason="Remote slew-to-point requested")
        if external_track.send_start(cam_id, center_x, center_y):
            source_notice_text = f"Slew to Point CAM {cam_id} C=({center_x}, {center_y})"
        else:
            source_notice_text = "Slew to point failed: multicast send error"
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def request_trace_slew_point_start(_anchor):
        nonlocal source_notice_text, source_notice_until

        if video is None:
            source_notice_text = "Slew to point failed: no active video"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        manual_track_selection["armed"] = True
        manual_track_selection["selecting"] = False
        manual_track_selection["start"] = None
        manual_track_selection["current"] = None
        manual_track_selection["mode"] = "slew_point"
        target_cam_id = resolve_manual_track_cam_id(_coordinate_camera_key())
        source_notice_text = f"Slew to Point CAM {target_cam_id}: move cursor and left click to send"
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def request_trace_remote_start(_anchor):
        nonlocal source_notice_text, source_notice_until

        if video is None:
            source_notice_text = "Manual track failed: no active video"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        manual_track_selection["armed"] = True
        manual_track_selection["selecting"] = False
        manual_track_selection["start"] = None
        manual_track_selection["current"] = None
        manual_track_selection["mode"] = "remote"
        target_cam_id = resolve_manual_track_cam_id(_coordinate_camera_key())
        default_box_width, default_box_height = _manual_track_default_box_size()
        source_notice_text = (
            f"Track Remote CAM {target_cam_id}: left click to anchor, move mouse, left click again to confirm, "
            f"or double right click for default {default_box_width}x{default_box_height} box"
        )
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def request_trace_local_start(_anchor):
        nonlocal source_notice_text, source_notice_until

        if video is None:
            source_notice_text = "Local track failed: no active video"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return
        if not bool(local_tracker_cfg.enabled):
            source_notice_text = "Local track disabled in config"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        manual_track_selection["armed"] = True
        manual_track_selection["selecting"] = False
        manual_track_selection["start"] = None
        manual_track_selection["current"] = None
        manual_track_selection["mode"] = "local"
        target_cam_id = resolve_manual_track_cam_id(_coordinate_camera_key())
        default_box_width, default_box_height = _manual_track_default_box_size()
        source_notice_text = (
            f"Track Local CAM {target_cam_id}: left click to anchor, move mouse, left click again to confirm, "
            f"or double right click for default {default_box_width}x{default_box_height} box"
        )
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def request_trace_drop():
        nonlocal source_notice_text, source_notice_until
        _clear_manual_track_selection()

        if local_tracker.is_active():
            _stop_local_tracker(reason="Local track dropped")
            source_notice_text = "Track Local dropped"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        cam_id = resolve_manual_track_cam_id(_coordinate_camera_key())

        if external_track.send_drop(cam_id):
            source_notice_text = f"Track Remote drop CAM {cam_id}"
        else:
            source_notice_text = "Drop track failed: multicast send error"
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def handle_mouse(event, _x, _y, _flags, _param):
        if event == cv2.EVENT_MOUSEMOVE:
            window.update_mouse_position(int(_x), int(_y))
        elif event in (
            cv2.EVENT_LBUTTONDOWN,
            cv2.EVENT_MBUTTONDOWN,
            getattr(cv2, "EVENT_RBUTTONDBLCLK", -1),
        ):
            window.update_mouse_position(int(_x), int(_y))
        elif event == cv2.EVENT_MOUSEWHEEL:
            window.update_mouse_position(int(_x), int(_y))

        if manual_track_selection["armed"]:
            clamped_point = window.clamp_display_point_to_content(
                int(_x),
                int(_y),
                source_resolution=source_frame_resolution,
            )
            selection_mode = str(manual_track_selection.get("mode") or "").strip().lower()
            if selection_mode == "slew_point":
                if event == cv2.EVENT_MOUSEMOVE and clamped_point is not None:
                    manual_track_selection["current"] = clamped_point
                    return
                if event == cv2.EVENT_LBUTTONDOWN:
                    if clamped_point is not None:
                        _clear_manual_track_selection()
                        _send_slew_to_point(clamped_point)
                    else:
                        _clear_manual_track_selection()
                    return
            if event == cv2.EVENT_MOUSEMOVE and manual_track_selection["selecting"]:
                if clamped_point is not None:
                    manual_track_selection["current"] = clamped_point
                return
            if event == cv2.EVENT_LBUTTONDOWN:
                if clamped_point is not None:
                    if not manual_track_selection["selecting"]:
                        manual_track_selection["selecting"] = True
                        manual_track_selection["start"] = clamped_point
                        manual_track_selection["current"] = clamped_point
                    else:
                        manual_track_selection["current"] = clamped_point
                        _finalize_manual_track_selection()
                else:
                    if not manual_track_selection["selecting"]:
                        _clear_manual_track_selection()
                return
            if event == getattr(cv2, "EVENT_RBUTTONDBLCLK", None):
                if clamped_point is not None and selection_mode in {"local", "remote"}:
                    _clear_manual_track_selection()
                    _start_default_manual_track_at_point(selection_mode, clamped_point)
                else:
                    _clear_manual_track_selection()
                return

        context_menu.handle_mouse(
            event,
            _x,
            _y,
            available_sources,
            current_source_index,
            window.graticule_modes,
            window.get_graticule_mode(),
            window.is_artificial_horizon_enabled(),
            window.is_star_field_enabled(),
            window.is_adsb_overlay_enabled(),
            window.is_adsb_cue_overlay_enabled(),
            window.get_enabled_spotlight_articles(),
            _active_tracking_source(_remote_tracker_overlay_available_for_actions()),
            select_video_source,
            select_grid_mode,
            toggle_artificial_horizon_overlay,
            toggle_star_field_overlay,
            toggle_adsb_overlay,
            toggle_adsb_cue_overlay,
            toggle_spotlight_article_overlay,
            request_trace_slew_point_start,
            request_trace_remote_start,
            request_trace_local_start,
            request_trace_drop,
            request_quit,
        )

    window.set_mouse_callback(handle_mouse)

    previous_cce_article_statuses: dict[str, str] | None = None
    previous_cce_bcu_request: bool | None = None
    active_article_reticle_slots: set[str] = set()
    bcu_puncture_countdown_end_time: float | None = None
    selected_article_location = "NONE"
    selected_article_status = "NONE"

    while True:
        frame_loop_t0 = time.perf_counter()
        current_time = time.time()
        cleanup_retired_attempts()
        scanned_local_sources = local_source_scanner.poll() if local_source_scanner is not None else None
        if scanned_local_sources is not None:
            available_sources = merge_local_sources(configured_sources, scanned_local_sources)
            if pending_internal_default:
                pending_internal_default = False
                local_source_found = False
                for index, source in enumerate(available_sources):
                    if source.origin == "local":
                        local_source_found = True
                        select_video_source(index)
                        break
                if not local_source_found and current_source_path is None and configured_sources:
                    fallback_index = int(video_cfg.default_source_index)
                    if fallback_index < 0 or fallback_index >= len(configured_sources):
                        fallback_index = 0
                    select_video_source(fallback_index)
        elif pending_internal_default and current_source_path is None and current_time >= internal_enumeration_deadline:
            pending_internal_default = False
            if configured_sources:
                fallback_index = int(video_cfg.default_source_index)
                if fallback_index < 0 or fallback_index >= len(configured_sources):
                    fallback_index = 0
                select_video_source(fallback_index)
        if current_source_path is not None and video is None:
            launched = launch_open_attempts(preferred_index=current_source_index, include_fallbacks=False)
            if not launched and not video_open_attempts:
                if is_rtsp_source(current_source_path):
                    next_retry_at = float(source_retry_after.get(int(current_source_index), 0.0))
                    if next_retry_at > current_time:
                        wait_sec = max(0.0, next_retry_at - current_time)
                        set_persistent_notice(
                            f"Waiting {wait_sec:.1f}s before retrying {current_source_label}"
                        )
                else:
                    next_source_index = pick_next_ready_source_index(exclude_index=current_source_index)
                    if next_source_index is not None:
                        move_to_source(next_source_index)
                        launch_open_attempts(preferred_index=next_source_index)

        successful_attempts = []
        failed_attempts = []
        timed_out_attempts = []
        for source_index, attempt in tuple(video_open_attempts.items()):
            result = None
            try:
                result = attempt["queue"].get_nowait()
            except queue.Empty:
                result = None

            if result is not None:
                video_open_attempts.pop(source_index, None)
                status, payload = result
                if status == "ok":
                    successful_attempts.append((source_index, attempt, payload))
                elif status != "cancelled":
                    failed_attempts.append((source_index, attempt, payload))
                continue

            elapsed = current_time - float(attempt["started_at"])
            if elapsed >= float(video_cfg.open_timeout_sec):
                video_open_attempts.pop(source_index, None)
                attempt["cancel_event"].set()
                retired_open_attempts.append(attempt)
                timed_out_attempts.append((source_index, attempt))

        preferred_success = None
        if successful_attempts:
            for source_index, attempt, payload in successful_attempts:
                if int(source_index) == int(current_source_index):
                    preferred_success = (source_index, attempt, payload)
                    break
            if preferred_success is None:
                preferred_success = min(successful_attempts, key=lambda item: float(item[1]["started_at"]))

        for source_index, attempt, error_text in failed_attempts:
            mark_source_retry_backoff(source_index)
            if int(source_index) == int(current_source_index) and not video_failure_reported:
                print(f"[WARN] {error_text}")
                video_failure_reported = True

        for source_index, attempt in timed_out_attempts:
            mark_source_retry_backoff(source_index)
            if int(source_index) == int(current_source_index) and not video_failure_reported:
                print(f"[WARN] Timed out opening {attempt['label']}.")
                video_failure_reported = True

        if preferred_success is not None:
            winning_source_index, winning_attempt, winning_video = preferred_success
            for source_index, attempt, payload in successful_attempts:
                if int(source_index) == int(winning_source_index):
                    continue
                try:
                    payload.release()
                except Exception:
                    pass
            retire_other_open_attempts(winning_source_index)
            source_retry_after.pop(int(winning_source_index), None)
            if int(winning_source_index) != int(current_source_index):
                move_to_source(winning_source_index)
            video = winning_video
            video_failure_reported = False
            clear_persistent_notice()
            set_transient_notice(winning_attempt["label"])
        elif video is None:
            if video_open_attempts:
                preferred_attempt = video_open_attempts.get(int(current_source_index))
                if preferred_attempt is None:
                    preferred_attempt = min(
                        video_open_attempts.values(),
                        key=lambda item: float(item["started_at"]),
                    )
                elapsed = current_time - float(preferred_attempt["started_at"])
                remaining = max(0.0, float(video_cfg.open_timeout_sec) - elapsed)
                set_persistent_notice(f"Opening {preferred_attempt['label']} ({remaining:.1f}s left)")
            else:
                next_retry_at = max(current_time, min(source_retry_after.values(), default=current_time))
                wait_sec = max(0.0, next_retry_at - current_time)
                set_persistent_notice(f"Waiting {wait_sec:.1f}s before retrying video sources")

        raw_frame_resolution = None
        frame_is_new = False
        try:
            if video is not None:
                frame, _, frame_is_new = video.read_frame_with_metadata()
            else:
                frame = None
            if frame is not None:
                raw_frame_resolution = (frame.shape[1], frame.shape[0])
        except RuntimeError as e:
            if not video_failure_reported:
                print(f"[WARN] {e}")
                video_failure_reported = True
            if video is not None:
                video.release()
                video = None
            handle_source_failure(f"frame timeout {float(video_cfg.frame_timeout_sec):.1f}s")
            frame = None

        if frame is None:
            if video_open_attempts:
                preferred_attempt = video_open_attempts.get(int(current_source_index))
                if preferred_attempt is None:
                    preferred_attempt = min(
                        video_open_attempts.values(),
                        key=lambda item: float(item["started_at"]),
                    )
                elapsed = current_time - float(preferred_attempt["started_at"])
                detail_lines = (
                    f"Trying source: {preferred_attempt['label']}",
                    f"Open timeout: {float(video_cfg.open_timeout_sec):.1f}s",
                    f"Elapsed: {elapsed:.1f}s",
                    f"Concurrent probes: {len(video_open_attempts)}",
                )
            else:
                next_label = current_source_label if current_source_path is not None else "none"
                next_retry_at = max(current_time, min(source_retry_after.values(), default=current_time))
                wait_sec = max(0.0, next_retry_at - current_time)
                detail_lines = (
                    f"Current source: {next_label}",
                    f"Open timeout: {float(video_cfg.open_timeout_sec):.1f}s",
                    f"Retry in: {wait_sec:.1f}s",
                    f"Configured sources: {len(available_sources)}",
                )
            frame = build_video_unavailable_frame(
                window_cfg.frame_width,
                window_cfg.frame_height,
                "VIDEO UNAVAILABLE",
                detail_lines,
            )

        source_frame_resolution = (frame.shape[1], frame.shape[0])
        tracker_source_frame_for_actions = frame if manual_track_selection["armed"] else None
        tracker_snapshot = telemetry.get_tracker_snapshot()
        if raw_frame_resolution is not None and frame_is_new and local_tracker.is_active():
            local_tracker.submit_frame(
                frame,
                now_ms=current_time * 1000.0,
                owl_timestamp_us=time.monotonic_ns() // 1000,
                camera_timestamp_us=int(
                    getattr(tracker_snapshot, "camera_timestamp_us", 0)
                    or getattr(tracker_snapshot, "owl_timestamp_us", 0)
                    or 0
                ),
            )
        local_tracker_state = local_tracker.state
        local_tracker_active = bool(local_tracker_state.active)
        if last_local_tracker_active and not local_tracker_active:
            source_notice_text = local_tracker_state.stop_reason or "Local tracker lost target"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
        last_local_tracker_active = local_tracker_active
        decode_ms = (time.perf_counter() - frame_loop_t0) * 1000.0

        state_t0 = time.perf_counter()
        snapshot = drive_telemetry.get_snapshot()
        imu_snapshot = imu_telemetry.get_snapshot()
        tracker_snapshot = tracker_estimator.update(
            tracker_snapshot,
            now_ms=tracker_snapshot.updated_ms if tracker_snapshot.updated_ms > 0 else current_time * 1000.0,
        )
        tracker_snapshot.pan_deg = snapshot.pan_deg
        tracker_snapshot.tilt_deg = snapshot.tilt_deg
        active_camera_key = resolve_effective_camera_key(
            current_source_label,
            current_source_path,
            tracker_snapshot.track_cam_id,
            active_camera_key,
        )
        tracker_camera_key = resolve_tracker_camera_key_for_source(
            current_source_label,
            current_source_path,
            tracker_snapshot.track_cam_id,
            active_camera_key,
        )
        fov_camera_key = tracker_camera_key if tracker_camera_key != "unknown" else active_camera_key
        active_camera_fov_deg = get_active_camera_fov_deg(tracker_snapshot, fov_camera_key)
        display_fov_deg = get_display_fov_deg(tracker_snapshot, fov_camera_key, window)
        pan_display, tilt_display = drive_estimator.update(snapshot, now_ms=current_time * 1000.0)
        if tracker_cfg.invert_pan_axis:
            pan_display = -pan_display
        if tracker_cfg.invert_tilt_axis:
            tilt_display = -tilt_display
        heading_angle = _first_numeric_path(
            imu_snapshot,
            "pure_ins.angles_deg.2",
            "nav_para1.euler_deg.2",
            "heading",
            default=0.0,
        ) % 360.0
        pitch_angle = _first_numeric_path(
            imu_snapshot,
            "pure_ins.angles_deg.1",
            "nav_para1.euler_deg.1",
            "pitch",
            default=0.0,
        )
        window.set_active_camera_fov(active_camera_fov_deg, source_resolution=source_frame_resolution)
        tracker_snapshot_for_actions = tracker_snapshot
        wcs_status = wcs_status_receiver.get_snapshot() if wcs_status_cfg.enabled else None
        wcs_status_fresh = bool(
            wcs_status_cfg.enabled
            and wcs_status is not None
            and wcs_status.is_fresh(
                now_ms=current_time * 1000.0,
                staleness_ms=wcs_status_cfg.staleness_ms,
            )
        )
        drive_tracking_active = _wcs_drive_tracking_active(wcs_status, fresh=wcs_status_fresh)
        state_ms = (time.perf_counter() - state_t0) * 1000.0

        ui_t0 = time.perf_counter()
        force_ui_poll = manual_track_selection["armed"] or manual_track_selection["selecting"]
        should_poll_key = (
            force_ui_poll
            or ui_poll_interval_sec <= 0.0
            or (current_time - last_ui_poll_time) >= ui_poll_interval_sec
        )
        should_refresh_geometry = (
            force_ui_poll
            or geometry_refresh_interval_sec <= 0.0
            or (current_time - last_geometry_refresh_time) >= geometry_refresh_interval_sec
        )
        should_poll_panel = (
            force_ui_poll
            or panel_poll_interval_sec <= 0.0
            or (current_time - last_panel_poll_time) >= panel_poll_interval_sec
        )
        should_poll_joystick = (
            force_ui_poll
            or joystick_poll_interval_sec <= 0.0
            or (current_time - last_joystick_poll_time) >= joystick_poll_interval_sec
        )
        if should_refresh_geometry:
            window.refresh_display_geometry()
            last_geometry_refresh_time = current_time
        if should_poll_panel:
            cached_panel_snapshot = panel_io.snapshot()
            last_panel_poll_time = current_time
        if should_poll_key:
            if hasattr(cv2, "pollKey"):
                cached_key = cv2.pollKey()
            else:
                cached_key = cv2.waitKeyEx(1)
            last_ui_poll_time = current_time
        if should_poll_joystick:
            cached_joystick_drop_snapshot = joystick_drop.snapshot()
            last_joystick_poll_time = current_time
        panel_snapshot = cached_panel_snapshot
        key = cached_key
        joystick_drop_snapshot = cached_joystick_drop_snapshot
        joystick_drop_pressed = False
        if bool(getattr(joystick_drop_cfg, "enabled", True)) and bool(joystick_drop_snapshot.connected):
            joystick_drop_pressed = bool(
                int(joystick_drop_snapshot.buttons.get(int(joystick_drop_cfg.button_index), 0) or 0) != 0
            )
        if joystick_drop_pressed and not last_joystick_drop_pressed and local_tracker.is_active():
            _stop_local_tracker(reason=f"Joystick button {int(joystick_drop_cfg.button_index)} pressed")
            source_notice_text = f"Track Local dropped by joystick B{int(joystick_drop_cfg.button_index)}"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
        last_joystick_drop_pressed = joystick_drop_pressed
        panel_drop_input_name = str(getattr(local_tracker_cfg, "panel_drop_input_name", "DROP") or "DROP").upper().strip()
        panel_drop_pressed = False
        if bool(getattr(local_tracker_cfg, "panel_drop_enabled", True)) and panel_drop_input_name:
            panel_drop_state = panel_snapshot.inputs_by_name.get(panel_drop_input_name)
            panel_drop_pressed = bool(panel_drop_state and int(panel_drop_state.value) != 0)
        if panel_drop_pressed and not last_panel_drop_pressed and local_tracker.is_active():
            _stop_local_tracker(reason="Panel DROP pressed")
            source_notice_text = "Track Local dropped by panel"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
        last_panel_drop_pressed = panel_drop_pressed
        skr_tgt_spd = _panel_skr_tgt_spd(panel_snapshot)
        skr_chase = _panel_skr_chase(panel_snapshot)
        skr_heat_fil = _panel_skr_heat_fil(panel_snapshot)
        launch_status = _panel_launch_status(panel_snapshot)
        if key not in (-1, 255) and key >= 0x700000 and key not in KEY_F1_CODES and key not in KEY_F3_CODES:
            print(f"[INFO] Unmapped function key code: {key}")
        if key == 27 and manual_track_selection["armed"]:
            _clear_manual_track_selection()
            source_notice_text = "Manual track cancelled"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
        if key in (ord("q"), ord("Q")):
            should_quit = True
        if key in KEY_MENU_CODES:
            menu_anchor = context_menu.menu_anchor_for_frame(window.display_width, window.display_height)
            context_menu.toggle_menu(
                current_source_index,
                window.get_graticule_mode(),
                window.is_artificial_horizon_enabled(),
                window.is_star_field_enabled(),
                window.is_adsb_overlay_enabled(),
                window.is_adsb_cue_overlay_enabled(),
                window.get_enabled_spotlight_articles(),
                _active_tracking_source(_remote_tracker_overlay_available_for_actions()),
                menu_anchor,
            )
            cached_key = -1
        f1_pressed = key in KEY_F1_CODES
        f3_pressed = key in KEY_F3_CODES

        gbutton1 = panel_snapshot.inputs_by_id.get(GBUTTON1_ID)
        gbutton1_pressed = bool(gbutton1 and int(gbutton1.value) != 0)
        if (gbutton1_pressed and not last_gbutton1_pressed) or f1_pressed:
            window.toggle_graticule_mode()
            set_grid_notice(window.get_graticule_mode())
            panel_io.pulse_led(GBUTTON1_LED_ID, "GBUTTON1_LED", duration_ms=200)
            cached_key = -1
        last_gbutton1_pressed = gbutton1_pressed

        gbutton3 = panel_snapshot.inputs_by_id.get(GBUTTON3_ID)
        gbutton3_pressed = bool(gbutton3 and int(gbutton3.value) != 0)
        if (gbutton3_pressed and not last_gbutton3_pressed) or f3_pressed:
            select_next_video_source()
            panel_io.pulse_led(GBUTTON3_LED_ID, "GBUTTON3_LED", duration_ms=200)
            cached_key = -1
        last_gbutton3_pressed = gbutton3_pressed
        ui_ms = (time.perf_counter() - ui_t0) * 1000.0

        star_field_status_text = ""
        adsb_status_text = ""
        imu_gps_lat = _first_numeric_path(
            imu_snapshot,
            "gps_para.wgs84.lat",
            "nav_para1.wgs84.lat",
            "lat",
            default=0.0,
        )
        imu_gps_lon = _first_numeric_path(
            imu_snapshot,
            "gps_para.wgs84.lon",
            "nav_para1.wgs84.lon",
            "lon",
            default=0.0,
        )
        imu_gps_alt_m = _first_numeric_path(
            imu_snapshot,
            "gps_para.wgs84.alt_m",
            "nav_para1.wgs84.alt_m",
            "alt_m",
            default=0.0,
        )
        imu_course_deg = _first_numeric_path(
            imu_snapshot,
            "gps_para.cog_deg",
            "cog",
            "nav_para1.euler_deg.2",
            "heading",
            default=heading_angle,
        )
        imu_gps_available = abs(float(imu_gps_lat)) > 1e-9 or abs(float(imu_gps_lon)) > 1e-9
        overlay_nav_available = imu_gps_available
        if star_field is not None and window.is_star_field_enabled():
            roll_deg = _first_numeric_path(
                imu_snapshot,
                "pure_ins.angles_deg.0",
                "nav_para1.euler_deg.0",
                "roll",
                default=0.0,
            )
            gps_overlay_data = {
                "lat": float(imu_gps_lat),
                "lon": float(imu_gps_lon),
                "alt_m": float(imu_gps_alt_m),
                "course_deg": float(imu_course_deg),
            }
            if overlay_nav_available:
                overlay_fov_h = float(display_fov_deg if display_fov_deg > 0.0 else window.FOV_H)
                src_w = max(1.0, float(source_frame_resolution[0]))
                src_h = max(1.0, float(source_frame_resolution[1]))
                overlay_fov_v = math.degrees(
                    2.0 * math.atan(math.tan(math.radians(overlay_fov_h) * 0.5) * (src_h / src_w))
                )
                sky_overlay = star_field.overlay_sky(
                    frame,
                    gps_overlay_data,
                    pan_deg=float(pan_display),
                    tilt_deg=float(tilt_display),
                    FOV_H=overlay_fov_h,
                    FOV_V=float(overlay_fov_v),
                    heading_true_deg=float(heading_angle),
                    pitch_true_deg=float(pitch_angle),
                    roll_deg=float(roll_deg),
                    debug=False,
                    mount_yaw_deg=float(tracker_cfg.mount_yaw_deg),
                    mount_pitch_deg=float(tracker_cfg.mount_pitch_deg),
                )
                visible_planets = int(sky_overlay.get("visible_planets", 0))
                visible_stars = int(sky_overlay.get("visible_stars", 0))
                visible_lines = int(sky_overlay.get("visible_lines", 0))
                sky_status = str(sky_overlay.get("status", ""))
                if sky_status == "empty_fov":
                    star_field_status_text = "SKY ACTIVE NO PLANETS OR CONSTELLATION STARS IN FOV"
                else:
                    star_field_status_text = (
                        f"SKY P {visible_planets}  S {visible_stars}  L {visible_lines}  HDG {heading_angle:05.1f}"
                    )
            else:
                star_field_status_text = "STAR FIELD WAITING FOR IMU GPS DATA"

        if adsb_tracker is not None:
            adsb_tracker.set_own_gps(
                lat=imu_gps_lat if overlay_nav_available else None,
                lon=imu_gps_lon if overlay_nav_available else None,
                alt_m=imu_gps_alt_m,
                course_deg=imu_course_deg,
            )
            if window.is_adsb_overlay_enabled() and not overlay_nav_available:
                adsb_status_text = "ADSB WAITING FOR IMU GPS DATA"
        adsb_snapshot = adsb_tracker.get_snapshot() if adsb_tracker is not None else None

        prepare_frame_t0 = time.perf_counter()
        frame = window.prepare_frame(frame)
        prepare_frame_ms = (time.perf_counter() - prepare_frame_t0) * 1000.0

        if (
            adsb_tracker is not None
            and bool(adsb_cfg.cue_enabled)
            and window.is_adsb_cue_overlay_enabled()
            and overlay_nav_available
            and adsb_snapshot is not None
        ):
            adsb_cues = _build_adsb_cues(
                adsb_snapshot=adsb_snapshot,
                source_resolution=source_frame_resolution,
                heading_deg=float(heading_angle),
                pitch_deg=float(pitch_angle),
                pan_deg=float(pan_display),
                tilt_deg=float(tilt_display),
                mount_yaw_deg=float(tracker_cfg.mount_yaw_deg),
                mount_pitch_deg=float(tracker_cfg.mount_pitch_deg),
                horizontal_fov_deg=float(display_fov_deg if display_fov_deg > 0.0 else window.FOV_H),
                guard_margin_deg=float(adsb_cfg.cue_guard_margin_deg),
                box_width_px=int(adsb_cfg.cue_box_width_px),
                box_height_px=int(adsb_cfg.cue_box_height_px),
            )
            window.draw_adsb_cue_overlays(
                frame,
                cues=adsb_cues,
                source_resolution=source_frame_resolution,
            )

        if adsb_tracker is not None and window.is_adsb_overlay_enabled() and overlay_nav_available:
            frame = adsb_tracker.render_ppi_overlay(frame)

        overlay_t0 = time.perf_counter()
        overlay_tracker_ms = 0.0
        overlay_publish_ms = 0.0
        tracker_overlay_drawn = False
        tracker_publish_snapshot = None
        remote_tracker_overlay_available = (
            tracker_snapshot.active
            or (
                tracker_snapshot.tracker_ret_x > 0
                and tracker_snapshot.tracker_ret_y > 0
                and tracker_snapshot.tracker_bb_w > 0
                and tracker_snapshot.tracker_bb_h > 0
            )
        ) and tracker_camera_key == active_camera_key
        overlay_tracker_t0 = time.perf_counter()
        if local_tracker.is_active():
            local_bbox = local_tracker.get_bbox()
            local_state = local_tracker.state
            if local_bbox is not None:
                local_fov_deg = get_active_camera_fov_deg(tracker_snapshot, local_state.camera_key)
                reticle_x, reticle_y = get_reticle_center_for_camera(tracker_snapshot, local_state.camera_key)
                frame = window.draw_local_tracker_overlay(
                    frame,
                    bbox=local_bbox,
                    history_points=local_tracker.get_history_points(),
                    reticle_x=int(reticle_x),
                    reticle_y=int(reticle_y),
                    horizontal_fov_deg=float(local_fov_deg if (local_fov_deg is not None and float(local_fov_deg) > 0.0) else display_fov_deg),
                    source_resolution=source_frame_resolution,
                    camera_key=str(local_state.camera_key or "unknown"),
                    track_cam_id=int(local_state.track_cam_id),
                )
                tracker_overlay_drawn = True
                tracker_publish_snapshot = _build_local_tracker_publish_snapshot(
                    tracker_snapshot,
                    pan_deg=pan_display,
                    tilt_deg=tilt_display,
                )
            else:
                _stop_local_tracker(reason="Local tracker invalid")
        elif remote_tracker_overlay_available:
            frame = window.draw_tracker_overlay(
                frame,
                tracker_snapshot=tracker_snapshot,
                camera_key=tracker_camera_key,
                source_resolution=source_frame_resolution,
                use_source_frame_mapping=is_sdi_source(current_source_label, current_source_path),
                source_canvas_resolution=_source_canvas_resolution(),
                drive_tracking_active=drive_tracking_active,
            )
            if is_sdi_source(current_source_label, current_source_path):
                reticle_x, reticle_y = get_reticle_center_for_camera(tracker_snapshot, tracker_camera_key)
                remote_w, remote_h = get_remote_resolution_from_reticle(
                    reticle_x,
                    reticle_y,
                    source_frame_resolution,
                )
                canvas_resolution = _source_canvas_resolution()
                debug_src_resolution = raw_frame_resolution or source_frame_resolution
                debug_src_w, debug_src_h = debug_src_resolution
                debug_canvas_w, debug_canvas_h = canvas_resolution or debug_src_resolution
                debug_own_w = max(1, int(window_cfg.frame_width))
                debug_own_h = max(1, int(window_cfg.frame_height))
                remote_x_offset = max(0.0, (float(debug_canvas_w) - float(remote_w)) / 2.0)
                remote_y_offset = max(0.0, (float(debug_canvas_h) - float(remote_h)) / 2.0)
                print(
                    "[SDI overlay] "
                    f"src={debug_src_w}x{debug_src_h} "
                    f"canvas={debug_canvas_w}x{debug_canvas_h} "
                    f"own={debug_own_w}x{debug_own_h} "
                    f"cam={tracker_camera_key} "
                    f"ret=({reticle_x},{reticle_y}) "
                    f"remote={remote_w}x{remote_h} "
                    f"trk=({tracker_snapshot.tracker_ret_x},{tracker_snapshot.tracker_ret_y}) "
                    f"box={tracker_snapshot.tracker_bb_w}x{tracker_snapshot.tracker_bb_h} "
                    f"off=({remote_x_offset:.1f},{remote_y_offset:.1f})"
                )
            tracker_overlay_drawn = True
            tracker_publish_snapshot = tracker_snapshot
        elif tracker_camera_key != active_camera_key:
            window.mark_tracker_measurement_lost(
                reason="camera_switch",
                camera_key=tracker_camera_key,
                track_cam_id=int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
                frame_width=int(source_frame_resolution[0]),
                frame_height=int(source_frame_resolution[1]),
                hfov_deg=float(get_active_camera_fov_deg(tracker_snapshot, tracker_camera_key) or 0.0),
            )
        else:
            window.mark_tracker_measurement_lost(
                reason="tracker_lost",
                camera_key=tracker_camera_key,
                track_cam_id=int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
                frame_width=int(source_frame_resolution[0]),
                frame_height=int(source_frame_resolution[1]),
                hfov_deg=float(get_active_camera_fov_deg(tracker_snapshot, tracker_camera_key) or 0.0),
            )
        overlay_tracker_ms = (time.perf_counter() - overlay_tracker_t0) * 1000.0

        overlay_publish_t0 = time.perf_counter()
        publish_snapshot = tracker_publish_snapshot if tracker_publish_snapshot is not None else tracker_snapshot
        if tracker_telem_pub_cfg.enabled and publish_snapshot is not None and window.should_publish_tracker_measurement():
            tracker_pan_offset_deg, tracker_tilt_offset_deg = window.get_tracker_publish_deg()
            publish_snapshot.tracker_pan_offset_deg = 0.0 if tracker_pan_offset_deg is None else float(tracker_pan_offset_deg)
            publish_snapshot.tracker_tilt_offset_deg = 0.0 if tracker_tilt_offset_deg is None else float(tracker_tilt_offset_deg)
            publish_snapshot.pan_deg = publish_snapshot.tracker_pan_offset_deg
            publish_snapshot.tilt_deg = publish_snapshot.tracker_tilt_offset_deg
            if bool(tracker_output_cfg.include_tracker_metadata):
                for key, value in window.get_tracker_publish_metadata().items():
                    setattr(publish_snapshot, key, value)
            tracker_telemetry_publisher.publish(publish_snapshot)
        overlay_publish_ms = (time.perf_counter() - overlay_publish_t0) * 1000.0
        overlay_ms = (time.perf_counter() - overlay_t0) * 1000.0

        tracker_publish_metadata = window.get_tracker_publish_metadata()
        tracker_velocity_valid = bool(tracker_publish_metadata.get("tracker_valid"))
        tracker_pan_offset_deg, tracker_tilt_offset_deg = window.get_tracker_publish_deg()
        if tracker_velocity_valid and tracker_pan_offset_deg is not None and tracker_tilt_offset_deg is not None:
            target_velocity = target_velocity_estimator.update(
                now_ms=current_time * 1000.0,
                absolute_pan_deg=float(pan_display) + float(tracker_pan_offset_deg),
                absolute_tilt_deg=float(tilt_display) + float(tracker_tilt_offset_deg),
                valid=True,
            )
        else:
            target_velocity = target_velocity_estimator.update(
                now_ms=current_time * 1000.0,
                absolute_pan_deg=0.0,
                absolute_tilt_deg=0.0,
                valid=False,
            )

        tgt_vel_hor = "--"
        tgt_vel_ver = "--"
        if target_velocity.valid:
            tgt_vel_hor = f"{float(target_velocity.pan_deg_per_sec):+05.1f}" + "\N{DEGREE SIGN}/s"
            tgt_vel_ver = f"{float(target_velocity.tilt_deg_per_sec):+05.1f}" + "\N{DEGREE SIGN}/s"

        graticule_t0 = time.perf_counter()
        graticule_tapes_ms = 0.0
        graticule_center_ms = 0.0
        graticule_spotlight_ms = 0.0
        graticule_horizon_ms = 0.0
        graticule_tooltip_ms = 0.0
        graticule_tapes_t0 = time.perf_counter()
        window.draw_pan_graticule(frame, pan_display, source_resolution=source_frame_resolution)
        window.draw_tilt_graticule(frame, tilt_display, source_resolution=source_frame_resolution)
        window.draw_heading_graticule(frame, heading_angle)
        current_lrf_range_m = float(getattr(tracker_snapshot, "lrf_range_m", 0.0) or 0.0)
        frame = window.draw_lrf_readout(frame, range_m=current_lrf_range_m if current_lrf_range_m > 0.0 else None)
        if current_time < grid_notice_until:
            frame = window.draw_status_banner(
                frame,
                grid_notice_text,
                blink=False,
                font_scale=0.8,
                thickness=2,
                center=(frame.shape[1] // 2, 182),
            )
        if current_time < overlay_notice_until:
            window.draw_value_box(
                frame,
                overlay_notice_text,
                (frame.shape[1] // 2, window._scale_y(frame.shape[0], 96)),
                font_size=max(12, window._scale_y(frame.shape[0], 18)),
                padding_x=max(10, window._scale_x(frame.shape[1], 14)),
                padding_y=max(5, window._scale_y(frame.shape[0], 6)),
                font_role="label",
                text_color=window._hud_palette["text_primary"],
            )
        elif adsb_status_text:
            window.draw_value_box(
                frame,
                adsb_status_text,
                (frame.shape[1] // 2, window._scale_y(frame.shape[0], 96)),
                font_size=max(12, window._scale_y(frame.shape[0], 18)),
                padding_x=max(10, window._scale_x(frame.shape[1], 14)),
                padding_y=max(5, window._scale_y(frame.shape[0], 6)),
                font_role="label",
                text_color=window._hud_palette["warning"],
            )
        elif star_field_status_text:
            window.draw_value_box(
                frame,
                star_field_status_text,
                (frame.shape[1] // 2, window._scale_y(frame.shape[0], 96)),
                font_size=max(12, window._scale_y(frame.shape[0], 18)),
                padding_x=max(10, window._scale_x(frame.shape[1], 14)),
                padding_y=max(5, window._scale_y(frame.shape[0], 6)),
                font_role="label",
                text_color=window._hud_palette["text_primary"],
            )
        graticule_tapes_ms = (time.perf_counter() - graticule_tapes_t0) * 1000.0
        graticule_center_t0 = time.perf_counter()
        window.draw_graticule(frame, source_resolution=source_frame_resolution)
        window.draw_static_tracking_box_helper(frame, source_resolution=source_frame_resolution, box_scale=0.70)
        graticule_center_ms = (time.perf_counter() - graticule_center_t0) * 1000.0
        graticule_spotlight_t0 = time.perf_counter()
        window.draw_spotlight_overlay(
            frame,
            tracker_snapshot=tracker_snapshot,
            camera_key=active_camera_key,
            source_resolution=source_frame_resolution,
            camera_offset_mm=get_camera_offset_mm(camera_geometry_cfg, active_camera_key),
            spotlight_offsets_mm=get_spotlight_offsets_mm(spot_light_cfg),
            beamwidth_deg=float(spot_light_cfg.beamwidth_deg),
            min_range_m=float(spot_light_cfg.min_range_m),
            max_range_m=float(spot_light_cfg.max_range_m),
            source_canvas_resolution=_source_canvas_resolution(),
        )
        if (
            selected_article_location in active_article_reticle_slots
            and selected_article_status == "ACTIVE"
        ):
            selected_article_offset_mm = get_selected_article_reticle_offset_mm(
                spot_light_cfg,
                selected_article_location,
            )
            if selected_article_offset_mm is not None:
                window.draw_article_activation_reticle(
                    frame,
                    source_resolution=source_frame_resolution,
                    camera_offset_mm=get_camera_offset_mm(camera_geometry_cfg, active_camera_key),
                    article_offset_mm=selected_article_offset_mm,
                    range_m=current_lrf_range_m if current_lrf_range_m > 0.0 else 5000.0,
                    diameter_deg=4.0,
                )
        graticule_spotlight_ms = (time.perf_counter() - graticule_spotlight_t0) * 1000.0
        graticule_horizon_t0 = time.perf_counter()
        window.draw_artificial_horizon(
            frame,
            roll_deg=_first_numeric_path(imu_snapshot, "pure_ins.angles_deg.0", "nav_para1.euler_deg.0", "roll", default=0.0),
            pitch_deg=_first_numeric_path(imu_snapshot, "pure_ins.angles_deg.1", "nav_para1.euler_deg.1", "pitch", default=0.0),
            mount_yaw_deg=float(tracker_cfg.mount_yaw_deg),
            mount_pitch_deg=float(tracker_cfg.mount_pitch_deg),
            pan_deg=float(pan_display),
            tilt_deg=float(tilt_display),
            source_resolution=source_frame_resolution,
        )
        graticule_horizon_ms = (time.perf_counter() - graticule_horizon_t0) * 1000.0
        if mouse_bindings_enabled and not tracker_overlay_drawn:
            graticule_tooltip_t0 = time.perf_counter()
            tooltip_camera_key = _coordinate_camera_key()
            frame = window.draw_hover_pan_tilt_tooltip(
                frame,
                tracker_snapshot=tracker_snapshot,
                camera_key=tooltip_camera_key,
                source_resolution=source_frame_resolution,
                source_canvas_resolution=_source_canvas_resolution(),
            )
            graticule_tooltip_ms = (time.perf_counter() - graticule_tooltip_t0) * 1000.0
        graticule_ms = (time.perf_counter() - graticule_t0) * 1000.0

        hud_now = datetime.now(ist_tz)
        current_clock_second = int(hud_now.timestamp())
        if current_clock_second != cached_hud_clock_second:
            cached_hud_clock_second = current_clock_second
            cached_hud_date = hud_now.strftime("%d-%m-%Y")
            cached_hud_time = hud_now.strftime("%H:%M:%S IST")
        if (current_time - last_hud_fps_update) >= 0.25:
            cached_hud_fps_text = f"{fps:.2f}" if fps > 0 else "59.94"
            last_hud_fps_update = current_time
        lat_deg = _first_numeric_path(imu_snapshot, "gps_para.wgs84.lat", "nav_para1.wgs84.lat", "lat", default=24.301990744848666)
        lon_deg = _first_numeric_path(imu_snapshot, "gps_para.wgs84.lon", "nav_para1.wgs84.lon", "lon", default=66.39360716205029)
        roll_deg = _first_numeric_path(imu_snapshot, "pure_ins.angles_deg.0", "nav_para1.euler_deg.0", "roll", default=0.8)
        pitch_deg = _first_numeric_path(imu_snapshot, "pure_ins.angles_deg.1", "nav_para1.euler_deg.1", "pitch", default=-0.3)
        yaw_deg = _first_numeric_path(imu_snapshot, "pure_ins.angles_deg.2", "nav_para1.euler_deg.2", "heading", default=10.0)
        cog_deg = _first_numeric_path(imu_snapshot, "gps_para.cog_deg", "cog", default=10.0)
        sog_value = _first_numeric_path(imu_snapshot, "gps_para.sog_kn", "sog", default=15.0)
        if abs(lat_deg) < 1e-9:
            lat_deg = 24.301990744848666
        if abs(lon_deg) < 1e-9:
            lon_deg = 66.39360716205029
        if abs(roll_deg) < 1e-9:
            roll_deg = 0.8
        if abs(pitch_deg) < 1e-9:
            pitch_deg = -0.3
        if abs(yaw_deg) < 1e-9:
            yaw_deg = 10.0
        if abs(cog_deg) < 1e-9:
            cog_deg = 10.0
        if abs(sog_value) < 1e-9:
            sog_value = 15.0
        imu_hud_primary = _build_imu_hud_section(imu_snapshot, app_config.imu_hud.primary)
        imu_hud_secondary = _build_imu_hud_section(imu_snapshot, app_config.imu_hud.secondary)
        cce_status = cce_status_receiver.get_snapshot() if cce_status_cfg.enabled else None
        cce_status_fresh = bool(
            cce_status_cfg.enabled
            and cce_status is not None
            and cce_status.is_fresh(
                now_ms=current_time * 1000.0,
                staleness_ms=cce_status_cfg.staleness_ms,
            )
        )
        article_statuses = _build_cce_article_statuses(cce_status, fresh=cce_status_fresh)
        bcu_statuses = _build_cce_bcu_statuses(cce_status, fresh=cce_status_fresh)
        bcu_request_active = bool(cce_status_fresh and cce_status is not None and cce_status.bcu_request)
        engagement_status, engagement_status_blink = _engagement_status_from_cce(
            cce_status,
            fresh=cce_status_fresh,
        )
        engagement_status_visible = (
            not engagement_status_blink
            or ((int(current_time * 1000.0) // 500) % 2 == 0)
        )
        selected_article_location = (
            str(cce_status.selected_article_location or "NONE").upper()
            if cce_status_fresh and cce_status is not None
            else "NONE"
        )
        selected_article_status = (
            str(cce_status.selected_article_status or "NONE").upper()
            if cce_status_fresh and cce_status is not None
            else "NONE"
        )
        if cce_status_fresh:
            active_article_reticle_slots.update(
                _articles_activated_from_avl(previous_cce_article_statuses, article_statuses)
            )
            active_article_reticle_slots.intersection_update(
                {
                    str(slot_label).upper()
                    for slot_label, slot_status in article_statuses.items()
                    if str(slot_status or "NONE").upper() == "ACTIVE"
                }
            )
            if _should_start_bcu_puncture_timer(
                previous_cce_article_statuses,
                article_statuses,
                previous_bcu_request=previous_cce_bcu_request,
                current_bcu_request=bcu_request_active,
            ):
                bcu_puncture_countdown_end_time = current_time + 27.0
            previous_cce_article_statuses = {key: str(value) for key, value in article_statuses.items()}
            previous_cce_bcu_request = bcu_request_active
        else:
            active_article_reticle_slots.clear()
        countdown_remaining_sec = 0.0
        if bcu_puncture_countdown_end_time is not None:
            countdown_remaining_sec = max(0.0, float(bcu_puncture_countdown_end_time) - current_time)
            if countdown_remaining_sec <= 0.0:
                bcu_puncture_countdown_end_time = None
        remote_tracking_active = bool(remote_tracker_overlay_available)
        local_tracking_active = bool(local_tracker.is_active())
        tracking_active = bool(local_tracking_active or remote_tracking_active)
        if local_tracking_active:
            hud_mode = "TRACKING-LOCAL"
        elif remote_tracking_active:
            hud_mode = "TRACKING-REMOTE"
        else:
            hud_mode = "SURVEILLANCE"
        tracking_status = "NA"
        tracking_profile = "--"
        drive_link_ok = bool(snapshot.updated_ms > 0 and (current_time * 1000.0 - float(snapshot.updated_ms)) <= 2000.0)
        wcs_link_ok = False
        cam_link_ok = bool(video is not None)
        tracker_mode_text = "TRACKING" if tracking_active else "OFF"
        if wcs_status_fresh and wcs_status is not None:
            tracking_status = _resolved_tracking_status_from_wcs(wcs_status)
            tracking_profile = str(getattr(wcs_status, "control_tracker_profile", "") or "--").upper()
            wcs_link_ok = _wcs_status_link_ok(wcs_status, fresh=wcs_status_fresh)
            drive_link_state_ok = _wcs_link_state_ok(wcs_status.links or {}, "drive_telemetry")
            if drive_link_state_ok is not None:
                drive_link_ok = drive_link_state_ok
        hud_source_label = get_display_source_label(
            current_source_label,
            current_source_path,
            tracker_snapshot,
            active_camera_key,
        )
        if is_sdi_source(current_source_label, current_source_path):
            hud_resolution = get_coordinate_resolution(
                current_source_label,
                current_source_path,
                tracker_snapshot,
                active_camera_key,
                source_frame_resolution if source_frame_resolution is not None else (frame.shape[1], frame.shape[0]),
            )
        else:
            hud_resolution = source_frame_resolution if source_frame_resolution is not None else (frame.shape[1], frame.shape[0])
        hud_data = {
            "range": f"{current_lrf_range_m:05.1f} m" if current_lrf_range_m > 0.0 else "---.- m",
            "azimuth": f"{heading_angle:05.1f}" + "\N{DEGREE SIGN}",
            "elevation": f"{tilt_display:+05.1f}" + "\N{DEGREE SIGN}",
            "fov": f"{display_fov_deg:.1f}" + "\N{DEGREE SIGN}",
            "mode": hud_mode,
            "tracking_status": tracking_status,
            "tracking_profile": tracking_profile,
            "gimbal_pan": f"{pan_display:05.1f}" + "\N{DEGREE SIGN}",
            "gimbal_tilt": f"{tilt_display:+05.1f}" + "\N{DEGREE SIGN}",
            "rate_pan": "0.00" + "\N{DEGREE SIGN}" + "/s",
            "rate_tilt": "0.00" + "\N{DEGREE SIGN}" + "/s",
            "tracker_mode": tracker_mode_text,
            "tracker_type": "CSRT" if local_tracking_active else format_tracker_type(getattr(tracker_snapshot, "track_type", 0)),
            "tracker_detn": "LOCAL" if local_tracking_active else format_detection_mode(getattr(tracker_snapshot, "detection_mode", 0)),
            "article_statuses": article_statuses,
            "bcu_statuses": bcu_statuses,
            "ulm_enabled": {
                config_key: bool(getattr(ulm_cfg, attr_name))
                for attr_name, config_key in ULM_TIER_VISIBILITY_KEYS
            },
            "bcu_request_active": bcu_request_active,
            "bcu_request_flash_period_ms": cce_status_cfg.bcu_request_flash_period_ms,
            "bcu_puncture_timer_active": bool(bcu_puncture_countdown_end_time is not None),
            "bcu_puncture_timer_remaining_sec": countdown_remaining_sec,
            "motion_roll": f"{roll_deg:+05.1f}" + "\N{DEGREE SIGN}",
            "motion_pitch": f"{pitch_deg:+05.1f}" + "\N{DEGREE SIGN}",
            "motion_yaw": f"{yaw_deg:+05.1f}" + "\N{DEGREE SIGN}",
            "nav_cog": f"{cog_deg:05.1f}" + "\N{DEGREE SIGN}",
            "nav_sog": f"{sog_value:04.1f}",
            "imu_hud_primary": imu_hud_primary,
            "imu_hud_secondary": imu_hud_secondary,
            "wsds_wind_spd": "--",
            "wsds_wind_dir": "--",
            "video_src": hud_source_label,
            "skr_tgt_spd": skr_tgt_spd,
            "skr_chase": skr_chase,
            "skr_heat_fil": skr_heat_fil,
            "tgt_vel_hor": tgt_vel_hor,
            "tgt_vel_ver": tgt_vel_ver,
            "tgt_vel_slip": window.get_tracker_slip_display(),
            "engagement_status": engagement_status,
            "launch_status": launch_status,
            "combat_glyph_active": str(engagement_status).upper() == "CMBT" and not engagement_status_blink,
            "fps": cached_hud_fps_text,
            "res": f"{int(hud_resolution[0])}x{int(hud_resolution[1])}",
            "date": cached_hud_date,
            "time": cached_hud_time,
            "link_wcs": wcs_link_ok,
            "link_lcs": drive_link_ok,
            "link_cam": cam_link_ok,
        }
        hud_panels_t0 = time.perf_counter()
        window.draw_hud_panels(frame, hud_data)
        hud_panels_ms = (time.perf_counter() - hud_panels_t0) * 1000.0
        led_total = max(0, int(missile_manager.led_total))
        if led_total > 0:
            led_width = 7
            led_height = 20
            led_spacing = 3
            led_bar_width = led_total * led_width + max(0, led_total - 1) * led_spacing
            led_bar_x = max(22, (frame.shape[1] - led_bar_width) // 2)
            pan_tape_y = int(round(frame.shape[0] * (815.0 / 1024.0)))
            pan_tick_length = max(12, int(round(frame.shape[0] * (18.0 / 1024.0))))
            pan_bottom_edge = pan_tape_y + pan_tick_length
            bottom_hud_top = frame.shape[0] - max(104, int(round(frame.shape[0] * (132.0 / 1024.0))))
            gap_pad = max(4, int(round(frame.shape[0] * (8.0 / 1024.0))))
            window.draw_gap_status_indicators(
                frame,
                y_top=pan_bottom_edge + gap_pad,
                y_bottom=bottom_hud_top,
                left_text=hud_data["engagement_status"],
                left_ok=str(hud_data["engagement_status"]).upper() == "CMBT",
                left_visible=engagement_status_visible,
                right_text=hud_data["launch_status"],
                right_ok=str(hud_data["launch_status"]).upper() == "ARMD",
            )
        notice_y = 230 if current_time < grid_notice_until else 182
        notice_visible = current_time < source_notice_until
        banner_center = (frame.shape[1] // 2, notice_y)
        if current_time < source_notice_until:
            frame = window.draw_status_banner(
                frame,
                source_notice_text,
                blink=False,
                font_scale=1.2,
                thickness=3,
                center=banner_center,
                text_color=(0, 220, 255),
            )
        if video is None:
            frame = window.draw_status_banner(
                frame,
                "VIDEO UNAVAILABLE",
                blink=True,
                font_scale=1.2,
                thickness=3,
                center=(frame.shape[1] // 2, notice_y + (48 if notice_visible else 0)),
                text_color=(255, 255, 255),
            )
        manual_track_draw_ms = 0.0
        if manual_track_selection["armed"]:
            manual_track_t0 = time.perf_counter()
            selection_mode = str(manual_track_selection.get("mode") or "").strip().lower()
            if selection_mode == "slew_point":
                frame = window.draw_point_designation_overlay(
                    frame,
                    current_point=manual_track_selection["current"],
                    source_resolution=source_frame_resolution,
                    prompt_text="Move cursor and left click to send one slew command. Esc cancels",
                )
            else:
                frame = window.draw_manual_track_selection(
                    frame,
                    start_point=manual_track_selection["start"],
                    current_point=manual_track_selection["current"],
                    source_resolution=source_frame_resolution,
                    prompt_text="Left click to anchor, move mouse, left click to confirm. Esc cancels",
                )
            manual_track_draw_ms = (time.perf_counter() - manual_track_t0) * 1000.0
        context_menu_t0 = time.perf_counter()
        context_menu.draw(
            frame,
            available_sources,
            window.graticule_modes,
            show_button=True,
        )
        context_menu_ms = (time.perf_counter() - context_menu_t0) * 1000.0
        present_t0 = time.perf_counter()
        window.show_frame(frame)
        loop_end_time = time.perf_counter()
        present_ms = (loop_end_time - present_t0) * 1000.0
        total_ms = (loop_end_time - frame_loop_t0) * 1000.0
        frame_end_wall_time = time.time()
        delta = frame_end_wall_time - window.last_time
        fps = 1.0 / delta if delta > 0 else 0.0
        window.last_time = frame_end_wall_time
        window.log_perf_sample(
            decode_ms=decode_ms,
            state_ms=state_ms,
            overlay_ms=overlay_ms,
            graticule_ms=graticule_ms,
            overlay_tracker_ms=overlay_tracker_ms,
            overlay_publish_ms=overlay_publish_ms,
            graticule_tapes_ms=graticule_tapes_ms,
            graticule_center_ms=graticule_center_ms,
            graticule_spotlight_ms=graticule_spotlight_ms,
            graticule_horizon_ms=graticule_horizon_ms,
            graticule_tooltip_ms=graticule_tooltip_ms,
            prepare_frame_ms=prepare_frame_ms,
            hud_panels_ms=hud_panels_ms,
            context_menu_ms=context_menu_ms,
            manual_track_draw_ms=manual_track_draw_ms,
            ui_ms=ui_ms,
            total_ms=total_ms,
            present_ms=present_ms,
            fps=fps,
        )

        if should_quit:
            break
        if cv2.getWindowProperty(window.window_name, cv2.WND_PROP_VISIBLE) < 1:
            break

    telemetry.stop()
    drive_telemetry.stop()
    imu_telemetry.stop()
    if wcs_status_cfg.enabled:
        wcs_status_receiver.stop()
    if cce_status_cfg.enabled:
        cce_status_receiver.stop()
    if adsb_tracker is not None:
        adsb_tracker.stop()
    external_track.close()
    tracker_telemetry_publisher.close()
    panel_io.stop()
    joystick_drop.stop()
    local_tracker.shutdown()
    if video is not None:
        video.release()
    retire_other_open_attempts(-1)
    window.destroy_window()


if __name__ == "__main__":
    main()
