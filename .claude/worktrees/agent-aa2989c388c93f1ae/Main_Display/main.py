import configparser
import os
import platform
import time
import numpy as np
import queue
import threading
from datetime import datetime, timezone
from pathlib import Path

_CONFIG_PATH = Path(__file__).resolve().parent / "config.ini"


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
    DriveMulticastTelemetryReceiver,
    ImuMulticastReceiver,
)
from modules.panel_io import PanelIoController
from modules.tracker_telemetry_publisher import TrackerTelemetryPublisher
from modules.tracker_motion_estimator import TrackerMotionEstimator


GBUTTON1_ID = 82
GBUTTON1_LED_ID = 88
GBUTTON3_ID = 84
GBUTTON3_LED_ID = 90
SOURCE_NOTICE_SEC = 2.0
KEY_F1_CODES = {7340032, 0x700000, 65470}
KEY_F3_CODES = {7471104, 0x720000, 65472}
KEY_MENU_CODES = {ord("m"), ord("M"), 121}

TRACK_CAMERA_NAMES = {
    1: "THERMAL",
    2: "LOW LIGHT",
    3: "DAY",
}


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
    label = str(source_label or "").strip().upper()
    if label == "SDI":
        return True
    if isinstance(source_path, str) and source_path.startswith("/dev/video"):
        return True
    return False


def is_rtsp_source(source_path):
    return isinstance(source_path, str) and source_path.lower().startswith("rtsp://")


def open_video_source(source_path, source_label):
    return VideoManager(
        source_path,
        name=source_label,
        low_latency=is_rtsp_source(source_path),
        buffer_size=1,
        drain_grabs=4,
        threaded=True,
        grab_latest=True,
        open_timeout_sec=2.5,
        frame_timeout_sec=2.0,
    )


def make_source_key(source):
    return f"{source.label}|{source.target!r}"


def build_video_unavailable_frame(width, height, title, detail_lines):
    background_path = Path(__file__).resolve().parent / "modules" / "background.png"
    frame = None
    try:
        background = cv2.imread(str(background_path), cv2.IMREAD_COLOR)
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
    app_config = load_app_config()
    window_cfg = app_config.window
    tracker_cfg = app_config.tracker
    video_cfg = app_config.video
    missile_cfg = app_config.missile
    camera_telem_cfg = app_config.camera_telemetry
    drive_telem_cfg = app_config.drive_telemetry
    imu_telem_cfg = app_config.imu_telemetry
    external_track_cfg = app_config.external_track
    tracker_telem_pub_cfg = app_config.tracker_telemetry_publish

    configured_sources = load_configured_sources(video_cfg)
    available_sources = tuple(configured_sources)
    pending_internal_default = default_source_prefers_internal(video_cfg)
    if pending_internal_default:
        current_source_index = -1
        current_source_label = "Searching internal camera..."
        current_source_path = None
    else:
        current_source_index = resolve_default_source_index(available_sources, configured_sources, video_cfg)
        current_source = available_sources[current_source_index]
        current_source_label = current_source.label
        current_source_path = current_source.target
    local_source_scanner = LocalVideoSourceScanner() if pending_internal_default else None
    if local_source_scanner is not None:
        local_source_scanner.start()
    video = None

    if video is not None:
        cam_width, cam_height = video.get_resolution()
    else:
        cam_width = int(window_cfg.frame_width)
        cam_height = int(window_cfg.frame_height)

    window = WindowManager((cam_width, cam_height), "Scorpion Advanced - Crosshair", settings=window_cfg)
    mouse_bindings_enabled = bool(window_cfg.highgui_mouse_bindings)
    window.create_window()
    context_menu = ContextMenuManager()

    telemetry = CameraMulticastTelemetryReceiver(
        group_addr=camera_telem_cfg.group_ip,
        port=camera_telem_cfg.port,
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
    )
    imu_telemetry.start()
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
        enabled=tracker_telem_pub_cfg.enabled,
    )
    tracker_estimator = TrackerMotionEstimator()
    panel_io = PanelIoController()
    panel_io.start()

    missile_manager = MissileManager(settings=missile_cfg)
    missile_manager.missile_states = [0] * len(missile_manager.missile_states)
    missile_manager.led_active = 0
    missile_manager.led_running = False

    zero_datetime = datetime(1970, 1, 1, tzinfo=timezone.utc)
    last_gbutton1_pressed = False
    last_gbutton3_pressed = False
    video_failure_reported = False
    source_notice_text = current_source_label
    source_notice_until = time.time() + SOURCE_NOTICE_SEC
    grid_notice_text = ""
    grid_notice_until = 0.0
    video_open_attempts = {}
    retired_open_attempts = []
    source_retry_after = {}
    should_quit = False
    active_camera_key = resolve_active_camera_key(current_source_label, current_source_path)
    source_frame_resolution = (cam_width, cam_height)
    tracker_snapshot_for_actions = telemetry.get_tracker_snapshot()
    manual_track_selection = {
        "armed": False,
        "selecting": False,
        "start": None,
        "current": None,
    }

    def open_video_source_with_config(source_path, source_label):
        is_rtsp = is_rtsp_source(source_path)
        is_v4l2 = isinstance(source_path, str) and source_path.startswith("/dev/video")
        return VideoManager(
            source_path,
            name=source_label,
            low_latency=is_rtsp,
            buffer_size=1,
            drain_grabs=4,
            threaded=True,
            grab_latest=True,
            open_timeout_sec=float(video_cfg.open_timeout_sec),
            frame_timeout_sec=float(video_cfg.frame_timeout_sec),
            frozen_frame_timeout_sec=float(video_cfg.frozen_frame_timeout_sec) if is_v4l2 else 0.0,
            requested_width=int(video_cfg.v4l2_width) if is_v4l2 else 0,
            requested_height=int(video_cfg.v4l2_height) if is_v4l2 else 0,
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
        window.reset_dynamic_tracker_state()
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

    def request_quit():
        nonlocal should_quit
        should_quit = True

    def _clear_manual_track_selection():
        manual_track_selection["armed"] = False
        manual_track_selection["selecting"] = False
        manual_track_selection["start"] = None
        manual_track_selection["current"] = None

    def _manual_track_remote_resolution():
        reticle_x, reticle_y = get_reticle_center_for_camera(tracker_snapshot_for_actions, active_camera_key)
        return (
            max(1, reticle_x * 2) if reticle_x > 0 else source_frame_resolution[0],
            max(1, reticle_y * 2) if reticle_y > 0 else source_frame_resolution[1],
        )

    def _finalize_manual_track_selection():
        nonlocal source_notice_text, source_notice_until

        cam_id = resolve_manual_track_cam_id(active_camera_key)
        start_point = manual_track_selection["start"]
        end_point = manual_track_selection["current"]
        _clear_manual_track_selection()

        if start_point is None or end_point is None:
            source_notice_text = "Manual track cancelled"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        remote_resolution = _manual_track_remote_resolution()
        remote_start = window.map_display_point_to_remote(
            display_x=int(start_point[0]),
            display_y=int(start_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=remote_resolution,
        )
        remote_end = window.map_display_point_to_remote(
            display_x=int(end_point[0]),
            display_y=int(end_point[1]),
            source_resolution=source_frame_resolution,
            remote_resolution=remote_resolution,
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
        if remote_w < 4 or remote_h < 4:
            source_notice_text = "Manual track failed: selection too small"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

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

        if external_track.send_start(cam_id, center_x, center_y, box=box_payload):
            source_notice_text = (
                f"Track start CAM {cam_id} C=({center_x}, {center_y}) "
                f"B=({remote_x1}, {remote_y1})-({remote_x2}, {remote_y2})"
            )
        else:
            source_notice_text = "Manual track failed: multicast send error"
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def request_trace_start(_anchor):
        nonlocal source_notice_text, source_notice_until

        if video is None:
            source_notice_text = "Manual track failed: no active video"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
            return

        manual_track_selection["armed"] = True
        manual_track_selection["selecting"] = False
        manual_track_selection["start"] = None
        manual_track_selection["current"] = None
        target_cam_id = resolve_manual_track_cam_id(active_camera_key)
        source_notice_text = (
            f"Manual track CAM {target_cam_id}: left click to anchor, move mouse, left click again to confirm"
        )
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def request_trace_drop():
        nonlocal source_notice_text, source_notice_until
        _clear_manual_track_selection()

        cam_id = resolve_manual_track_cam_id(active_camera_key)

        if external_track.send_drop(cam_id):
            source_notice_text = f"Track drop CAM {cam_id}"
        else:
            source_notice_text = "Drop track failed: multicast send error"
        source_notice_until = time.time() + SOURCE_NOTICE_SEC

    def handle_mouse(event, _x, _y, _flags, _param):
        if event == cv2.EVENT_MOUSEMOVE:
            window.update_mouse_position(int(_x), int(_y))
        elif event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MBUTTONDOWN):
            window.update_mouse_position(int(_x), int(_y))
        elif event == cv2.EVENT_MOUSEWHEEL:
            window.update_mouse_position(int(_x), int(_y))

        if manual_track_selection["armed"]:
            clamped_point = window.clamp_display_point_to_content(
                int(_x),
                int(_y),
                source_resolution=source_frame_resolution,
            )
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

        context_menu.handle_mouse(
            event,
            _x,
            _y,
            available_sources,
            current_source_index,
            window.graticule_modes,
            window.get_graticule_mode(),
            select_video_source,
            select_grid_mode,
            request_trace_start,
            request_trace_drop,
            request_quit,
        )

    window.set_mouse_callback(handle_mouse)

    while True:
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

        try:
            frame = video.read_frame() if video is not None else None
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
        window.refresh_display_geometry()
        frame = window.prepare_frame(frame)

        delta = current_time - window.last_time
        fps = 1.0 / delta if delta > 0 else 0.0
        window.last_time = current_time

        snapshot = drive_telemetry.get_snapshot()
        tracker_snapshot = telemetry.get_tracker_snapshot()
        tracker_snapshot = tracker_estimator.update(
            tracker_snapshot,
            now_ms=tracker_snapshot.updated_ms if tracker_snapshot.updated_ms > 0 else current_time * 1000.0,
        )
        tracker_snapshot.pan_deg = snapshot.pan_deg
        tracker_snapshot.tilt_deg = snapshot.tilt_deg
        tracker_snapshot_for_actions = tracker_snapshot
        active_camera_key = resolve_effective_camera_key(
            current_source_label,
            current_source_path,
            tracker_snapshot.track_cam_id,
            active_camera_key,
        )
        active_camera_fov_deg = get_active_camera_fov_deg(tracker_snapshot, active_camera_key)
        window.set_active_camera_fov(active_camera_fov_deg, source_resolution=source_frame_resolution)
        tracker_camera_key = track_cam_id_to_camera_key(tracker_snapshot.track_cam_id)
        pan_display = snapshot.pan_deg
        tilt_display = snapshot.tilt_deg
        if tracker_cfg.invert_pan_axis:
            pan_display = -pan_display
        if tracker_cfg.invert_tilt_axis:
            tilt_display = -tilt_display
        heading_angle = 0.0

        panel_snapshot = panel_io.snapshot()
        key = cv2.waitKeyEx(1)
        if key not in (-1, 255) and key >= 0x700000 and key not in KEY_F1_CODES and key not in KEY_F3_CODES:
            print(f"[INFO] Unmapped function key code: {key}")
        if key == 27 and manual_track_selection["armed"]:
            _clear_manual_track_selection()
            source_notice_text = "Manual track cancelled"
            source_notice_until = time.time() + SOURCE_NOTICE_SEC
        if key in (ord("q"), ord("Q")):
            should_quit = True
        if key in KEY_MENU_CODES:
            menu_anchor = (frame.shape[1] // 2 - 220, frame.shape[0] // 2 - 80)
            context_menu.toggle_menu(
                current_source_index,
                window.get_graticule_mode(),
                menu_anchor,
            )
        f1_pressed = key in KEY_F1_CODES
        f3_pressed = key in KEY_F3_CODES

        gbutton1 = panel_snapshot.inputs_by_id.get(GBUTTON1_ID)
        gbutton1_pressed = bool(gbutton1 and int(gbutton1.value) != 0)
        if (gbutton1_pressed and not last_gbutton1_pressed) or f1_pressed:
            window.toggle_graticule_mode()
            set_grid_notice(window.get_graticule_mode())
            panel_io.pulse_led(GBUTTON1_LED_ID, "GBUTTON1_LED", duration_ms=200)
        last_gbutton1_pressed = gbutton1_pressed

        gbutton3 = panel_snapshot.inputs_by_id.get(GBUTTON3_ID)
        gbutton3_pressed = bool(gbutton3 and int(gbutton3.value) != 0)
        if (gbutton3_pressed and not last_gbutton3_pressed) or f3_pressed:
            select_next_video_source()
            panel_io.pulse_led(GBUTTON3_LED_ID, "GBUTTON3_LED", duration_ms=200)
        last_gbutton3_pressed = gbutton3_pressed

        tracker_overlay_drawn = False
        if (
            tracker_snapshot.active
            or (
                tracker_snapshot.tracker_ret_x > 0
                and tracker_snapshot.tracker_ret_y > 0
                and tracker_snapshot.tracker_bb_w > 0
                and tracker_snapshot.tracker_bb_h > 0
            )
        ) and tracker_camera_key == active_camera_key:
            tracked_camera_name = TRACK_CAMERA_NAMES.get(tracker_snapshot.track_cam_id, f"CAM {tracker_snapshot.track_cam_id}")
            frame = window.draw_tracker_overlay(
                frame,
                tracker_snapshot=tracker_snapshot,
                source_resolution=source_frame_resolution,
                camera_name=tracked_camera_name,
                use_source_frame_mapping=is_sdi_source(current_source_label, current_source_path),
            )
            tracker_overlay_drawn = True
        elif tracker_camera_key != active_camera_key:
            window.reset_dynamic_tracker_state()

        if tracker_telem_pub_cfg.enabled and tracker_overlay_drawn:
            tracker_pan_offset_deg, tracker_tilt_offset_deg = window.get_tracker_publish_deg()
            tracker_snapshot.tracker_pan_offset_deg = 0.0 if tracker_pan_offset_deg is None else float(tracker_pan_offset_deg)
            tracker_snapshot.tracker_tilt_offset_deg = 0.0 if tracker_tilt_offset_deg is None else float(tracker_tilt_offset_deg)
            tracker_snapshot.pan_deg = tracker_snapshot.tracker_pan_offset_deg
            tracker_snapshot.tilt_deg = tracker_snapshot.tracker_tilt_offset_deg
            tracker_telemetry_publisher.publish(tracker_snapshot)

        window.draw_pan_graticule(frame, pan_display, source_resolution=source_frame_resolution)
        window.draw_tilt_graticule(frame, tilt_display, source_resolution=source_frame_resolution)
        window.draw_heading_graticule(frame, heading_angle)
        frame = window.draw_lrf_readout(frame, range_m=None)
        if current_time < grid_notice_until:
            frame = window.draw_status_banner(
                frame,
                grid_notice_text,
                blink=False,
                font_scale=0.8,
                thickness=2,
                center=(frame.shape[1] // 2, 182),
            )
        window.draw_graticule(frame, source_resolution=source_frame_resolution)
        if mouse_bindings_enabled and not tracker_overlay_drawn:
            frame = window.draw_hover_pan_tilt_tooltip(
                frame,
                tracker_snapshot=tracker_snapshot,
                camera_key=active_camera_key,
                source_resolution=source_frame_resolution,
            )

        frame = window.draw_navigation_block(
            frame,
            lat=0.0,
            lon=0.0,
            cog=0.0,
            sog=0.0,
            alt=0.0,
            accuracy=0.0,
            utc_datetime=zero_datetime,
            satellites_used=0,
        )

        frame = window.show_fps(frame, fps, source_label=current_source_label)
        missile_manager.draw_missiles(frame)
        missile_manager.draw_led_bar(frame)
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
        if manual_track_selection["armed"]:
            frame = window.draw_manual_track_selection(
                frame,
                start_point=manual_track_selection["start"],
                current_point=manual_track_selection["current"],
                source_resolution=source_frame_resolution,
                prompt_text="Left click to anchor, move mouse, left click to confirm. Esc cancels",
            )
        context_menu.draw(
            frame,
            available_sources,
            window.graticule_modes,
            show_button=True,
        )
        window.show_frame(frame)

        if should_quit:
            break
        if cv2.getWindowProperty(window.window_name, cv2.WND_PROP_VISIBLE) < 1:
            break

    telemetry.stop()
    drive_telemetry.stop()
    imu_telemetry.stop()
    external_track.close()
    tracker_telemetry_publisher.close()
    panel_io.stop()
    if video is not None:
        video.release()
    retire_other_open_attempts(-1)
    window.destroy_window()


if __name__ == "__main__":
    main()
