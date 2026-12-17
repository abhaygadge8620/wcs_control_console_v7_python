import cv2
import os
from collections import deque
import numpy as np
import datetime
import time
import platform
import math
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from typing import Any, Optional, Sequence, Tuple
import ctypes
from ctypes import wintypes
try:
    from PIL import ImageFont, ImageDraw, Image
    PIL_AVAILABLE = True
except Exception:
    ImageFont = None
    ImageDraw = None
    Image = None
    PIL_AVAILABLE = False
try:
    from screeninfo import get_monitors
except Exception:
    get_monitors = None

IS_LINUX = platform.system().lower() == "linux"

if not IS_LINUX:
    try:
        import pygetwindow as gw
    except Exception:
        gw = None
else:
    gw = None

if platform.system().lower() == "windows":
    try:
        _gdi32 = ctypes.WinDLL("gdi32")
        _user32 = ctypes.WinDLL("user32")
    except Exception:
        _gdi32 = None
        _user32 = None
else:
    _gdi32 = None
    _user32 = None

from modules.config_loader import WindowSettings
from modules.logger import console_debug_print, get_logger
from modules.multicast_telemetry import TrackerTelemetrySnapshot
from modules.tracker_measurement import (
    TrackerMeasurementState,
    TrackerOutputSettings,
    shape_tracker_measurement,
)


tracker_measurement_log = get_logger("tracker_measurement")


# deprecated due to significant performace hit
# def put_unicode_text(img, text, position, font_path, font_size, color=(255, 255, 255)):
#     """Draw Unicode text on OpenCV BGR frame using PIL."""
#     img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
#     draw = ImageDraw.Draw(img_pil)
#     try:
#         font = ImageFont.truetype(font_path, font_size)
#     except IOError:
#         print(f"[ERROR] Font not found: {font_path}")
#         return img
#     draw.text(position, text, font=font, fill=color)
#     return cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)


class WindowManager:
    def __init__(
        self,
        cam_resolution,
        window_name="Webcam Viewer",
        settings: Optional[WindowSettings] = None,
        tracker_output_settings: Optional[TrackerOutputSettings] = None,
    ):
        self.window_name = window_name
        self.fullscreen = False
        self._settings = settings or WindowSettings()

        modes: Sequence[str] = list(self._settings.graticule_modes)
        if not modes:
            modes = list(WindowSettings().graticule_modes)
        self.graticule_modes = list(modes)

        default_mode = self._settings.default_graticule_mode
        if default_mode in self.graticule_modes:
            self.current_mode_index = self.graticule_modes.index(default_mode)
        else:
            self.current_mode_index = len(self.graticule_modes) - 1

        self.last_time = time.time()  # for FPS counting
        self.cam_resolution = tuple(cam_resolution)

        # camera params
        self.frame_width = self._settings.frame_width
        self.frame_height = self._settings.frame_height
        self._default_fov_h = float(self._settings.fov_horizontal)
        self._default_fov_v = float(self._settings.fov_vertical)
        self.FOV_H = self._default_fov_h  # horizontal field of view in degrees
        self.FOV_V = self._default_fov_v  # vertical field of view in degrees
        self.display_width = self.frame_width
        self.display_height = self.frame_height
        self.status_blink_hz = self._settings.status_blink_hz
        self.show_tracker_telemetry = bool(self._settings.show_tracker_telemetry)
        self.show_imu_gps = bool(self._settings.show_imu_gps)
        self._artificial_horizon_enabled = bool(getattr(self._settings, "artificial_horizon_enabled", False))
        self._star_field_enabled = bool(getattr(self._settings, "star_field_enabled", False))
        self._adsb_overlay_enabled = bool(getattr(self._settings, "adsb_overlay_enabled", False))
        self._adsb_cue_overlay_enabled = bool(getattr(self._settings, "adsb_cue_overlay_enabled", True))
        self._spotlight_enabled_articles = set()
        self.hud_adaptive_text_contrast = bool(self._settings.hud_adaptive_text_contrast)
        self.hud_text_outline_enabled = bool(getattr(self._settings, "hud_text_outline_enabled", False))
        self.highgui_mouse_bindings = bool(self._settings.highgui_mouse_bindings)
        self._tracker_output_settings = tracker_output_settings or TrackerOutputSettings()
        # Overlay-only raw tracker angle. Do not publish directly to WCS.
        self._tracker_pan_overlay_raw_deg: Optional[float] = None
        # Overlay-only raw tracker angle. Do not publish directly to WCS.
        self._tracker_tilt_overlay_raw_deg: Optional[float] = None
        self._tracker_pan_publish_deg: Optional[float] = None
        self._tracker_tilt_publish_deg: Optional[float] = None
        self._tracker_measurement_state = TrackerMeasurementState()
        self._tracker_publish_metadata = {}
        slip_period_ms = max(1, int(self._tracker_output_settings.publish_period_ms))
        self._tracker_slip_window_size = max(1, int(round(500.0 / float(slip_period_ms))))
        self._tracker_pan_slip_history = deque(maxlen=self._tracker_slip_window_size)
        self._tracker_tilt_slip_history = deque(maxlen=self._tracker_slip_window_size)
        self._mouse_display_x: Optional[int] = None
        self._mouse_display_y: Optional[int] = None
        repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self._repo_root = repo_root
        self._hud_font_paths = {
            "brand": os.path.join(repo_root, "assets", "fonts", "Astera", "ASTERA v2.ttf"),
            "label": os.path.join(repo_root, "assets", "fonts", "Inter", "static", "Inter_18pt-Medium.ttf"),
            "label_fallback": os.path.join(repo_root, "assets", "fonts", "Inter", "static", "Inter_18pt-Regular.ttf"),
            "numeric": os.path.join(repo_root, "assets", "fonts", "JetBrains_Mono", "static", "JetBrainsMono-Medium.ttf"),
            "numeric_fallback": os.path.join(repo_root, "assets", "fonts", "JetBrains_Mono", "static", "JetBrainsMono-Regular.ttf"),
        }
        self._combat_glyph_paths = {
            "igla-s": os.path.join(repo_root, "assets", "igla-s.png"),
            "jf17": os.path.join(repo_root, "assets", "jf17.png"),
            "burraq": os.path.join(repo_root, "assets", "burraq.png"),
        }
        self._combat_glyph_cache = {}
        self._hud_font_cache = {}
        self._hud_text_bitmap_cache = {}
        self._hud_text_patch_cache = {}
        self._hud_static_overlay_cache = None
        self._hud_static_overlay_key = None
        self._tracking_box_helper_overlay_cache = None
        self._tracking_box_helper_overlay_key = None
        self._hud_dynamic_overlay_cache = None
        self._hud_dynamic_overlay_key = None
        self._hud_dynamic_fast_overlay_cache = None
        self._hud_dynamic_fast_overlay_key = None
        self._hud_ulm_overlay_cache = {}
        self._ulm_svg_template_path = os.path.join(repo_root, "assets", "ulm.svg")
        self._inkscape_cli = shutil.which("inkscape.com") or shutil.which("inkscape")
        self._hud_perf_last_static_ms = 0.0
        self._hud_perf_last_dynamic_ms = 0.0
        self._hud_perf_last_static_build_ms = 0.0
        self._hud_perf_last_static_blit_ms = 0.0
        self._hud_perf_last_dynamic_build_ms = 0.0
        self._hud_perf_last_dynamic_blit_ms = 0.0
        self._hud_perf_last_dynamic_main_ms = 0.0
        self._hud_perf_last_dynamic_fast_ms = 0.0
        self._hud_perf_last_regions_ms = {
            "static_brand_ms": 0.0,
            "static_left_labels_ms": 0.0,
            "static_bottom_titles_ms": 0.0,
            "static_lines_ms": 0.0,
            "dyn_left_values_ms": 0.0,
            "dyn_bcu_ms": 0.0,
            "dyn_ulm_ms": 0.0,
            "dyn_skr_ms": 0.0,
            "dyn_tgt_vel_ms": 0.0,
            "dyn_imu_primary_ms": 0.0,
            "dyn_imu_secondary_ms": 0.0,
            "dyn_wsds_ms": 0.0,
            "dyn_video_ms": 0.0,
            "fast_fps_ms": 0.0,
            "fast_datetime_ms": 0.0,
            "fast_link_ms": 0.0,
        }
        self._hud_perf_last_ulm_metrics = {
            "ulm_patch_w_px": 0.0,
            "ulm_patch_h_px": 0.0,
            "ulm_alpha_nz_kpx": 0.0,
            "ulm_alpha_opaque_kpx": 0.0,
            "ulm_alpha_partial_kpx": 0.0,
        }
        self._hud_perf_last_prep_ms = {
            "prep_resize_ms": 0.0,
            "prep_clear_ms": 0.0,
            "prep_copy_ms": 0.0,
            "prep_alloc_ms": 0.0,
        }
        self._hud_perf_log_last_time = time.perf_counter()
        self._display_geometry_last_refresh = 0.0
        self._display_geometry_refresh_interval_sec = 0.25
        self._prepare_frame_layout = None
        self._prepare_frame_canvas = None
        self._prepare_frame_resized = None
        self._hud_perf_log_accum = {
            "decode_ms": 0.0,
            "state_ms": 0.0,
            "overlay_ms": 0.0,
            "graticule_ms": 0.0,
            "overlay_tracker_ms": 0.0,
            "overlay_publish_ms": 0.0,
            "graticule_tapes_ms": 0.0,
            "graticule_center_ms": 0.0,
            "graticule_spotlight_ms": 0.0,
            "graticule_horizon_ms": 0.0,
            "graticule_tooltip_ms": 0.0,
            "prepare_frame_ms": 0.0,
            "hud_panels_ms": 0.0,
            "context_menu_ms": 0.0,
            "manual_track_draw_ms": 0.0,
            "ui_ms": 0.0,
            "static_build_ms": 0.0,
            "static_blit_ms": 0.0,
            "static_ms": 0.0,
            "dynamic_build_ms": 0.0,
            "dynamic_blit_ms": 0.0,
            "dynamic_ms": 0.0,
            "hud_dynamic_main_ms": 0.0,
            "hud_dynamic_fast_ms": 0.0,
            "static_brand_ms": 0.0,
            "static_left_labels_ms": 0.0,
            "static_bottom_titles_ms": 0.0,
            "static_lines_ms": 0.0,
            "dyn_left_values_ms": 0.0,
            "dyn_bcu_ms": 0.0,
            "dyn_ulm_ms": 0.0,
            "dyn_skr_ms": 0.0,
            "dyn_tgt_vel_ms": 0.0,
            "dyn_imu_primary_ms": 0.0,
            "dyn_imu_secondary_ms": 0.0,
            "dyn_wsds_ms": 0.0,
            "dyn_video_ms": 0.0,
            "fast_fps_ms": 0.0,
            "fast_datetime_ms": 0.0,
            "fast_link_ms": 0.0,
            "ulm_patch_w_px": 0.0,
            "ulm_patch_h_px": 0.0,
            "ulm_alpha_nz_kpx": 0.0,
            "ulm_alpha_opaque_kpx": 0.0,
            "ulm_alpha_partial_kpx": 0.0,
            "prep_resize_ms": 0.0,
            "prep_clear_ms": 0.0,
            "prep_copy_ms": 0.0,
            "prep_alloc_ms": 0.0,
            "present_ms": 0.0,
            "total_ms": 0.0,
            "fps": 0.0,
            "count": 0,
        }
        self._hud_perf_fps_samples = []
        self._hud_palette = {
            "line_main": (185, 188, 184),
            "line_minor": (142, 147, 143),
            "line_major": (201, 204, 200),
            "text_primary": (230, 232, 230),
            "text_secondary": (168, 174, 170),
            "text_dim": (111, 118, 115),
            "box_stroke": (157, 161, 157),
            "box_fill": (8, 10, 11, 140),
            "panel_fill": (6, 8, 10, 115),
            "panel_border": (185, 188, 184),
            "divider": (185, 188, 184),
            "health": (95, 235, 95),
            "warning": (217, 68, 68),
            "standby": (80, 160, 255),
        }
        self._hud_freetype = {}
        self._windows_font_face = {
            "brand": "ASTERA",
            "label": "Inter",
            "numeric": "JetBrains Mono",
        }
        self._windows_private_font_loaded = {}
        if hasattr(cv2, "freetype") and hasattr(cv2.freetype, "createFreeType2"):
            for role, font_key in (("brand", "brand"), ("label", "label"), ("numeric", "numeric")):
                font_path = self._hud_font_paths.get(font_key)
                if not font_path or not os.path.exists(font_path):
                    continue
                try:
                    ft2 = cv2.freetype.createFreeType2()
                    ft2.loadFontData(fontFileName=font_path, id=0)
                    self._hud_freetype[role] = ft2
                except Exception:
                    self._hud_freetype = {}
                    break
        if _gdi32 is not None:
            for role, path in self._hud_font_paths.items():
                if role.endswith("_fallback"):
                    continue
                if os.path.exists(path):
                    try:
                        result = _gdi32.AddFontResourceExW(ctypes.c_wchar_p(path), 0x10, None)
                        self._windows_private_font_loaded[role] = bool(result)
                    except Exception:
                        self._windows_private_font_loaded[role] = False

    def reset_dynamic_tracker_state(self) -> None:
        self._tracker_pan_overlay_raw_deg = None
        self._tracker_tilt_overlay_raw_deg = None
        self._tracker_pan_publish_deg = None
        self._tracker_tilt_publish_deg = None
        self._tracker_measurement_state = TrackerMeasurementState()
        self._tracker_publish_metadata = {}
        self._tracker_pan_slip_history.clear()
        self._tracker_tilt_slip_history.clear()

    @staticmethod
    def _mean_or_none(values) -> Optional[float]:
        if not values:
            return None
        return float(sum(float(value) for value in values) / len(values))

    def get_tracker_slip_display(self) -> str:
        pan_avg = self._mean_or_none(self._tracker_pan_slip_history)
        tilt_avg = self._mean_or_none(self._tracker_tilt_slip_history)
        if pan_avg is None or tilt_avg is None:
            return "--/--"
        return f"{pan_avg:+0.1f}/{tilt_avg:+0.1f}" + "\N{DEGREE SIGN}"

    def get_tracker_motion_deg(self) -> Tuple[Optional[float], Optional[float]]:
        return self._tracker_pan_overlay_raw_deg, self._tracker_tilt_overlay_raw_deg

    def get_tracker_publish_deg(self) -> Tuple[Optional[float], Optional[float]]:
        return self._tracker_pan_publish_deg, self._tracker_tilt_publish_deg

    def get_tracker_publish_metadata(self) -> dict:
        metadata = dict(self._tracker_publish_metadata)
        age_ms = self.get_tracker_measurement_age_ms()
        if age_ms is not None:
            metadata["tracker_age_ms"] = age_ms
        return metadata

    def get_tracker_measurement_age_ms(self, now_monotonic: Optional[float] = None) -> Optional[int]:
        if self._tracker_measurement_state.last_valid_monotonic <= 0.0:
            return None
        if now_monotonic is None:
            now_monotonic = time.perf_counter()
        age_ms = max(0.0, (float(now_monotonic) - float(self._tracker_measurement_state.last_valid_monotonic)) * 1000.0)
        return int(round(age_ms))

    def should_publish_tracker_measurement(self, now_monotonic: Optional[float] = None) -> bool:
        if now_monotonic is None:
            now_monotonic = time.perf_counter()
        state = self._tracker_measurement_state
        cfg = self._tracker_output_settings
        previous_decision = str(state.last_publish_decision or "")
        if state.target_valid and state.last_valid_monotonic > 0.0:
            age_ms = (float(now_monotonic) - float(state.last_valid_monotonic)) * 1000.0
            if age_ms > max(0, int(cfg.stale_after_ms)):
                self.mark_tracker_measurement_lost(reason="stale")
                state = self._tracker_measurement_state
        if not state.target_valid and not bool(cfg.publish_when_lost):
            state.last_publish_decision = "suppressed:lost_disabled"
            if state.last_publish_decision != previous_decision:
                tracker_measurement_log.debug(
                    "tracker publish decision cam=%s track_cam_id=%s valid=%s status=%s decision=%s",
                    state.last_camera_key,
                    state.last_track_cam_id,
                    int(state.target_valid),
                    state.last_reason,
                    state.last_publish_decision,
                )
            return False
        if not state.target_valid and state.frame_counter <= 0 and state.last_valid_monotonic <= 0.0:
            state.last_publish_decision = "suppressed:no_measurement"
            if state.last_publish_decision != previous_decision:
                tracker_measurement_log.debug(
                    "tracker publish decision cam=%s track_cam_id=%s valid=%s status=%s decision=%s",
                    state.last_camera_key,
                    state.last_track_cam_id,
                    int(state.target_valid),
                    state.last_reason,
                    state.last_publish_decision,
                )
            return False
        self._tracker_measurement_state.last_publish_monotonic = float(now_monotonic)
        self._tracker_measurement_state.last_publish_decision = (
            f"submit:{'valid' if state.target_valid else 'lost'}"
        )
        if state.last_publish_decision != previous_decision:
            tracker_measurement_log.debug(
                "tracker publish decision cam=%s track_cam_id=%s valid=%s status=%s decision=%s",
                state.last_camera_key,
                state.last_track_cam_id,
                int(state.target_valid),
                state.last_reason,
                state.last_publish_decision,
            )
        return True

    @staticmethod
    def _floats_differ(lhs: float, rhs: float, tolerance: float = 1e-6) -> bool:
        return abs(float(lhs) - float(rhs)) > float(tolerance)

    def _reset_tracker_measurement_if_context_changed(
        self,
        *,
        camera_key: str,
        track_cam_id: int,
        frame_width: int,
        frame_height: int,
        hfov_deg: float,
        vfov_deg: float,
    ) -> None:
        state = self._tracker_measurement_state
        if state.frame_counter <= 0 and state.last_valid_monotonic <= 0.0 and not state.target_valid:
            return
        if (
            state.last_camera_key == str(camera_key or "")
            and int(state.last_track_cam_id) == int(track_cam_id)
            and state.last_frame_size == (int(frame_width), int(frame_height))
            and not self._floats_differ(state.last_hfov_deg, hfov_deg)
            and not self._floats_differ(state.last_vfov_deg, vfov_deg)
        ):
            return
        tracker_measurement_log.debug(
            "tracker measurement reset context_change cam=%s->%s track_cam_id=%s->%s frame=%sx%s->%sx%s hfov=%.3f->%.3f vfov=%.3f->%.3f",
            state.last_camera_key,
            camera_key,
            state.last_track_cam_id,
            track_cam_id,
            state.last_frame_size[0],
            state.last_frame_size[1],
            frame_width,
            frame_height,
            state.last_hfov_deg,
            hfov_deg,
            state.last_vfov_deg,
            vfov_deg,
        )
        self.reset_dynamic_tracker_state()

    def mark_tracker_measurement_lost(
        self,
        *,
        reason: str,
        camera_key: Optional[str] = None,
        track_cam_id: Optional[int] = None,
        frame_width: Optional[int] = None,
        frame_height: Optional[int] = None,
        hfov_deg: Optional[float] = None,
        vfov_deg: Optional[float] = None,
    ) -> None:
        now_monotonic = time.perf_counter()
        state = self._tracker_measurement_state
        normalized_reason = str(reason or "lost")
        was_valid = bool(state.target_valid)
        repeated_reason = (not was_valid) and state.last_reason == normalized_reason
        state.target_valid = False
        if not repeated_reason:
            state.lost_counter += 1
        state.last_reason = normalized_reason
        state.last_pan_error_deg = None
        state.last_tilt_error_deg = None
        state.pan_error_filt_deg = 0.0
        state.tilt_error_filt_deg = 0.0
        state.last_publish_pan_error_deg = 0.0
        state.last_publish_tilt_error_deg = 0.0
        state.last_measurement_monotonic = 0.0
        state.one_euro_pan_deg = None
        state.one_euro_tilt_deg = None
        state.one_euro_pan_derivative = 0.0
        state.one_euro_tilt_derivative = 0.0
        state.last_result = None
        state.last_publish_decision = f"lost:{normalized_reason}"
        self._tracker_pan_slip_history.clear()
        self._tracker_tilt_slip_history.clear()
        if camera_key is not None:
            state.last_camera_key = str(camera_key or "")
        if track_cam_id is not None:
            state.last_track_cam_id = int(track_cam_id)
        if frame_width is not None and frame_height is not None:
            state.last_frame_size = (int(frame_width), int(frame_height))
        if hfov_deg is not None:
            state.last_hfov_deg = float(hfov_deg)
        if vfov_deg is not None:
            state.last_vfov_deg = float(vfov_deg)
        self._tracker_pan_publish_deg = 0.0
        self._tracker_tilt_publish_deg = 0.0
        self._tracker_publish_metadata = {
            "tracker_valid": False,
            "tracker_status": state.last_reason,
            "tracker_frame_id": int(state.frame_counter),
            "tracker_age_ms": self.get_tracker_measurement_age_ms(now_monotonic),
            "tracker_camera_key": state.last_camera_key,
            "tracker_camera_id": int(state.last_track_cam_id),
            "tracker_hfov_deg": float(state.last_hfov_deg),
            "tracker_vfov_deg": float(state.last_vfov_deg),
            "tracker_pixel_dx": float(state.last_pixel_dx),
            "tracker_pixel_dy": float(state.last_pixel_dy),
            "tracker_raw_pan_offset_deg": float(state.last_raw_pan_error_deg),
            "tracker_raw_tilt_offset_deg": float(state.last_raw_tilt_error_deg),
            "tracker_publish_reason": state.last_publish_decision,
        }
        if was_valid or not repeated_reason:
            tracker_measurement_log.debug(
                "tracker measurement lost cam=%s track_cam_id=%s frame=%sx%s hfov=%.3f vfov=%.3f age_ms=%s reason=%s",
                state.last_camera_key,
                state.last_track_cam_id,
                state.last_frame_size[0],
                state.last_frame_size[1],
                state.last_hfov_deg,
                state.last_vfov_deg,
                self._tracker_publish_metadata.get("tracker_age_ms"),
                state.last_reason,
            )

    def _update_tracker_publish_measurement(
        self,
        *,
        tracker_center_x: float,
        tracker_center_y: float,
        reticle_x: float,
        reticle_y: float,
        frame_width: int,
        frame_height: int,
        hfov_deg: float,
        camera_key: str,
        track_cam_id: int,
    ) -> None:
        if frame_width <= 0 or frame_height <= 0:
            self.mark_tracker_measurement_lost(
                reason="invalid_frame_size",
                camera_key=camera_key,
                track_cam_id=track_cam_id,
                frame_width=frame_width,
                frame_height=frame_height,
                hfov_deg=hfov_deg,
            )
            return
        horizontal_fov_deg, vertical_fov_deg = self._horizontal_fov_to_axes(
            horizontal_fov_deg=float(hfov_deg),
            source_resolution=(frame_width, frame_height),
        )
        if horizontal_fov_deg <= 0.0 or vertical_fov_deg <= 0.0:
            tracker_measurement_log.warning(
                "tracker measurement invalid_fov cam=%s track_cam_id=%s frame=%sx%s hfov=%.3f",
                camera_key,
                track_cam_id,
                frame_width,
                frame_height,
                hfov_deg,
            )
            self.mark_tracker_measurement_lost(
                reason="invalid_fov",
                camera_key=camera_key,
                track_cam_id=track_cam_id,
                frame_width=frame_width,
                frame_height=frame_height,
                hfov_deg=horizontal_fov_deg,
                vfov_deg=vertical_fov_deg,
            )
            return
        self._reset_tracker_measurement_if_context_changed(
            camera_key=camera_key,
            track_cam_id=track_cam_id,
            frame_width=frame_width,
            frame_height=frame_height,
            hfov_deg=horizontal_fov_deg,
            vfov_deg=vertical_fov_deg,
        )
        state = self._tracker_measurement_state
        state.frame_counter += 1
        state.last_camera_key = str(camera_key or "")
        state.last_track_cam_id = int(track_cam_id)
        state.last_frame_size = (int(frame_width), int(frame_height))
        state.last_hfov_deg = float(horizontal_fov_deg)
        state.last_vfov_deg = float(vertical_fov_deg)
        state.last_pixel_dx = float(tracker_center_x) - float(reticle_x)
        state.last_pixel_dy = float(tracker_center_y) - float(reticle_y)
        now_monotonic = time.perf_counter()
        dt_sec = None
        if state.last_measurement_monotonic > 0.0:
            dt_sec = max(1e-6, float(now_monotonic) - float(state.last_measurement_monotonic))

        result = shape_tracker_measurement(
            raw_pixel_dx=state.last_pixel_dx,
            raw_pixel_dy=state.last_pixel_dy,
            frame_width=int(frame_width),
            frame_height=int(frame_height),
            hfov_deg=float(horizontal_fov_deg),
            vfov_deg=float(vertical_fov_deg),
            previous_pan_error_deg=state.last_pan_error_deg,
            previous_tilt_error_deg=state.last_tilt_error_deg,
            config=self._tracker_output_settings,
            dt_sec=dt_sec,
            previous_pan_filtered_deg=state.one_euro_pan_deg,
            previous_tilt_filtered_deg=state.one_euro_tilt_deg,
            previous_pan_derivative_deg_per_sec=state.one_euro_pan_derivative,
            previous_tilt_derivative_deg_per_sec=state.one_euro_tilt_derivative,
        )
        state.last_result = result
        state.last_reason = result.reason
        state.last_raw_pan_error_deg = float(result.raw_pan_error_deg)
        state.last_raw_tilt_error_deg = float(result.raw_tilt_error_deg)
        state.last_measurement_monotonic = now_monotonic
        state.one_euro_pan_deg = float(result.pan_error_deg)
        state.one_euro_tilt_deg = float(result.tilt_error_deg)
        state.one_euro_pan_derivative = float(result.pan_filter_derivative_deg_per_sec)
        state.one_euro_tilt_derivative = float(result.tilt_filter_derivative_deg_per_sec)
        self._tracker_pan_publish_deg = float(result.pan_error_deg)
        self._tracker_tilt_publish_deg = float(result.tilt_error_deg)

        if not result.valid:
            self.mark_tracker_measurement_lost(
                reason=result.reason,
                camera_key=camera_key,
                track_cam_id=track_cam_id,
                frame_width=frame_width,
                frame_height=frame_height,
                hfov_deg=horizontal_fov_deg,
                vfov_deg=vertical_fov_deg,
            )
            return

        state.target_valid = True
        state.lost_counter = 0
        state.last_valid_monotonic = time.perf_counter()
        state.pan_error_filt_deg = float(result.pan_error_deg)
        state.tilt_error_filt_deg = float(result.tilt_error_deg)
        state.last_pan_error_deg = float(result.pan_error_deg)
        state.last_tilt_error_deg = float(result.tilt_error_deg)
        state.last_publish_pan_error_deg = float(result.pan_error_deg)
        state.last_publish_tilt_error_deg = float(result.tilt_error_deg)
        self._tracker_pan_slip_history.append(float(result.pan_error_deg))
        self._tracker_tilt_slip_history.append(float(result.tilt_error_deg))
        state.last_publish_decision = "ready:valid"
        self._tracker_publish_metadata = {
            "tracker_valid": True,
            "tracker_status": result.reason,
            "tracker_frame_id": int(state.frame_counter),
            "tracker_age_ms": 0,
            "tracker_camera_key": state.last_camera_key,
            "tracker_camera_id": int(state.last_track_cam_id),
            "tracker_hfov_deg": float(horizontal_fov_deg),
            "tracker_vfov_deg": float(vertical_fov_deg),
            "tracker_pixel_dx": float(result.pixel_dx),
            "tracker_pixel_dy": float(result.pixel_dy),
            "tracker_raw_pan_offset_deg": float(result.raw_pan_error_deg),
            "tracker_raw_tilt_offset_deg": float(result.raw_tilt_error_deg),
            "tracker_publish_reason": state.last_publish_decision,
        }
        tracker_measurement_log.debug(
            "tracker measurement cam=%s track_cam_id=%s frame=%sx%s hfov=%.3f vfov=%.3f center=(%.2f,%.2f) reticle=(%.2f,%.2f) pixel=(%.2f,%.2f) raw_deg=(%.4f,%.4f) filtered_deg=(%.4f,%.4f) publish_deg=(%.4f,%.4f) valid=1 reason=%s publish_decision=%s",
            state.last_camera_key,
            state.last_track_cam_id,
            frame_width,
            frame_height,
            horizontal_fov_deg,
            vertical_fov_deg,
            tracker_center_x,
            tracker_center_y,
            reticle_x,
            reticle_y,
            result.pixel_dx,
            result.pixel_dy,
            result.raw_pan_error_deg,
            result.raw_tilt_error_deg,
            state.pan_error_filt_deg,
            state.tilt_error_filt_deg,
            result.pan_error_deg,
            result.tilt_error_deg,
            result.reason,
            state.last_publish_decision,
        )

    def update_mouse_position(self, display_x: int, display_y: int) -> None:
        self._mouse_display_x = int(display_x)
        self._mouse_display_y = int(display_y)

    def clear_mouse_position(self) -> None:
        self._mouse_display_x = None
        self._mouse_display_y = None

    def get_hud_perf_ms(self) -> Tuple[float, float]:
        return float(self._hud_perf_last_static_ms), float(self._hud_perf_last_dynamic_ms)

    @staticmethod
    def _percentile(values, percentile: float) -> float:
        if not values:
            return 0.0
        ordered = sorted(float(value) for value in values)
        if len(ordered) == 1:
            return ordered[0]
        rank = (len(ordered) - 1) * max(0.0, min(100.0, float(percentile))) / 100.0
        lower = int(math.floor(rank))
        upper = int(math.ceil(rank))
        if lower == upper:
            return ordered[lower]
        weight = rank - lower
        return ordered[lower] * (1.0 - weight) + ordered[upper] * weight

    def log_perf_sample(
        self,
        *,
        decode_ms: float,
        state_ms: float,
        overlay_ms: float,
        graticule_ms: float,
        overlay_tracker_ms: float = 0.0,
        overlay_publish_ms: float = 0.0,
        graticule_tapes_ms: float = 0.0,
        graticule_center_ms: float = 0.0,
        graticule_spotlight_ms: float = 0.0,
        graticule_horizon_ms: float = 0.0,
        graticule_tooltip_ms: float = 0.0,
        prepare_frame_ms: float = 0.0,
        hud_panels_ms: float = 0.0,
        context_menu_ms: float = 0.0,
        manual_track_draw_ms: float = 0.0,
        ui_ms: float,
        total_ms: float,
        present_ms: float,
        fps: float,
    ) -> None:
        target_frame_ms = 20.0
        now = time.perf_counter()
        self._hud_perf_log_accum["decode_ms"] += float(decode_ms)
        self._hud_perf_log_accum["state_ms"] += float(state_ms)
        self._hud_perf_log_accum["overlay_ms"] += float(overlay_ms)
        self._hud_perf_log_accum["graticule_ms"] += float(graticule_ms)
        self._hud_perf_log_accum["overlay_tracker_ms"] += float(overlay_tracker_ms)
        self._hud_perf_log_accum["overlay_publish_ms"] += float(overlay_publish_ms)
        self._hud_perf_log_accum["graticule_tapes_ms"] += float(graticule_tapes_ms)
        self._hud_perf_log_accum["graticule_center_ms"] += float(graticule_center_ms)
        self._hud_perf_log_accum["graticule_spotlight_ms"] += float(graticule_spotlight_ms)
        self._hud_perf_log_accum["graticule_horizon_ms"] += float(graticule_horizon_ms)
        self._hud_perf_log_accum["graticule_tooltip_ms"] += float(graticule_tooltip_ms)
        self._hud_perf_log_accum["prepare_frame_ms"] += float(prepare_frame_ms)
        self._hud_perf_log_accum["hud_panels_ms"] += float(hud_panels_ms)
        self._hud_perf_log_accum["context_menu_ms"] += float(context_menu_ms)
        self._hud_perf_log_accum["manual_track_draw_ms"] += float(manual_track_draw_ms)
        self._hud_perf_log_accum["ui_ms"] += float(ui_ms)
        self._hud_perf_log_accum["static_build_ms"] += float(self._hud_perf_last_static_build_ms)
        self._hud_perf_log_accum["static_blit_ms"] += float(self._hud_perf_last_static_blit_ms)
        self._hud_perf_log_accum["static_ms"] += float(self._hud_perf_last_static_ms)
        self._hud_perf_log_accum["dynamic_build_ms"] += float(self._hud_perf_last_dynamic_build_ms)
        self._hud_perf_log_accum["dynamic_blit_ms"] += float(self._hud_perf_last_dynamic_blit_ms)
        self._hud_perf_log_accum["dynamic_ms"] += float(self._hud_perf_last_dynamic_ms)
        self._hud_perf_log_accum["hud_dynamic_main_ms"] += float(self._hud_perf_last_dynamic_main_ms)
        self._hud_perf_log_accum["hud_dynamic_fast_ms"] += float(self._hud_perf_last_dynamic_fast_ms)
        for perf_key, perf_value in self._hud_perf_last_regions_ms.items():
            self._hud_perf_log_accum[perf_key] += float(perf_value)
        for perf_key, perf_value in self._hud_perf_last_ulm_metrics.items():
            self._hud_perf_log_accum[perf_key] += float(perf_value)
        for perf_key, perf_value in self._hud_perf_last_prep_ms.items():
            self._hud_perf_log_accum[perf_key] += float(perf_value)
        self._hud_perf_log_accum["present_ms"] += float(present_ms)
        self._hud_perf_log_accum["total_ms"] += float(total_ms)
        self._hud_perf_log_accum["fps"] += float(fps)
        self._hud_perf_log_accum["count"] += 1
        self._hud_perf_fps_samples.append(float(fps))
        elapsed = now - self._hud_perf_log_last_time
        if elapsed < 2.0:
            return
        count = max(1, int(self._hud_perf_log_accum["count"]))
        fps_p0_1 = self._percentile(self._hud_perf_fps_samples, 0.1)
        fps_p01 = self._percentile(self._hud_perf_fps_samples, 1.0)
        fps_p50 = self._percentile(self._hud_perf_fps_samples, 50.0)
        fps_p90 = self._percentile(self._hud_perf_fps_samples, 90.0)
        total_avg_ms = self._hud_perf_log_accum["total_ms"] / count
        target_headroom_ms = target_frame_ms - total_avg_ms
        console_debug_print(
            "[PERF HUDv18] "
            f"decode={self._hud_perf_log_accum['decode_ms']/count:.2f}ms "
            f"state={self._hud_perf_log_accum['state_ms']/count:.2f}ms "
            f"prep={self._hud_perf_log_accum['prepare_frame_ms']/count:.2f}ms "
            f"prep_rsz={self._hud_perf_log_accum['prep_resize_ms']/count:.2f}ms "
            f"prep_clr={self._hud_perf_log_accum['prep_clear_ms']/count:.2f}ms "
            f"prep_cpy={self._hud_perf_log_accum['prep_copy_ms']/count:.2f}ms "
            f"prep_alloc={self._hud_perf_log_accum['prep_alloc_ms']/count:.2f}ms "
            f"overlay={self._hud_perf_log_accum['overlay_ms']/count:.2f}ms "
            f"ovl_trk={self._hud_perf_log_accum['overlay_tracker_ms']/count:.2f}ms "
            f"ovl_pub={self._hud_perf_log_accum['overlay_publish_ms']/count:.2f}ms "
            f"graticule={self._hud_perf_log_accum['graticule_ms']/count:.2f}ms "
            f"grat_tapes={self._hud_perf_log_accum['graticule_tapes_ms']/count:.2f}ms "
            f"grat_center={self._hud_perf_log_accum['graticule_center_ms']/count:.2f}ms "
            f"grat_spot={self._hud_perf_log_accum['graticule_spotlight_ms']/count:.2f}ms "
            f"grat_hz={self._hud_perf_log_accum['graticule_horizon_ms']/count:.2f}ms "
            f"grat_tip={self._hud_perf_log_accum['graticule_tooltip_ms']/count:.2f}ms "
            f"hud_panels={self._hud_perf_log_accum['hud_panels_ms']/count:.2f}ms "
            f"menu={self._hud_perf_log_accum['context_menu_ms']/count:.2f}ms "
            f"manual={self._hud_perf_log_accum['manual_track_draw_ms']/count:.2f}ms "
            f"ui={self._hud_perf_log_accum['ui_ms']/count:.2f}ms "
            f"hud_static_build={self._hud_perf_log_accum['static_build_ms']/count:.2f}ms "
            f"hud_static_blit={self._hud_perf_log_accum['static_blit_ms']/count:.2f}ms "
            f"hud_static={self._hud_perf_log_accum['static_ms']/count:.2f}ms "
            f"hud_s_brand={self._hud_perf_log_accum['static_brand_ms']/count:.2f}ms "
            f"hud_s_left={self._hud_perf_log_accum['static_left_labels_ms']/count:.2f}ms "
            f"hud_s_bottom={self._hud_perf_log_accum['static_bottom_titles_ms']/count:.2f}ms "
            f"hud_s_lines={self._hud_perf_log_accum['static_lines_ms']/count:.2f}ms "
            f"hud_dynamic_build={self._hud_perf_log_accum['dynamic_build_ms']/count:.2f}ms "
            f"hud_dynamic_blit={self._hud_perf_log_accum['dynamic_blit_ms']/count:.2f}ms "
            f"hud_dynamic={self._hud_perf_log_accum['dynamic_ms']/count:.2f}ms "
            f"hud_dyn_main={self._hud_perf_log_accum['hud_dynamic_main_ms']/count:.2f}ms "
            f"hud_dyn_fast={self._hud_perf_log_accum['hud_dynamic_fast_ms']/count:.2f}ms "
            f"hud_d_left={self._hud_perf_log_accum['dyn_left_values_ms']/count:.2f}ms "
            f"hud_d_bcu={self._hud_perf_log_accum['dyn_bcu_ms']/count:.2f}ms "
            f"hud_d_ulm={self._hud_perf_log_accum['dyn_ulm_ms']/count:.2f}ms "
            f"hud_d_skr={self._hud_perf_log_accum['dyn_skr_ms']/count:.2f}ms "
            f"hud_d_tgt={self._hud_perf_log_accum['dyn_tgt_vel_ms']/count:.2f}ms "
            f"hud_d_imu1={self._hud_perf_log_accum['dyn_imu_primary_ms']/count:.2f}ms "
            f"hud_d_imu2={self._hud_perf_log_accum['dyn_imu_secondary_ms']/count:.2f}ms "
            f"hud_d_wsds={self._hud_perf_log_accum['dyn_wsds_ms']/count:.2f}ms "
            f"hud_d_vid={self._hud_perf_log_accum['dyn_video_ms']/count:.2f}ms "
            f"hud_f_fps={self._hud_perf_log_accum['fast_fps_ms']/count:.2f}ms "
            f"hud_f_dt={self._hud_perf_log_accum['fast_datetime_ms']/count:.2f}ms "
            f"hud_f_link={self._hud_perf_log_accum['fast_link_ms']/count:.2f}ms "
            f"ulm_w={self._hud_perf_log_accum['ulm_patch_w_px']/count:.0f}px "
            f"ulm_h={self._hud_perf_log_accum['ulm_patch_h_px']/count:.0f}px "
            f"ulm_nz={self._hud_perf_log_accum['ulm_alpha_nz_kpx']/count:.1f}k "
            f"ulm_opq={self._hud_perf_log_accum['ulm_alpha_opaque_kpx']/count:.1f}k "
            f"ulm_part={self._hud_perf_log_accum['ulm_alpha_partial_kpx']/count:.1f}k "
            f"present={self._hud_perf_log_accum['present_ms']/count:.2f}ms "
            f"total={self._hud_perf_log_accum['total_ms']/count:.2f}ms "
            f"budget50={target_frame_ms:.2f}ms "
            f"headroom50={target_headroom_ms:.2f}ms "
            f"fps={self._hud_perf_log_accum['fps']/count:.2f} "
            f"fps_p0.1={fps_p0_1:.2f} "
            f"fps_p01={fps_p01:.2f} "
            f"fps_p50={fps_p50:.2f} "
            f"fps_p90={fps_p90:.2f}"
        )
        self._hud_perf_log_last_time = now
        self._hud_perf_log_accum = {
            "decode_ms": 0.0,
            "state_ms": 0.0,
            "overlay_ms": 0.0,
            "graticule_ms": 0.0,
            "overlay_tracker_ms": 0.0,
            "overlay_publish_ms": 0.0,
            "graticule_tapes_ms": 0.0,
            "graticule_center_ms": 0.0,
            "graticule_spotlight_ms": 0.0,
            "graticule_horizon_ms": 0.0,
            "graticule_tooltip_ms": 0.0,
            "prepare_frame_ms": 0.0,
            "hud_panels_ms": 0.0,
            "context_menu_ms": 0.0,
            "manual_track_draw_ms": 0.0,
            "ui_ms": 0.0,
            "static_build_ms": 0.0,
            "static_blit_ms": 0.0,
            "static_ms": 0.0,
            "dynamic_build_ms": 0.0,
            "dynamic_blit_ms": 0.0,
            "dynamic_ms": 0.0,
            "hud_dynamic_main_ms": 0.0,
            "hud_dynamic_fast_ms": 0.0,
            "static_brand_ms": 0.0,
            "static_left_labels_ms": 0.0,
            "static_bottom_titles_ms": 0.0,
            "static_lines_ms": 0.0,
            "dyn_left_values_ms": 0.0,
            "dyn_bcu_ms": 0.0,
            "dyn_ulm_ms": 0.0,
            "dyn_skr_ms": 0.0,
            "dyn_tgt_vel_ms": 0.0,
            "dyn_imu_primary_ms": 0.0,
            "dyn_imu_secondary_ms": 0.0,
            "dyn_wsds_ms": 0.0,
            "dyn_video_ms": 0.0,
            "fast_fps_ms": 0.0,
            "fast_datetime_ms": 0.0,
            "fast_link_ms": 0.0,
            "ulm_patch_w_px": 0.0,
            "ulm_patch_h_px": 0.0,
            "ulm_alpha_nz_kpx": 0.0,
            "ulm_alpha_opaque_kpx": 0.0,
            "ulm_alpha_partial_kpx": 0.0,
            "prep_resize_ms": 0.0,
            "prep_clear_ms": 0.0,
            "prep_copy_ms": 0.0,
            "prep_alloc_ms": 0.0,
            "present_ms": 0.0,
            "total_ms": 0.0,
            "fps": 0.0,
            "count": 0,
        }
        self._hud_perf_fps_samples = []

    def _scale_x(self, width: int, value: float) -> int:
        return int(round(float(value) * float(width) / 1792.0))

    def _scale_y(self, height: int, value: float) -> int:
        return int(round(float(value) * float(height) / 1024.0))

    def _load_hud_font(self, role: str, pixel_size: int) -> Any:
        key = (role, int(pixel_size))
        cached = self._hud_font_cache.get(key)
        if cached is not None:
            return cached

        font_candidates = []
        if role == "brand":
            font_candidates = [self._hud_font_paths["brand"]]
        elif role == "numeric":
            font_candidates = [
                self._hud_font_paths["numeric"],
                self._hud_font_paths["numeric_fallback"],
            ]
        else:
            font_candidates = [
                self._hud_font_paths["label"],
                self._hud_font_paths["label_fallback"],
            ]

        font = None
        if PIL_AVAILABLE and ImageFont is not None:
            for font_path in font_candidates:
                if os.path.exists(font_path):
                    try:
                        font = ImageFont.truetype(font_path, size=max(8, int(pixel_size)))
                        break
                    except OSError:
                        continue
            if font is None:
                font = ImageFont.load_default()
        self._hud_font_cache[key] = font
        return font

    @staticmethod
    def _rgb_to_bgr(color_rgb: Tuple[int, int, int]) -> Tuple[int, int, int]:
        return int(color_rgb[2]), int(color_rgb[1]), int(color_rgb[0])

    @staticmethod
    def _anchor_origin(
        anchor: str,
        width: int,
        height: int,
        x: int,
        y: int,
    ) -> Tuple[int, int]:
        if anchor == "mm":
            return int(round(x - width / 2)), int(round(y - height / 2))
        if anchor == "mt":
            return int(round(x - width / 2)), y
        if anchor == "mb":
            return int(round(x - width / 2)), int(round(y - height))
        if anchor == "rm":
            return int(round(x - width)), int(round(y - height / 2))
        if anchor == "lm":
            return x, int(round(y - height / 2))
        if anchor == "rt":
            return int(round(x - width)), y
        if anchor == "rb":
            return int(round(x - width)), int(round(y - height))
        return x, y

    def _measure_text(self, text: str, font_role: str, font_size: int) -> Tuple[int, int]:
        font = self._load_hud_font(font_role, font_size)
        if font is not None and hasattr(font, "getbbox"):
            bbox = font.getbbox(text)
            return int(bbox[2] - bbox[0]), int(bbox[3] - bbox[1])
        return self._measure_cv2_text(text, font_size)

    @staticmethod
    def _compute_mean_luma(roi: np.ndarray) -> Optional[float]:
        if roi is None or roi.size == 0:
            return None
        pixels = roi.reshape(-1, roi.shape[-1]).astype(np.float32)
        if pixels.size == 0:
            return None
        # Input is BGR.
        return float(np.mean(0.114 * pixels[:, 0] + 0.587 * pixels[:, 1] + 0.299 * pixels[:, 2]))

    def _background_prefers_dark_text(self, frame, x: int, y: int, width: int, height: int) -> bool:
        frame_h, frame_w = frame.shape[:2]
        x1 = max(0, int(x))
        y1 = max(0, int(y))
        x2 = min(frame_w, int(x + max(1, width)))
        y2 = min(frame_h, int(y + max(1, height)))
        if x2 <= x1 or y2 <= y1:
            return False
        mean_luma = self._compute_mean_luma(frame[y1:y2, x1:x2])
        return bool(mean_luma is not None and mean_luma >= 148.0)

    def _resolve_text_render_colors(
        self,
        frame,
        x: int,
        y: int,
        width: int,
        height: int,
        color: Tuple[int, int, int],
    ) -> Tuple[Tuple[int, int, int], Optional[Tuple[int, int, int]]]:
        fill_color = tuple(int(channel) for channel in color)
        outline_color: Optional[Tuple[int, int, int]] = None
        prefers_dark_text = self.hud_adaptive_text_contrast and self._background_prefers_dark_text(frame, x, y, width, height)
        if prefers_dark_text:
            fill_color = (18, 18, 18)
            if self.hud_text_outline_enabled:
                outline_color = tuple(int(channel) for channel in color)
        elif self.hud_text_outline_enabled:
            outline_color = (18, 18, 18)
        return fill_color, outline_color

    @staticmethod
    def _outline_width_for_font_size(font_size: int) -> int:
        return max(1, int(round(float(font_size) / 18.0)))

    def _make_roi_patch(
        self,
        bitmap_rgba: np.ndarray,
        x: int,
        y: int,
        *,
        adaptive_contrast: Optional[bool] = None,
        dark_bitmap_rgba: Optional[np.ndarray] = None,
    ) -> Optional[dict]:
        if bitmap_rgba is None or bitmap_rgba.size == 0:
            return None
        alpha = bitmap_rgba[:, :, 3]
        mask = alpha > 0
        if not np.any(mask):
            return None
        ys, xs = np.nonzero(mask)
        min_y = int(ys.min())
        max_y = int(ys.max()) + 1
        min_x = int(xs.min())
        max_x = int(xs.max()) + 1
        cropped_rgba = bitmap_rgba[min_y:max_y, min_x:max_x]
        patch_bgr = np.ascontiguousarray(cropped_rgba[:, :, :3][:, :, ::-1])
        patch = {
            "array": patch_bgr,
            "x": int(x) + min_x,
            "y": int(y) + min_y,
            "alpha": np.ascontiguousarray(cropped_rgba[:, :, 3]),
        }
        if adaptive_contrast is None:
            adaptive_contrast = self.hud_adaptive_text_contrast
        if adaptive_contrast:
            if dark_bitmap_rgba is not None and dark_bitmap_rgba.shape[:2] == bitmap_rgba.shape[:2]:
                dark_cropped_rgba = dark_bitmap_rgba[min_y:max_y, min_x:max_x]
                dark_bgr = np.ascontiguousarray(dark_cropped_rgba[:, :, :3][:, :, ::-1])
            else:
                dark_bgr = np.empty_like(patch_bgr)
                dark_bgr[:, :, :] = (18, 18, 18)
            patch["array_dark"] = dark_bgr
            patch["adaptive_contrast"] = True
        return patch

    def _make_split_roi_patches(
        self,
        bitmap_rgba: np.ndarray,
        x: int,
        y: int,
    ) -> list[dict]:
        if bitmap_rgba is None or bitmap_rgba.size == 0:
            return []
        alpha = bitmap_rgba[:, :, 3]
        if not np.any(alpha > 0):
            return []

        patches = []

        opaque_rgba = bitmap_rgba.copy()
        opaque_rgba[:, :, 3] = np.where(alpha == 255, 255, 0).astype(np.uint8)
        opaque_patch = self._make_roi_patch(opaque_rgba, x, y, adaptive_contrast=False)
        if opaque_patch is not None:
            patches.append(opaque_patch)

        partial_rgba = bitmap_rgba.copy()
        partial_rgba[:, :, 3] = np.where((alpha > 0) & (alpha < 255), alpha, 0).astype(np.uint8)
        partial_patch = self._make_roi_patch(partial_rgba, x, y, adaptive_contrast=False)
        if partial_patch is not None:
            patches.append(partial_patch)

        return patches

    def apply_patches(self, frame, patch_list) -> None:
        if not patch_list:
            return
        frame_h, frame_w = frame.shape[:2]
        for patch in patch_list:
            if not patch:
                continue
            patch_bgr = patch.get("array")
            patch_alpha = patch.get("alpha")
            if patch_bgr is None or patch_alpha is None or patch_bgr.size == 0:
                continue
            ph, pw = patch_bgr.shape[:2]
            x = int(patch.get("x", 0))
            y = int(patch.get("y", 0))
            src_x1 = max(0, -x)
            src_y1 = max(0, -y)
            dst_x1 = max(0, x)
            dst_y1 = max(0, y)
            dst_x2 = min(frame_w, x + pw)
            dst_y2 = min(frame_h, y + ph)
            if dst_x2 <= dst_x1 or dst_y2 <= dst_y1:
                continue
            src_x2 = src_x1 + (dst_x2 - dst_x1)
            src_y2 = src_y1 + (dst_y2 - dst_y1)
            roi = frame[dst_y1:dst_y2, dst_x1:dst_x2]
            patch_roi = patch_bgr[src_y1:src_y2, src_x1:src_x2]
            alpha_roi = patch_alpha[src_y1:src_y2, src_x1:src_x2]
            mask_roi = alpha_roi > 0
            if not np.any(mask_roi):
                continue
            if patch.get("adaptive_contrast"):
                bg_pixels = roi[mask_roi].astype(np.uint16)
                if bg_pixels.size > 0:
                    mean_luma = np.mean(
                        (
                            29 * bg_pixels[:, 0]
                            + 150 * bg_pixels[:, 1]
                            + 77 * bg_pixels[:, 2]
                        ) >> 8
                    )
                    if mean_luma >= 148.0:
                        patch_dark = patch.get("array_dark")
                        if patch_dark is not None:
                            patch_roi = patch_dark[src_y1:src_y2, src_x1:src_x2]
            if np.all(alpha_roi[mask_roi] == 255):
                roi[mask_roi] = patch_roi[mask_roi]
                continue

            src_pixels = patch_roi[mask_roi].astype(np.uint16)
            dst_pixels = roi[mask_roi].astype(np.uint16)
            alpha_values = alpha_roi[mask_roi].astype(np.uint16)[:, None]
            roi[mask_roi] = ((src_pixels * alpha_values + dst_pixels * (255 - alpha_values) + 127) // 255).astype(np.uint8)

    def _alpha_blit_rgba(self, frame, patch_rgba: np.ndarray, x: int, y: int) -> None:
        patch = self._make_roi_patch(patch_rgba, x, y)
        if patch is None:
            return
        self.apply_patches(frame, [patch])



    def _get_text_bitmap(
        self,
        text: str,
        font_role: str,
        font_size: int,
        color: Tuple[int, int, int],
        outline_color: Optional[Tuple[int, int, int]],
        outline_width: int,
        alpha_u8: int,
    ) -> Optional[np.ndarray]:
        key = (
            text,
            font_role,
            int(font_size),
            tuple(int(c) for c in color),
            None if outline_color is None else tuple(int(c) for c in outline_color),
            int(outline_width),
            int(alpha_u8),
        )
        cached = self._hud_text_bitmap_cache.get(key)
        if cached is not None:
            return cached

        if PIL_AVAILABLE and Image is not None and ImageDraw is not None:
            font = self._load_hud_font(font_role, font_size)
            if font is not None:
                bbox = font.getbbox(text)
                pad = max(2, int(outline_width) + 2)
                patch_w = max(1, int(bbox[2] - bbox[0]) + pad * 2)
                patch_h = max(1, int(bbox[3] - bbox[1]) + pad * 2)
                patch = Image.new("RGBA", (patch_w, patch_h), (0, 0, 0, 0))
                draw = ImageDraw.Draw(patch)
                draw.text(
                    (pad - bbox[0], pad - bbox[1]),
                    text,
                    font=font,
                    fill=(color[0], color[1], color[2], alpha_u8),
                    stroke_width=int(outline_width) if outline_color is not None else 0,
                    stroke_fill=None if outline_color is None else (outline_color[0], outline_color[1], outline_color[2], alpha_u8),
                )
                bitmap = np.array(patch)
                self._hud_text_bitmap_cache[key] = bitmap
                return bitmap

        # Fallback: keep existing direct drawing path when no bitmap backend is available.
        return None

    def _build_text_patch(
        self,
        text: str,
        font_role: str,
        font_size: int,
        color: Tuple[int, int, int],
        alpha_u8: int,
        x: int,
        y: int,
        *,
        adaptive_contrast: Optional[bool] = None,
    ) -> Optional[dict]:
        if adaptive_contrast is None:
            adaptive_contrast = self.hud_adaptive_text_contrast
        cache_key = (
            str(text),
            str(font_role),
            int(font_size),
            tuple(int(channel) for channel in color),
            int(alpha_u8),
            int(x),
            int(y),
            bool(adaptive_contrast),
            bool(self.hud_text_outline_enabled),
        )
        cached_patch = self._hud_text_patch_cache.get(cache_key)
        if cached_patch is not None:
            return cached_patch

        outline_width = self._outline_width_for_font_size(font_size) if self.hud_text_outline_enabled else 0
        light_outline = (18, 18, 18) if self.hud_text_outline_enabled else None
        light_bitmap = self._get_text_bitmap(
            text,
            font_role,
            font_size,
            color,
            light_outline,
            outline_width,
            alpha_u8,
        )
        if light_bitmap is None:
            return None

        dark_bitmap = None
        if adaptive_contrast:
            dark_bitmap = self._get_text_bitmap(
                text,
                font_role,
                font_size,
                (18, 18, 18),
                color if self.hud_text_outline_enabled else None,
                outline_width if self.hud_text_outline_enabled else 0,
                alpha_u8,
            )

        patch = self._make_roi_patch(
            light_bitmap,
            x,
            y,
            adaptive_contrast=adaptive_contrast,
            dark_bitmap_rgba=dark_bitmap,
        )
        if patch is not None:
            if len(self._hud_text_patch_cache) >= 4096:
                self._hud_text_patch_cache.clear()
            self._hud_text_patch_cache[cache_key] = patch
        return patch

    def _article_status_style(self, status_text: str) -> tuple[str, Tuple[int, int, int], bool]:
        status = str(status_text or "NONE").upper().strip()
        if status == "AVL":
            return "AVL", self._hud_palette["warning"], False
        if status == "ACTIVE":
            return "ACTIVE", self._hud_palette["health"], False
        if status == "MISFIRE":
            return "MISFIRE", (255, 72, 72), True
        return "NONE", self._hud_palette["text_secondary"], False

    @staticmethod
    def _ulm_state_fill(status_text: str, misfire_visible: bool) -> Tuple[int, int, int]:
        status = str(status_text or "NONE").upper().strip()
        if status == "AVL":
            return 255, 140, 0
        if status == "ACTIVE":
            return 95, 235, 95
        if status == "MISFIRE":
            return (255, 48, 48) if misfire_visible else (255, 255, 255)
        return 255, 255, 255

    @staticmethod
    def _ulm_tier_article_labels(tier_key: str) -> tuple[str, str]:
        labels = {
            "First_Left": ("M1.4", "M1.2"),
            "First_Right": ("M1.1", "M1.3"),
            "Second_Left": ("M2.4", "M2.2"),
            "Second_Right": ("M2.1", "M2.3"),
        }
        return labels.get(str(tier_key), ("", ""))

    @staticmethod
    def _ulm_tier_bcu_group(tier_key: str) -> str:
        mapping = {
            "First_Left": "BTM_LFT",
            "First_Right": "BTM_RGHT",
            "Second_Left": "TOP_LFT",
            "Second_Right": "TOP_RGHT",
        }
        return mapping.get(str(tier_key), "")

    def _draw_ulm_centered_text(
        self,
        draw: Any,
        center_xy: Tuple[float, float],
        text: str,
        font: Any,
        fill: Tuple[int, int, int, int],
    ) -> None:
        bbox = draw.textbbox((0, 0), text, font=font)
        text_w = max(1, int(bbox[2] - bbox[0]))
        text_h = max(1, int(bbox[3] - bbox[1]))
        text_x = int(round(center_xy[0] - (text_w / 2) - bbox[0]))
        text_y = int(round(center_xy[1] - (text_h / 2) - bbox[1]))
        draw.text((text_x, text_y), text, font=font, fill=fill)

    def _build_ulm_tile_rgba(
        self,
        width: int,
        height: int,
        *,
        tier_title: str,
        left_label: str,
        right_label: str,
        left_status: str,
        right_status: str,
        bcu_text: str,
        misfire_visible: bool,
    ) -> Optional[np.ndarray]:
        cache_key = (
            int(width),
            int(height),
            str(tier_title),
            str(left_label),
            str(right_label),
            str(left_status),
            str(right_status),
            str(bcu_text),
            bool(misfire_visible),
        )
        cached = self._hud_ulm_overlay_cache.get(cache_key)
        if cached is not None:
            return cached
        if not self._inkscape_cli or not os.path.exists(self._ulm_svg_template_path):
            return None
        svg_ns = "{http://www.w3.org/2000/svg}"
        try:
            root = ET.parse(self._ulm_svg_template_path).getroot()
        except ET.ParseError:
            return None

        text_by_id = {
            "text1102": str(tier_title),
            "text1102-6": "",
            "text1102-6-6": "",
            "text1142": str(bcu_text),
        }
        for text_id, replacement_text in text_by_id.items():
            text_node = root.find(f".//{svg_ns}text[@id='{text_id}']")
            if text_node is None:
                continue
            for tspan in text_node.findall(f"{svg_ns}tspan"):
                tspan.text = replacement_text

        circle_colors = {
            "path1072": self._ulm_state_fill(left_status, misfire_visible),
            "path1072-7": self._ulm_state_fill(right_status, misfire_visible),
        }
        for circle_id, rgb in circle_colors.items():
            circle_node = root.find(f".//{svg_ns}circle[@id='{circle_id}']")
            if circle_node is None:
                continue
            style = str(circle_node.get("style", ""))
            fill_hex = "#{:02x}{:02x}{:02x}".format(int(rgb[0]), int(rgb[1]), int(rgb[2]))
            style_parts = []
            fill_applied = False
            for chunk in style.split(";"):
                chunk = chunk.strip()
                if not chunk:
                    continue
                if chunk.startswith("fill:"):
                    style_parts.append(f"fill:{fill_hex}")
                    fill_applied = True
                else:
                    style_parts.append(chunk)
            if not fill_applied:
                style_parts.append(f"fill:{fill_hex}")
            circle_node.set("style", ";".join(style_parts))

        with tempfile.TemporaryDirectory(prefix="ulm_svg_") as temp_dir:
            svg_path = os.path.join(temp_dir, "tile.svg")
            png_path = os.path.join(temp_dir, "tile.png")
            ET.ElementTree(root).write(svg_path, encoding="utf-8", xml_declaration=True)
            try:
                subprocess.run(
                    [
                        self._inkscape_cli,
                        svg_path,
                        "--export-type=png",
                        f"--export-filename={png_path}",
                        f"--export-width={max(1, int(width))}",
                    ],
                    check=True,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=10,
                )
            except Exception:
                return None
            if not os.path.exists(png_path) or not PIL_AVAILABLE or Image is None:
                return None
            try:
                bitmap = np.array(Image.open(png_path).convert("RGBA"), dtype=np.uint8)
            except Exception:
                return None
        if len(self._hud_ulm_overlay_cache) >= 128:
            self._hud_ulm_overlay_cache.clear()
        self._hud_ulm_overlay_cache[cache_key] = bitmap
        return bitmap

    def _build_ulm_section_patch(
        self,
        section_width: int,
        section_height: int,
        *,
        ulm_enabled: dict,
        article_statuses: dict,
        bcu_statuses: dict,
        misfire_visible: bool,
        bcu_puncture_timer_active: bool,
        bcu_puncture_timer_remaining_sec: float,
        timer_label_font_size: int,
        timer_font_size: int,
    ) -> Optional[dict]:
        if section_width <= 0 or section_height <= 0:
            return None
        if not any(bool(ulm_enabled.get(key)) for key in ("First_Left", "First_Right", "Second_Left", "Second_Right")):
            return None
        if not PIL_AVAILABLE or Image is None or ImageDraw is None:
            return None

        canvas = Image.new("RGBA", (int(section_width), int(section_height)), (0, 0, 0, 0))
        draw = ImageDraw.Draw(canvas)
        columns = (
            ("Left", ("Second_Right", "First_Right")),
            ("Right", ("Second_Left", "First_Left")),
        )
        ulm_aspect_ratio = 96.55629 / 40.000053
        outer_pad_x = 0
        outer_pad_y = 0
        col_gap = min(25, max(0, int(section_width) - 2))
        row_gap = min(20, max(1, int(round(section_height * 0.01))))
        tile_height = max(1, (section_height - (outer_pad_y * 2) - row_gap) // 2)
        single_tile_height = max(1, section_height - (outer_pad_y * 2))
        column_specs = []
        for _column_index, (_side_label, tier_keys) in enumerate(columns):
            enabled_keys = [tier_key for tier_key in tier_keys if bool(ulm_enabled.get(tier_key))]
            if not enabled_keys:
                continue
            if len(enabled_keys) == 1:
                tile_layout = ((enabled_keys[0], outer_pad_y, single_tile_height, "single"),)
            else:
                tile_layout = (
                    (tier_keys[0], outer_pad_y, tile_height, "top"),
                    (tier_keys[1], outer_pad_y + tile_height + row_gap, tile_height, "bottom"),
                )
            raw_tiles = []
            desired_column_width = 1
            for tier_key, tile_slot_y, tile_slot_h, slot_anchor in tile_layout:
                if not bool(ulm_enabled.get(tier_key)):
                    continue
                left_label, right_label = self._ulm_tier_article_labels(tier_key)
                bcu_group = self._ulm_tier_bcu_group(tier_key)
                probe_width = max(1, int(round(max(1, int(tile_slot_h)) * ulm_aspect_ratio)))
                tile_bitmap = self._build_ulm_tile_rgba(
                    probe_width,
                    max(1, tile_slot_h),
                    tier_title="",
                    left_label=left_label,
                    right_label=right_label,
                    left_status=str(article_statuses.get(left_label, "NONE")),
                    right_status=str(article_statuses.get(right_label, "NONE")),
                    bcu_text=str(bcu_statuses.get(bcu_group, "----")),
                    misfire_visible=misfire_visible,
                )
                if tile_bitmap is None:
                    continue
                tile_alpha = tile_bitmap[:, :, 3] if tile_bitmap.ndim == 3 and tile_bitmap.shape[2] >= 4 else None
                tile_bounds = self._overlay_bounds_from_alpha(tile_alpha)
                if tile_bounds is not None:
                    x0, y0, x1, y1 = tile_bounds
                    tile_bitmap = tile_bitmap[y0:y1, x0:x1]
                if tile_bitmap.size == 0:
                    continue
                content_h, content_w = tile_bitmap.shape[:2]
                if content_w <= 0 or content_h <= 0:
                    continue
                desired_tile_width = max(1, int(round(float(max(1, int(tile_slot_h))) * (float(content_w) / float(content_h)))))
                desired_column_width = max(desired_column_width, desired_tile_width)
                raw_tiles.append((tile_bitmap, int(tile_slot_y), int(tile_slot_h), str(slot_anchor), desired_tile_width))
            if raw_tiles:
                column_specs.append((desired_column_width, raw_tiles))

        rendered_columns = []
        if column_specs:
            available_width = max(
                1,
                int(section_width) - (outer_pad_x * 2) - (max(0, len(column_specs) - 1) * int(col_gap)),
            )
            desired_total_width = sum(int(spec[0]) for spec in column_specs)
            width_scale = min(1.0, float(available_width) / float(max(1, desired_total_width)))
        else:
            width_scale = 1.0

        for desired_column_width, raw_tiles in column_specs:
            column_width = max(1, int(round(float(desired_column_width) * width_scale)))
            rendered_tiles = []
            rendered_column_width = 0
            column_scale = float(column_width) / float(max(1, int(desired_column_width)))
            for tile_bitmap, tile_slot_y, tile_slot_h, slot_anchor, desired_tile_width in raw_tiles:
                fitted_w = max(1, int(round(float(desired_tile_width) * column_scale)))
                fitted_h = max(1, int(round(float(tile_slot_h) * column_scale)))
                if fitted_w <= 0 or fitted_h <= 0:
                    continue
                content_h, content_w = tile_bitmap.shape[:2]
                if fitted_w != content_w or fitted_h != content_h:
                    tile_bitmap = np.array(
                        Image.fromarray(tile_bitmap, mode="RGBA").resize((int(fitted_w), int(fitted_h)), Image.LANCZOS),
                        dtype=np.uint8,
                    )
                if slot_anchor == "top":
                    tile_y = tile_slot_y
                elif slot_anchor == "bottom":
                    tile_y = tile_slot_y + max(0, tile_slot_h - fitted_h)
                else:
                    tile_y = tile_slot_y + max(0, (tile_slot_h - fitted_h) // 2)
                rendered_tiles.append((tile_bitmap, int(tile_y)))
                rendered_column_width = max(rendered_column_width, int(fitted_w))
            if rendered_tiles:
                rendered_columns.append((rendered_column_width, rendered_tiles))

        timer_label = "BCU Life"
        timer_text = str(int(math.ceil(bcu_puncture_timer_remaining_sec))) if bool(bcu_puncture_timer_active) else "27"
        timer_label_font = self._load_hud_font("label", max(10, int(timer_label_font_size)))
        timer_value_font = self._load_hud_font("brand", max(18, int(timer_font_size)))
        if timer_label_font is None:
            timer_label_font = ImageFont.load_default() if ImageFont is not None else None
        if timer_value_font is None:
            timer_value_font = ImageFont.load_default() if ImageFont is not None else None

        timer_block_width = 0
        if timer_label_font is not None and timer_value_font is not None:
            timer_label_bbox = draw.textbbox((0, 0), timer_label, font=timer_label_font)
            timer_value_bbox = draw.textbbox((0, 0), timer_text, font=timer_value_font, stroke_width=1)
            timer_block_width = max(
                1,
                max(
                    int(timer_label_bbox[2] - timer_label_bbox[0]),
                    int(timer_value_bbox[2] - timer_value_bbox[0]),
                ) + max(16, int(round(section_width * 0.02))),
            )

        if len(rendered_columns) >= 2 and timer_block_width > 0:
            left_column_width = int(rendered_columns[0][0])
            right_column_width = int(rendered_columns[1][0])
            total_layout_width = left_column_width + int(col_gap) + timer_block_width + int(col_gap) + right_column_width
            layout_start_x = max(0, int(round((section_width - total_layout_width) / 2.0)))
            column_positions = [
                layout_start_x,
                layout_start_x + left_column_width + int(col_gap) + timer_block_width + int(col_gap),
            ]
            timer_left = layout_start_x + left_column_width + int(col_gap)
            timer_center_x = timer_left + (timer_block_width / 2.0)
        else:
            current_col_x = outer_pad_x
            column_positions = []
            for rendered_column_width, _rendered_tiles in rendered_columns:
                column_positions.append(int(current_col_x))
                current_col_x += int(rendered_column_width) + int(col_gap)
            timer_center_x = section_width / 2.0

        for (rendered_column_width, rendered_tiles), column_x in zip(rendered_columns, column_positions):
            for tile_bitmap, tile_y in rendered_tiles:
                tile_image = Image.fromarray(tile_bitmap, mode="RGBA")
                canvas.alpha_composite(tile_image, (int(column_x), int(tile_y)))

        if timer_label_font is not None and timer_value_font is not None:
            timer_label_bbox = draw.textbbox((0, 0), timer_label, font=timer_label_font)
            timer_label_h = max(1, int(timer_label_bbox[3] - timer_label_bbox[1]))
            timer_value_bbox = draw.textbbox((0, 0), timer_text, font=timer_value_font, stroke_width=1)
            timer_value_h = max(1, int(timer_value_bbox[3] - timer_value_bbox[1]))
            timer_block_gap = max(4, int(round(section_height * 0.035)))
            timer_total_h = timer_label_h + timer_block_gap + timer_value_h
            timer_origin_y = max(0, int(round((section_height - timer_total_h) / 2.0)))
            label_center_y = timer_origin_y + (timer_label_h / 2.0)
            value_center_y = timer_origin_y + timer_label_h + timer_block_gap + (timer_value_h / 2.0)
            faint_label_fill = (*self._hud_palette["text_secondary"], 110)
            faint_value_fill = (*self._hud_palette["text_secondary"], 70)
            if bcu_puncture_timer_active:
                timer_ratio = min(1.0, max(0.0, float(bcu_puncture_timer_remaining_sec) / 27.0))
                timer_color = (
                    int(round(255 * (1.0 - timer_ratio))),
                    int(round(235 * timer_ratio)),
                    int(round(80 * timer_ratio)),
                    255,
                )
                self._draw_ulm_centered_text(
                    draw,
                    (timer_center_x, label_center_y),
                    timer_label,
                    timer_label_font,
                    (*self._hud_palette["text_secondary"], 225),
                )
                self._draw_ulm_centered_text(
                    draw,
                    (timer_center_x, value_center_y),
                    timer_text,
                    timer_value_font,
                    timer_color,
                )
            else:
                self._draw_ulm_centered_text(
                    draw,
                    (timer_center_x, label_center_y),
                    timer_label,
                    timer_label_font,
                    faint_label_fill,
                )
                draw.text(
                    (int(round(timer_center_x)), int(round(value_center_y))),
                    timer_text,
                    font=timer_value_font,
                    fill=(0, 0, 0, 0),
                    stroke_width=1,
                    stroke_fill=faint_value_fill,
                    anchor="mm",
                )

        split_patches = self._make_split_roi_patches(np.array(canvas, dtype=np.uint8), 0, 0)
        if not split_patches:
            return None
        if len(split_patches) == 1:
            return split_patches[0]
        return {
            "kind": "patch_group",
            "patches": split_patches,
        }

    def _measure_cv2_text(self, text: str, font_size: int) -> Tuple[int, int]:
        font_scale = max(0.35, float(font_size) / 28.0)
        total_w = 0
        max_h = 0
        for char in text:
            if char == "°":
                radius = max(1, int(round(font_size * 0.14)))
                total_w += radius * 2 + max(1, int(round(font_size * 0.08)))
                max_h = max(max_h, radius * 2)
                continue
            char_size, _ = cv2.getTextSize(char, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 1)
            total_w += int(char_size[0])
            max_h = max(max_h, int(char_size[1]))
        return total_w, max_h


    def _draw_cv2_fallback_text(
        self,
        frame,
        text: str,
        origin_x: int,
        baseline_y: int,
        *,
        font_size: int,
        color: Tuple[int, int, int],
        outline_color: Optional[Tuple[int, int, int]],
        outline_width: int,
        alpha: float,
    ) -> None:
        font_scale = max(0.35, float(font_size) / 28.0)
        bgr = self._rgb_to_bgr(color)
        outline_bgr = self._rgb_to_bgr(outline_color) if outline_color is not None else None
        overlay = frame.copy()
        cursor_x = int(origin_x)
        radius = max(1, int(round(font_size * 0.14)))
        degree_gap = max(1, int(round(font_size * 0.08)))
        degree_y = int(round(baseline_y - font_size * 0.72))

        for char in text:
            if char == "°":
                center = (cursor_x + radius, degree_y)
                if outline_bgr is not None:
                    cv2.circle(overlay, center, radius + outline_width, outline_bgr, outline_width, cv2.LINE_AA)
                cv2.circle(overlay, center, radius, bgr, 1, cv2.LINE_AA)
                cursor_x += radius * 2 + degree_gap
                continue
            if outline_bgr is not None:
                for dx in range(-outline_width, outline_width + 1):
                    for dy in range(-outline_width, outline_width + 1):
                        if dx == 0 and dy == 0:
                            continue
                        if dx * dx + dy * dy > outline_width * outline_width:
                            continue
                        cv2.putText(
                            overlay,
                            char,
                            (cursor_x + dx, baseline_y + dy),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            font_scale,
                            outline_bgr,
                            1,
                            cv2.LINE_AA,
                        )
            cv2.putText(
                overlay,
                char,
                (cursor_x, baseline_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                font_scale,
                bgr,
                1,
                cv2.LINE_AA,
            )
            char_size, _ = cv2.getTextSize(char, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 1)
            cursor_x += int(char_size[0])

        cv2.addWeighted(overlay, alpha, frame, 1.0 - alpha, 0, frame)

    def _composite_rgba_layer(self, frame, rgba_layer):
        if not PIL_AVAILABLE or Image is None:
            return frame
        rgba_frame = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGBA))
        composited = Image.alpha_composite(rgba_frame, rgba_layer)
        frame[:, :, :] = cv2.cvtColor(np.array(composited), cv2.COLOR_RGBA2BGR)
        return frame

    def draw_text(
        self,
        frame,
        text: str,
        position: Tuple[int, int],
        *,
        font_role: str,
        font_size: int,
        color: Tuple[int, int, int],
        anchor: str = "lt",
        alpha: float = 1.0,
        adaptive_contrast: bool = True,
    ) -> Tuple[int, int, int, int]:
        text_w, text_h = self._measure_text(text, font_role, font_size)
        origin_x, origin_y = self._anchor_origin(anchor, text_w, text_h, int(position[0]), int(position[1]))
        alpha_u8 = max(0, min(255, int(round(255 * alpha))))
        if adaptive_contrast:
            fill_color, outline_color = self._resolve_text_render_colors(frame, origin_x, origin_y, text_w, text_h, color)
        else:
            fill_color = tuple(int(channel) for channel in color)
            outline_color = (18, 18, 18) if self.hud_text_outline_enabled else None
        outline_width = self._outline_width_for_font_size(font_size) if outline_color is not None else 0

        bitmap = self._get_text_bitmap(text, font_role, font_size, fill_color, outline_color, outline_width, alpha_u8)
        if bitmap is not None:
            self._alpha_blit_rgba(frame, bitmap, origin_x, origin_y)
            return origin_x, origin_y, text_w, text_h

        freetype = self._hud_freetype.get(font_role)
        if freetype is not None:
            overlay = frame.copy()
            if outline_color is not None:
                for dx in range(-outline_width, outline_width + 1):
                    for dy in range(-outline_width, outline_width + 1):
                        if dx == 0 and dy == 0:
                            continue
                        if dx * dx + dy * dy > outline_width * outline_width:
                            continue
                        freetype.putText(
                            overlay,
                            text,
                            (origin_x + dx, origin_y + text_h + dy),
                            fontHeight=max(8, int(font_size)),
                            color=self._rgb_to_bgr(outline_color),
                            thickness=-1,
                            line_type=cv2.LINE_AA,
                            bottomLeftOrigin=False,
                        )
            freetype.putText(
                overlay,
                text,
                (origin_x, origin_y + text_h),
                fontHeight=max(8, int(font_size)),
                color=self._rgb_to_bgr(fill_color),
                thickness=-1,
                line_type=cv2.LINE_AA,
                bottomLeftOrigin=False,
            )
            cv2.addWeighted(overlay, alpha_u8 / 255.0, frame, 1.0 - (alpha_u8 / 255.0), 0, frame)
            return origin_x, origin_y, text_w, text_h

        if not PIL_AVAILABLE or Image is None or ImageDraw is None:
            baseline_y = origin_y + text_h
            self._draw_cv2_fallback_text(
                frame,
                text,
                origin_x,
                baseline_y,
                font_size=font_size,
                color=fill_color,
                outline_color=outline_color,
                outline_width=outline_width,
                alpha=alpha_u8 / 255.0,
            )
            return origin_x, origin_y, text_w, text_h
        return origin_x, origin_y, text_w, text_h

    def _draw_cv_text_with_outline(
        self,
        frame,
        text: str,
        origin: Tuple[int, int],
        *,
        font,
        font_scale: float,
        color_bgr: Tuple[int, int, int],
        thickness: int,
        line_type=cv2.LINE_AA,
        adaptive: bool = True,
    ) -> None:
        text_size, baseline = cv2.getTextSize(text, font, font_scale, thickness)
        origin_x = int(origin[0])
        baseline_y = int(origin[1])
        fill_bgr = tuple(int(channel) for channel in color_bgr)
        outline_bgr: Optional[Tuple[int, int, int]] = None
        if adaptive:
            fill_rgb = (int(color_bgr[2]), int(color_bgr[1]), int(color_bgr[0]))
            fill_rgb, outline_rgb = self._resolve_text_render_colors(
                frame,
                origin_x,
                baseline_y - text_size[1],
                text_size[0],
                text_size[1] + baseline,
                fill_rgb,
            )
            fill_bgr = self._rgb_to_bgr(fill_rgb)
            outline_bgr = None if outline_rgb is None else self._rgb_to_bgr(outline_rgb)
        elif self.hud_text_outline_enabled:
            outline_bgr = (18, 18, 18)

        if outline_bgr is not None:
            outline_width = max(1, thickness)
            for dx in range(-outline_width, outline_width + 1):
                for dy in range(-outline_width, outline_width + 1):
                    if dx == 0 and dy == 0:
                        continue
                    if dx * dx + dy * dy > outline_width * outline_width:
                        continue
                    cv2.putText(
                        frame,
                        text,
                        (origin_x + dx, baseline_y + dy),
                        font,
                        font_scale,
                        outline_bgr,
                        thickness,
                        line_type,
                    )
        cv2.putText(frame, text, (origin_x, baseline_y), font, font_scale, fill_bgr, thickness, line_type)

    def _make_rotated_text_sprite(
        self,
        text: str,
        *,
        font,
        font_scale: float,
        color_bgr: Tuple[int, int, int],
        thickness: int,
        rotation_deg: float,
        outline_bgr: Optional[Tuple[int, int, int]] = None,
    ) -> np.ndarray:
        text_size, _ = cv2.getTextSize(text, font, font_scale, thickness)
        text_w, text_h = text_size
        pad = max(4, thickness * 3)
        sprite_w = max(1, text_w + pad * 2)
        sprite_h = max(1, text_h + pad * 2)
        label_img = np.zeros((sprite_h, sprite_w, 3), dtype=np.uint8)
        text_origin = (pad, pad + text_h)
        if outline_bgr is not None:
            outline_width = max(1, thickness)
            for dx in range(-outline_width, outline_width + 1):
                for dy in range(-outline_width, outline_width + 1):
                    if dx == 0 and dy == 0:
                        continue
                    if dx * dx + dy * dy > outline_width * outline_width:
                        continue
                    cv2.putText(
                        label_img,
                        text,
                        (text_origin[0] + dx, text_origin[1] + dy),
                        font,
                        font_scale,
                        outline_bgr,
                        thickness,
                        cv2.LINE_AA,
                    )
        cv2.putText(label_img, text, text_origin, font, font_scale, color_bgr, thickness, cv2.LINE_AA)
        center = (sprite_w // 2, sprite_h // 2)
        matrix = cv2.getRotationMatrix2D(center, rotation_deg, 1.0)
        return cv2.warpAffine(label_img, matrix, (sprite_w, sprite_h), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0))

    def draw_value_box(
        self,
        frame,
        text: str,
        center: Tuple[int, int],
        *,
        font_size: int,
        padding_x: int,
        padding_y: int,
        font_role: str = "numeric",
        text_color: Optional[Tuple[int, int, int]] = None,
    ) -> Tuple[int, int, int, int]:
        text_color = text_color or self._hud_palette["text_primary"]
        text_w, text_h = self._measure_text(text, font_role, font_size)
        box_w = text_w + padding_x * 2
        box_h = text_h + padding_y * 2
        x1 = int(round(center[0] - box_w / 2))
        y1 = int(round(center[1] - box_h / 2))
        x2 = x1 + box_w
        y2 = y1 + box_h

        if not PIL_AVAILABLE or Image is None or ImageDraw is None:
            overlay = frame.copy()
            cv2.rectangle(overlay, (x1, y1), (x2, y2), self._rgb_to_bgr(self._hud_palette["box_fill"][:3]), -1)
            cv2.addWeighted(overlay, float(self._hud_palette["box_fill"][3]) / 255.0, frame, 1.0 - float(self._hud_palette["box_fill"][3]) / 255.0, 0, frame)
            cv2.rectangle(frame, (x1, y1), (x2, y2), self._rgb_to_bgr(self._hud_palette["box_stroke"]), 1, cv2.LINE_AA)
            self.draw_text(
                frame,
                text,
                center,
                font_role=font_role,
                font_size=font_size,
                color=text_color,
                anchor="mm",
                alpha=1.0,
            )
            return x1, y1, x2, y2

        rgba_layer = Image.new("RGBA", (frame.shape[1], frame.shape[0]), (0, 0, 0, 0))
        draw = ImageDraw.Draw(rgba_layer)
        draw.rectangle(
            (x1, y1, x2, y2),
            fill=self._hud_palette["box_fill"],
            outline=(*self._hud_palette["box_stroke"], 220),
            width=1,
        )
        self._composite_rgba_layer(frame, rgba_layer)
        self.draw_text(
            frame,
            text,
            center,
            font_role=font_role,
            font_size=font_size,
            color=text_color,
            anchor="mm",
            alpha=1.0,
        )
        return x1, y1, x2, y2

    def draw_triangle_marker(
        self,
        frame,
        apex: Tuple[int, int],
        *,
        direction: str,
        width: int,
        height: int,
        color: Tuple[int, int, int],
        alpha: float = 0.95,
    ) -> None:
        x, y = int(apex[0]), int(apex[1])
        if direction == "down":
            points = np.array([(x, y), (x - width // 2, y - height), (x + width // 2, y - height)], dtype=np.int32)
        elif direction == "up":
            points = np.array([(x, y), (x - width // 2, y + height), (x + width // 2, y + height)], dtype=np.int32)
        elif direction == "left":
            points = np.array([(x, y), (x + width, y - height // 2), (x + width, y + height // 2)], dtype=np.int32)
        else:
            points = np.array([(x, y), (x - width, y - height // 2), (x - width, y + height // 2)], dtype=np.int32)
        cv2.fillConvexPoly(frame, points, self._rgb_to_bgr(color), lineType=cv2.LINE_AA)

    def draw_panel_rect(
        self,
        frame,
        rect: Tuple[int, int, int, int],
        *,
        fill_alpha: float = 0.12,
        border_alpha: float = 0.0,
    ) -> None:
        x1, y1, x2, y2 = rect
        if fill_alpha <= 0.0:
            return
        overlay = frame.copy()
        cv2.rectangle(overlay, (x1, y1), (x2, y2), self._rgb_to_bgr(self._hud_palette["panel_fill"][:3]), -1)
        cv2.addWeighted(overlay, fill_alpha, frame, 1.0 - fill_alpha, 0, frame)

    def draw_panel_divider(
        self,
        frame,
        p0: Tuple[int, int],
        p1: Tuple[int, int],
        *,
        alpha: float = 0.35,
    ) -> None:
        color = tuple(int(round(channel * alpha)) for channel in self._rgb_to_bgr(self._hud_palette["divider"]))
        cv2.line(frame, p0, p1, color, 1, cv2.LINE_AA)

    def draw_panel_label_value(
        self,
        frame,
        *,
        label: str,
        value: str,
        x: int,
        y: int,
        label_size: int,
        value_size: int,
        value_color: Optional[Tuple[int, int, int]] = None,
        gap: int = 10,
    ) -> int:
        self.draw_text(
            frame,
            label,
            (x, y),
            font_role="label",
            font_size=label_size,
            color=self._hud_palette["text_secondary"],
            anchor="lt",
            alpha=0.95,
        )
        label_h = self._measure_text(label, "label", label_size)[1]
        self.draw_text(
            frame,
            value,
            (x, y + label_h + gap),
            font_role="numeric",
            font_size=value_size,
            color=value_color or self._hud_palette["text_primary"],
            anchor="lt",
            alpha=0.98,
        )
        value_h = self._measure_text(value, "numeric", value_size)[1]
        return y + label_h + gap + value_h

    def draw_status_pill(
        self,
        frame,
        *,
        text: str,
        x: int,
        y: int,
        dot_color: Tuple[int, int, int],
    ) -> None:
        font_size = max(12, self._scale_y(frame.shape[0], 16))
        text_w, text_h = self._measure_text(text, "label", font_size)
        pad_x = max(10, self._scale_x(frame.shape[1], 12))
        pad_y = max(6, self._scale_y(frame.shape[0], 6))
        dot_r = max(4, self._scale_y(frame.shape[0], 5))
        pill_w = text_w + pad_x * 2 + dot_r * 2 + max(8, dot_r * 2)
        pill_h = text_h + pad_y * 2
        border_rgb = tuple(int(round(channel * 0.45)) for channel in self._hud_palette["panel_border"])
        cv2.rectangle(frame, (x, y), (x + pill_w, y + pill_h), self._rgb_to_bgr(border_rgb), 1, cv2.LINE_AA)
        self.draw_text(
            frame,
            text,
            (x + pad_x, y + pad_y),
            font_role="label",
            font_size=font_size,
            color=self._hud_palette["text_primary"],
            anchor="lt",
            alpha=0.98,
        )
        dot_cx = x + pill_w - pad_x - dot_r
        dot_cy = y + pill_h // 2
        cv2.circle(frame, (dot_cx, dot_cy), dot_r, self._rgb_to_bgr(dot_color), -1, cv2.LINE_AA)

    def _get_status_pill_size(self, frame, text: str) -> Tuple[int, int]:
        font_size = max(12, self._scale_y(frame.shape[0], 16))
        text_w, text_h = self._measure_text(text, "label", font_size)
        pad_x = max(10, self._scale_x(frame.shape[1], 12))
        pad_y = max(6, self._scale_y(frame.shape[0], 6))
        dot_r = max(4, self._scale_y(frame.shape[0], 5))
        pill_w = text_w + pad_x * 2 + dot_r * 2 + max(8, dot_r * 2)
        pill_h = text_h + pad_y * 2
        return pill_w, pill_h

    def draw_gap_status_indicators(
        self,
        frame,
        *,
        y_top: int,
        y_bottom: int,
        left_text: str,
        left_ok: bool,
        left_visible: bool = True,
        right_text: str,
        right_ok: bool,
        right_visible: bool = True,
    ) -> None:
        if y_bottom <= y_top:
            return
        left_w, left_h = self._get_status_pill_size(frame, left_text)
        right_w, right_h = self._get_status_pill_size(frame, right_text)
        gap_x = max(12, self._scale_x(frame.shape[1], 16))
        total_w = left_w + gap_x + right_w
        start_x = max(0, (frame.shape[1] - total_w) // 2)
        pill_h = max(left_h, right_h)
        y = max(0, y_bottom - pill_h)
        if y < y_top:
            y = max(0, y_top)
        if left_visible:
            self.draw_status_pill(
                frame,
                text=left_text,
                x=start_x,
                y=y,
                dot_color=self._hud_palette["health"] if left_ok else self._hud_palette["standby"],
            )
        if right_visible:
            self.draw_status_pill(
                frame,
                text=right_text,
                x=start_x + left_w + gap_x,
                y=y,
                dot_color=self._hud_palette["health"] if right_ok else self._hud_palette["standby"],
            )

    def _get_branding_layout(self, width: int, height: int) -> dict:
        brand_text = (self._settings.branding_text or WindowSettings().branding_text).strip()
        slogan_text = (self._settings.branding_slogan or WindowSettings().branding_slogan).strip()
        brand_x = self._scale_x(width, 34)
        brand_y = self._scale_y(height, 24)
        brand_font_size = max(24, self._scale_y(height, 38))
        slogan_font_size = max(12, self._scale_y(height, 17))
        letter_gap = max(3, self._scale_x(width, 5))

        brand_height = 0
        cursor_x = brand_x
        for char in brand_text:
            char_w, char_h = self._measure_text(char, "brand", brand_font_size)
            cursor_x += char_w + letter_gap
            brand_height = max(brand_height, char_h)

        slogan_y = brand_y + brand_height + max(4, self._scale_y(height, 6))
        slogan_height = self._measure_text(slogan_text, "label", slogan_font_size)[1] if slogan_text else 0
        link_y = slogan_y + slogan_height + max(10, self._scale_y(height, 14))

        return {
            "brand_text": brand_text,
            "slogan_text": slogan_text,
            "brand_x": brand_x,
            "brand_y": brand_y,
            "brand_font_size": brand_font_size,
            "slogan_font_size": slogan_font_size,
            "letter_gap": letter_gap,
            "brand_height": brand_height,
            "slogan_y": slogan_y,
            "link_y": link_y,
        }

    @staticmethod
    def _overlay_bounds_from_alpha(alpha: np.ndarray) -> Optional[Tuple[int, int, int, int]]:
        if alpha is None or alpha.size == 0:
            return None
        ys, xs = np.nonzero(alpha)
        if len(xs) == 0 or len(ys) == 0:
            return None
        x0 = int(xs.min())
        y0 = int(ys.min())
        x1 = int(xs.max()) + 1
        y1 = int(ys.max()) + 1
        return x0, y0, x1, y1

    @staticmethod
    def _merge_bounds(
        bounds: Optional[Tuple[int, int, int, int]],
        x0: int,
        y0: int,
        x1: int,
        y1: int,
    ) -> Tuple[int, int, int, int]:
        if bounds is None:
            return int(x0), int(y0), int(x1), int(y1)
        return (
            min(int(bounds[0]), int(x0)),
            min(int(bounds[1]), int(y0)),
            max(int(bounds[2]), int(x1)),
            max(int(bounds[3]), int(y1)),
        )

    def _overlay_bounds_from_elements(
        self,
        width: int,
        height: int,
        *,
        patches,
        lines,
        shapes,
    ) -> Optional[Tuple[int, int, int, int]]:
        bounds = None
        max_w = max(1, int(width))
        max_h = max(1, int(height))

        for patch in patches:
            if not patch:
                continue
            patch_bgr = patch.get("array")
            patch_alpha = patch.get("alpha")
            if patch_bgr is None or patch_alpha is None or patch_bgr.size == 0:
                continue
            ph, pw = patch_bgr.shape[:2]
            x0 = max(0, int(patch.get("x", 0)))
            y0 = max(0, int(patch.get("y", 0)))
            x1 = min(max_w, x0 + int(pw))
            y1 = min(max_h, y0 + int(ph))
            if x1 > x0 and y1 > y0:
                bounds = self._merge_bounds(bounds, x0, y0, x1, y1)

        for p0, p1, _color_rgb in lines:
            min_x = max(0, min(int(p0[0]), int(p1[0])) - 2)
            min_y = max(0, min(int(p0[1]), int(p1[1])) - 2)
            max_x = min(max_w, max(int(p0[0]), int(p1[0])) + 3)
            max_y = min(max_h, max(int(p0[1]), int(p1[1])) + 3)
            if max_x > min_x and max_y > min_y:
                bounds = self._merge_bounds(bounds, min_x, min_y, max_x, max_y)

        for shape_kind, shape_data, _shape_color in shapes:
            if shape_kind == "rect":
                x1, y1, x2, y2 = shape_data
                min_x = max(0, min(int(x1), int(x2)) - 2)
                min_y = max(0, min(int(y1), int(y2)) - 2)
                max_x = min(max_w, max(int(x1), int(x2)) + 3)
                max_y = min(max_h, max(int(y1), int(y2)) + 3)
            elif shape_kind == "circle":
                cx, cy, radius = shape_data
                r = max(0, int(radius)) + 2
                min_x = max(0, int(cx) - r)
                min_y = max(0, int(cy) - r)
                max_x = min(max_w, int(cx) + r + 1)
                max_y = min(max_h, int(cy) + r + 1)
            else:
                continue
            if max_x > min_x and max_y > min_y:
                bounds = self._merge_bounds(bounds, min_x, min_y, max_x, max_y)

        return bounds

    def _blend_overlay_roi(
        self,
        dst_bgr: np.ndarray,
        dst_alpha: np.ndarray,
        src_bgr: np.ndarray,
        src_alpha: np.ndarray,
        x: int,
        y: int,
    ) -> None:
        frame_h, frame_w = dst_bgr.shape[:2]
        src_h, src_w = src_bgr.shape[:2]
        src_x1 = max(0, -int(x))
        src_y1 = max(0, -int(y))
        dst_x1 = max(0, int(x))
        dst_y1 = max(0, int(y))
        dst_x2 = min(frame_w, int(x) + src_w)
        dst_y2 = min(frame_h, int(y) + src_h)
        if dst_x2 <= dst_x1 or dst_y2 <= dst_y1:
            return
        src_x2 = src_x1 + (dst_x2 - dst_x1)
        src_y2 = src_y1 + (dst_y2 - dst_y1)
        src_alpha_roi = src_alpha[src_y1:src_y2, src_x1:src_x2]
        mask = src_alpha_roi > 0
        if not np.any(mask):
            return
        dst_roi = dst_bgr[dst_y1:dst_y2, dst_x1:dst_x2]
        dst_alpha_roi = dst_alpha[dst_y1:dst_y2, dst_x1:dst_x2]
        src_roi = src_bgr[src_y1:src_y2, src_x1:src_x2]
        if np.any(src_alpha_roi[mask] < 255):
            src_pixels = src_roi[mask].astype(np.uint16)
            dst_pixels = dst_roi[mask].astype(np.uint16)
            alpha_values = src_alpha_roi[mask].astype(np.uint16)[:, None]
            dst_roi[mask] = ((src_pixels * alpha_values + dst_pixels * (255 - alpha_values) + 127) // 255).astype(np.uint8)
        else:
            dst_roi[mask] = src_roi[mask]
        np.maximum(dst_alpha_roi, src_alpha_roi, out=dst_alpha_roi)

    def _render_cached_overlay(
        self,
        width: int,
        height: int,
        *,
        patches=None,
        lines=None,
        shapes=None,
    ) -> Optional[dict]:
        patch_list = list(patches or [])
        line_list = list(lines or [])
        shape_list = list(shapes or [])
        if not patch_list and not line_list and not shape_list:
            return None
        if any(bool(patch.get("adaptive_contrast")) for patch in patch_list if patch):
            return {
                "mode": "patches",
                "patches": patch_list,
                "lines": line_list,
                "shapes": shape_list,
            }

        bounds = self._overlay_bounds_from_elements(
            width,
            height,
            patches=patch_list,
            lines=line_list,
            shapes=shape_list,
        )
        if bounds is None:
            return None
        x0, y0, x1, y1 = bounds
        overlay_w = max(1, int(x1 - x0))
        overlay_h = max(1, int(y1 - y0))
        overlay_bgr = np.zeros((overlay_h, overlay_w, 3), dtype=np.uint8)
        overlay_alpha = np.zeros((overlay_h, overlay_w), dtype=np.uint8)

        for p0, p1, color_rgb in line_list:
            color_bgr = tuple(int(c) for c in self._rgb_to_bgr(color_rgb))
            local_p0 = (int(p0[0]) - x0, int(p0[1]) - y0)
            local_p1 = (int(p1[0]) - x0, int(p1[1]) - y0)
            cv2.line(overlay_bgr, local_p0, local_p1, color_bgr, 1, cv2.LINE_AA)
            cv2.line(overlay_alpha, local_p0, local_p1, 255, 1, cv2.LINE_AA)

        for patch in patch_list:
            if not patch:
                continue
            patch_bgr = patch.get("array")
            patch_alpha = patch.get("alpha")
            if patch_bgr is None or patch_alpha is None or patch_bgr.size == 0:
                continue
            self._blend_overlay_roi(
                overlay_bgr,
                overlay_alpha,
                patch_bgr,
                patch_alpha,
                int(patch.get("x", 0)) - x0,
                int(patch.get("y", 0)) - y0,
            )

        for shape_kind, shape_data, shape_color in shape_list:
            color_bgr = self._rgb_to_bgr(shape_color)
            if shape_kind == "rect":
                x1, y1, x2, y2 = shape_data
                local_rect = ((int(x1) - x0, int(y1) - y0), (int(x2) - x0, int(y2) - y0))
                cv2.rectangle(overlay_bgr, local_rect[0], local_rect[1], color_bgr, 1, cv2.LINE_AA)
                cv2.rectangle(overlay_alpha, local_rect[0], local_rect[1], 255, 1, cv2.LINE_AA)
            elif shape_kind == "circle":
                cx, cy, radius = shape_data
                local_center = (int(cx) - x0, int(cy) - y0)
                cv2.circle(overlay_bgr, local_center, int(radius), color_bgr, -1, cv2.LINE_AA)
                cv2.circle(overlay_alpha, local_center, int(radius), 255, -1, cv2.LINE_AA)

        return {
            "mode": "image",
            "x": x0,
            "y": y0,
            "array": np.ascontiguousarray(overlay_bgr),
            "alpha": np.ascontiguousarray(overlay_alpha),
        }

    def _apply_cached_overlay(self, frame, overlay_cache: Optional[dict]) -> None:
        if not overlay_cache:
            return
        if overlay_cache.get("mode") == "image":
            self.apply_patches(frame, [overlay_cache])
            return
        for p0, p1, color_rgb in overlay_cache.get("lines", []):
            color_bgr = tuple(int(c) for c in self._rgb_to_bgr(color_rgb))
            cv2.line(frame, p0, p1, color_bgr, 1, cv2.LINE_AA)
        self.apply_patches(frame, overlay_cache.get("patches"))
        for shape_kind, shape_data, shape_color in overlay_cache.get("shapes", []):
            if shape_kind == "rect":
                x1, y1, x2, y2 = shape_data
                cv2.rectangle(frame, (x1, y1), (x2, y2), self._rgb_to_bgr(shape_color), 1, cv2.LINE_AA)
            elif shape_kind == "circle":
                cx, cy, radius = shape_data
                cv2.circle(frame, (cx, cy), radius, self._rgb_to_bgr(shape_color), -1, cv2.LINE_AA)

    def draw_branding(self, frame) -> None:
        h, w = frame.shape[:2]
        branding = self._get_branding_layout(w, h)
        brand_y_cursor = branding["brand_y"]
        cursor_x = branding["brand_x"]
        max_h = 0
        for char in branding["brand_text"]:
            self.draw_text(
                frame,
                char,
                (cursor_x, brand_y_cursor),
                font_role="brand",
                font_size=branding["brand_font_size"],
                color=self._hud_palette["text_primary"],
                anchor="lt",
                alpha=0.98,
            )
            char_w, char_h = self._measure_text(char, "brand", branding["brand_font_size"])
            cursor_x += char_w + branding["letter_gap"]
            max_h = max(max_h, char_h)
        if branding["slogan_text"]:
            self.draw_text(
                frame,
                branding["slogan_text"],
                (branding["brand_x"], branding["slogan_y"]),
                font_role="label",
                font_size=branding["slogan_font_size"],
                color=self._hud_palette["text_secondary"],
                anchor="lt",
                alpha=0.95,
            )

    def draw_hud_panels(self, frame, hud_data: dict) -> None:
        region_perf = {
            "static_brand_ms": 0.0,
            "static_left_labels_ms": 0.0,
            "static_bottom_titles_ms": 0.0,
            "static_lines_ms": 0.0,
            "dyn_left_values_ms": 0.0,
            "dyn_bcu_ms": 0.0,
            "dyn_ulm_ms": 0.0,
            "dyn_skr_ms": 0.0,
            "dyn_tgt_vel_ms": 0.0,
            "dyn_imu_primary_ms": 0.0,
            "dyn_imu_secondary_ms": 0.0,
            "dyn_wsds_ms": 0.0,
            "dyn_video_ms": 0.0,
            "fast_fps_ms": 0.0,
            "fast_datetime_ms": 0.0,
            "fast_link_ms": 0.0,
        }
        ulm_metrics = {
            "ulm_patch_w_px": 0.0,
            "ulm_patch_h_px": 0.0,
            "ulm_alpha_nz_kpx": 0.0,
            "ulm_alpha_opaque_kpx": 0.0,
            "ulm_alpha_partial_kpx": 0.0,
        }
        h, w = frame.shape[:2]
        branding = self._get_branding_layout(w, h)
        left_x = self._scale_x(w, 48)
        left_y = self._scale_y(h, 170)
        left_w = max(140, self._scale_x(w, 165))
        strip_h = max(104, self._scale_y(h, 132))
        strip_y = h - strip_h
        left_bottom = strip_y - self._scale_y(h, 26)
        divider_x = left_x + left_w + self._scale_x(w, 28)
        left_hud_center_x = (left_x + divider_x) // 2
        title_size = max(11, self._scale_y(h, 16))
        value_size = max(15, self._scale_y(h, 19))
        section_title_size = max(11, self._scale_y(h, 15))
        section_value_size = max(12, self._scale_y(h, 15))
        section_y = strip_y + self._scale_y(h, 18)
        section_value_y = section_y + self._scale_y(h, 28)
        top_right_margin = self._scale_x(w, 24)
        top_right_x = w - self._scale_x(w, 170)
        top_right_y = self._scale_y(h, 32)
        imu_primary = hud_data.get("imu_hud_primary") or {"title": "MOTION", "rows": []}
        imu_secondary = hud_data.get("imu_hud_secondary") or {"title": "NAV", "rows": []}
        imu_primary_rows = [(str(row.get("label") or ""), index) for index, row in enumerate(imu_primary.get("rows") or [])]
        imu_secondary_rows = [(str(row.get("label") or ""), index) for index, row in enumerate(imu_secondary.get("rows") or [])]

        static_key = (
            w,
            h,
            left_x,
            left_y,
            left_w,
            strip_y,
            divider_x,
            title_size,
            section_title_size,
            branding["brand_text"],
            branding["slogan_text"],
            str(imu_primary.get("title") or ""),
            tuple(label for label, _ in imu_primary_rows),
            str(imu_secondary.get("title") or ""),
            tuple(label for label, _ in imu_secondary_rows),
        )
        static_t0 = time.perf_counter()
        static_build_ms = 0.0
        if self._hud_static_overlay_key != static_key or self._hud_static_overlay_cache is None:
            static_build_t0 = time.perf_counter()
            static_lines = []
            static_patches = []
            static_patch_groups = {
                "static_brand_ms": [],
                "static_left_labels_ms": [],
                "static_bottom_titles_ms": [],
            }
            line_color = tuple(int(round(c * 0.40)) for c in self._hud_palette["divider"])
            line_dim = tuple(int(round(c * 0.24)) for c in self._hud_palette["divider"])
            static_lines.append(((divider_x, left_y), (divider_x, left_bottom), line_color))
            static_lines.append(((self._scale_x(w, 16), strip_y), (w - self._scale_x(w, 16), strip_y), line_color))

            brand_section_patches = []
            cursor_x = branding["brand_x"]
            for char in branding["brand_text"]:
                char_patch = self._build_text_patch(
                    char,
                    "brand",
                    branding["brand_font_size"],
                    self._hud_palette["text_primary"],
                    250,
                    cursor_x,
                    branding["brand_y"],
                    adaptive_contrast=False,
                )
                if char_patch is not None:
                    brand_section_patches.append(char_patch)
                char_w, _ = self._measure_text(char, "brand", branding["brand_font_size"])
                cursor_x += char_w + branding["letter_gap"]
            if branding["slogan_text"]:
                subtitle_patch = self._build_text_patch(
                    branding["slogan_text"],
                    "label",
                    branding["slogan_font_size"],
                    self._hud_palette["text_secondary"],
                    230,
                    branding["brand_x"],
                    branding["slogan_y"],
                    adaptive_contrast=False,
                )
                if subtitle_patch is not None:
                    brand_section_patches.append(subtitle_patch)
            if brand_section_patches:
                brand_overlay = self._render_cached_overlay(
                    w,
                    h,
                    patches=brand_section_patches,
                )
                if brand_overlay is not None:
                    static_patches.append(brand_overlay)
                    static_patch_groups["static_brand_ms"].append(brand_overlay)
                else:
                    static_patches.extend(brand_section_patches)
                    static_patch_groups["static_brand_ms"].extend(brand_section_patches)

            y_static = left_y
            item_gap = max(24, self._scale_y(h, 30))
            label_value_gap = max(6, self._scale_y(h, 8))
            for label in ("RANGE", "AZIMUTH", "ELEVATION", "FOV", "MODE", "TRACKING STATUS", "TRACKING PROFILE"):
                label_patch = self._build_text_patch(
                    label,
                    "label",
                    title_size,
                    self._hud_palette["text_secondary"],
                    225,
                    left_x,
                    y_static,
                )
                if label_patch is not None:
                    static_patches.append(label_patch)
                    static_patch_groups["static_left_labels_ms"].append(label_patch)
                label_h = self._measure_text(label, "label", title_size)[1]
                value_h = self._measure_text("000.0 m", "numeric", value_size)[1]
                y_static += label_h + label_value_gap + value_h + item_gap

            bottom_unit_width = 150
            bottom_sections = [
                {"title": "ULM", "kind": "ulm", "width_units": 5},
                {"title": "SKR", "rows": [("TGT SPD", 0), ("CHASE", 1), ("HEAT FIL", 2)], "value_offset": 72, "width_units": 1},
                {"title": "TGT VEL", "rows": [("HOR", 0), ("VER", 1), ("SLIP", 2)], "value_offset": 44, "width_units": 1},
                {"title": str(imu_primary.get("title") or "MOTION"), "rows": imu_primary_rows, "value_offset": 52, "width_units": 1},
                {"title": str(imu_secondary.get("title") or "NAV"), "rows": imu_secondary_rows, "value_offset": 44, "width_units": 1},
                {"title": "WSDS", "rows": [("WIND SPD", 0), ("WIND DIR", 1)], "value_offset": 78, "width_units": 1},
                {"title": "VIDEO", "rows": [("SRC", 0), ("FPS", 1), ("RES", 2)], "value_offset": 66, "width_units": 1},
            ]
            total_bottom_width = self._scale_x(w, bottom_unit_width * sum(int(section.get("width_units", 1)) for section in bottom_sections))
            current_x = max(0, (w - total_bottom_width) // 2)
            for index, section in enumerate(bottom_sections):
                title = section["title"]
                rows = section.get("rows", [])
                section_width = self._scale_x(w, bottom_unit_width * int(section.get("width_units", 1)))
                section_static_patches = []
                if section.get("kind") != "ulm":
                    title_patch = self._build_text_patch(
                        title,
                        "label",
                        section_title_size,
                        self._hud_palette["text_secondary"],
                        225,
                        current_x,
                        section_y,
                        adaptive_contrast=False,
                    )
                    if title_patch is not None:
                        section_static_patches.append(title_patch)
                if section.get("kind") != "ulm":
                    row_y = section_value_y
                    for row_label, _ in rows:
                        row_font_size = max(10, section_title_size - 1)
                        row_patch = self._build_text_patch(
                            row_label,
                            "label",
                            row_font_size,
                            self._hud_palette["text_secondary"],
                            220,
                            current_x,
                            row_y,
                            adaptive_contrast=False,
                        )
                        if row_patch is not None:
                            section_static_patches.append(row_patch)
                        row_y += self._scale_y(h, 24)
                if section_static_patches:
                    bottom_overlay = self._render_cached_overlay(
                        w,
                        h,
                        patches=section_static_patches,
                    )
                    if bottom_overlay is not None:
                        static_patches.append(bottom_overlay)
                        static_patch_groups["static_bottom_titles_ms"].append(bottom_overlay)
                    else:
                        static_patches.extend(section_static_patches)
                        static_patch_groups["static_bottom_titles_ms"].extend(section_static_patches)
                if index < len(bottom_sections) - 1:
                    sep_x = current_x + section_width - self._scale_x(w, 14)
                    static_lines.append(((sep_x, strip_y + self._scale_y(h, 14)), (sep_x, h - self._scale_y(h, 18)), line_dim))
                current_x += section_width
            self._hud_static_overlay_cache = {
                "lines": static_lines,
                "patches": static_patches,
                "patch_groups": static_patch_groups,
            }
            self._hud_static_overlay_key = static_key
            static_build_ms = (time.perf_counter() - static_build_t0) * 1000.0

        static_blit_t0 = time.perf_counter()
        if self._hud_static_overlay_cache is not None:
            static_lines_t0 = time.perf_counter()
            for p0, p1, color_rgb in self._hud_static_overlay_cache["lines"]:
                color_bgr = tuple(int(c) for c in self._rgb_to_bgr(color_rgb))
                cv2.line(frame, p0, p1, color_bgr, 1, cv2.LINE_AA)
            region_perf["static_lines_ms"] = (time.perf_counter() - static_lines_t0) * 1000.0
            for perf_key, group_patches in self._hud_static_overlay_cache.get("patch_groups", {}).items():
                group_t0 = time.perf_counter()
                self.apply_patches(frame, group_patches)
                region_perf[perf_key] = (time.perf_counter() - group_t0) * 1000.0
        static_blit_ms = (time.perf_counter() - static_blit_t0) * 1000.0
        self._hud_perf_last_static_build_ms = static_build_ms
        self._hud_perf_last_static_blit_ms = static_blit_ms
        self._hud_perf_last_static_ms = (time.perf_counter() - static_t0) * 1000.0

        dynamic_t0 = time.perf_counter()
        dynamic_build_ms = 0.0
        dynamic_main_ms = 0.0
        dynamic_fast_ms = 0.0
        date_font_size = max(12, self._scale_y(h, 16))
        tracking_status_text = str(hud_data["tracking_status"]).upper()
        if tracking_status_text == "LOCKED":
            health_color = self._hud_palette["health"]
        else:
            health_color = self._hud_palette["text_primary"]
        article_statuses = hud_data.get("article_statuses", {})
        bcu_statuses = hud_data.get("bcu_statuses", {})
        ulm_enabled = hud_data.get("ulm_enabled", {})
        misfire_visible = int(time.time()) % 2 == 0
        bcu_request_active = bool(hud_data.get("bcu_request_active"))
        bcu_request_flash_period_ms = max(1, int(hud_data.get("bcu_request_flash_period_ms", 500) or 500))
        bcu_request_visible = (
            bcu_request_active
            and ((int(time.time() * 1000.0) // bcu_request_flash_period_ms) % 2 == 0)
        )
        bcu_puncture_timer_active = bool(hud_data.get("bcu_puncture_timer_active"))
        bcu_puncture_timer_remaining_sec = max(0.0, float(hud_data.get("bcu_puncture_timer_remaining_sec", 0.0) or 0.0))
        bcu_puncture_timer_display = str(int(math.ceil(bcu_puncture_timer_remaining_sec))) if bcu_puncture_timer_active else ""
        dynamic_key = (
            w,
            h,
            title_size,
            value_size,
            section_value_size,
            hud_data["range"],
            hud_data["azimuth"],
            hud_data["elevation"],
            hud_data["fov"],
            hud_data["mode"],
            hud_data["tracking_status"],
            hud_data["tracking_profile"],
            tuple((label, str(article_statuses.get(label, ""))) for label in ("M1.4", "M1.2", "M1.1", "M1.3", "M2.4", "M2.2", "M2.1", "M2.3")),
            tuple((group, str(bcu_statuses.get(group, ""))) for group in ("TOP_LFT", "TOP_RGHT", "BTM_LFT", "BTM_RGHT")),
            tuple((key, bool(ulm_enabled.get(key))) for key in ("First_Left", "First_Right", "Second_Left", "Second_Right")),
            bool(misfire_visible),
            bool(bcu_request_visible),
            str(bcu_puncture_timer_display),
            tuple(str(row.get("value") or "") for row in (imu_primary.get("rows") or [])),
            tuple(str(row.get("value") or "") for row in (imu_secondary.get("rows") or [])),
            hud_data["wsds_wind_spd"],
            hud_data["wsds_wind_dir"],
            hud_data["video_src"],
            hud_data["res"],
            hud_data["skr_tgt_spd"],
            hud_data["skr_chase"],
            hud_data["skr_heat_fil"],
            hud_data["tgt_vel_hor"],
            hud_data["tgt_vel_ver"],
            hud_data["tgt_vel_slip"],
        )
        if self._hud_dynamic_overlay_key != dynamic_key or self._hud_dynamic_overlay_cache is None:
            dynamic_build_t0 = time.perf_counter()
            dynamic_patches = []
            dynamic_patch_groups = {
                "dyn_left_values_ms": [],
                "dyn_bcu_ms": [],
                "dyn_ulm_ms": [],
                "dyn_skr_ms": [],
                "dyn_tgt_vel_ms": [],
                "dyn_imu_primary_ms": [],
                "dyn_imu_secondary_ms": [],
                "dyn_wsds_ms": [],
                "dyn_video_ms": [],
            }
            item_gap = max(24, self._scale_y(h, 30))
            label_value_gap = max(6, self._scale_y(h, 8))
            y = left_y
            for label, value, value_color in (
                ("RANGE", hud_data["range"], None),
                ("AZIMUTH", hud_data["azimuth"], None),
                ("ELEVATION", hud_data["elevation"], None),
                ("FOV", hud_data["fov"], None),
                ("MODE", hud_data["mode"], None),
                ("TRACKING STATUS", hud_data["tracking_status"], health_color),
                ("TRACKING PROFILE", hud_data["tracking_profile"], None),
            ):
                label_h = self._measure_text(label, "label", title_size)[1]
                value_patch = self._build_text_patch(
                    value,
                    "numeric",
                    value_size,
                    value_color or self._hud_palette["text_primary"],
                    250,
                    left_x,
                    y + label_h + label_value_gap,
                )
                if value_patch is not None:
                    dynamic_patches.append(value_patch)
                    dynamic_patch_groups["dyn_left_values_ms"].append(value_patch)
                value_h = self._measure_text(value, "numeric", value_size)[1]
                y += label_h + label_value_gap + value_h + item_gap

            if bcu_request_visible:
                bcu_text = "BCU"
                bcu_font_size = max(20, self._scale_y(h, 34))
                bcu_text_w, bcu_text_h = self._measure_text(bcu_text, "brand", bcu_font_size)
                bcu_text_x = max(0, (w - bcu_text_w) // 2)
                bcu_text_y = max(self._scale_y(h, 94), self._scale_y(h, 80) + self._scale_y(h, 14))
                bcu_color = (255, 222, 64)
                for x_offset in (0, 1):
                    value_patch = self._build_text_patch(
                        bcu_text,
                        "brand",
                        bcu_font_size,
                        bcu_color,
                        255,
                        bcu_text_x + x_offset,
                        bcu_text_y,
                    )
                    if value_patch is not None:
                        dynamic_patches.append(value_patch)
                        dynamic_patch_groups["dyn_bcu_ms"].append(value_patch)

            bottom_unit_width = 150
            bottom_dynamic_sections = [
                {"kind": "ulm", "width_units": 5},
                {"values": [hud_data["skr_tgt_spd"], hud_data["skr_chase"], hud_data["skr_heat_fil"]], "value_offset": 72, "width_units": 1},
                {"values": [hud_data["tgt_vel_hor"], hud_data["tgt_vel_ver"], hud_data["tgt_vel_slip"]], "value_offset": 44, "width_units": 1},
                {"values": [str(row.get("value") or "") for row in (imu_primary.get("rows") or [])], "value_offset": 52, "width_units": 1},
                {"values": [str(row.get("value") or "") for row in (imu_secondary.get("rows") or [])], "value_offset": 44, "width_units": 1},
                {"values": [hud_data["wsds_wind_spd"], hud_data["wsds_wind_dir"]], "value_offset": 78, "width_units": 1},
                {"values": [hud_data["video_src"], "", hud_data["res"]], "value_offset": 66, "width_units": 1},
            ]
            bottom_section_perf_keys = [
                "dyn_ulm_ms",
                "dyn_skr_ms",
                "dyn_tgt_vel_ms",
                "dyn_imu_primary_ms",
                "dyn_imu_secondary_ms",
                "dyn_wsds_ms",
                "dyn_video_ms",
            ]
            total_bottom_width = self._scale_x(w, bottom_unit_width * sum(int(section.get("width_units", 1)) for section in bottom_dynamic_sections))
            current_x = max(0, (w - total_bottom_width) // 2)
            for section_index, section in enumerate(bottom_dynamic_sections):
                section_width = self._scale_x(w, bottom_unit_width * int(section.get("width_units", 1)))
                if section.get("kind") == "ulm":
                    ulm_patch = self._build_ulm_section_patch(
                        section_width,
                        max(1, h - section_y - self._scale_y(h, 14)),
                        ulm_enabled=ulm_enabled,
                        article_statuses=article_statuses,
                        bcu_statuses=bcu_statuses,
                        misfire_visible=misfire_visible,
                        bcu_puncture_timer_active=bcu_puncture_timer_active,
                        bcu_puncture_timer_remaining_sec=bcu_puncture_timer_remaining_sec,
                        timer_label_font_size=title_size,
                        timer_font_size=max(36, self._scale_y(h, 58)),
                    )
                    if ulm_patch is not None:
                        if ulm_patch.get("kind") == "patch_group":
                            for group_patch in ulm_patch.get("patches", []):
                                group_patch["x"] = current_x + int(group_patch.get("x", 0))
                                group_patch["y"] = section_y + int(group_patch.get("y", 0))
                                dynamic_patches.append(group_patch)
                                dynamic_patch_groups[bottom_section_perf_keys[section_index]].append(group_patch)
                        else:
                            ulm_patch["x"] = current_x + int(ulm_patch.get("x", 0))
                            ulm_patch["y"] = section_y + int(ulm_patch.get("y", 0))
                            dynamic_patches.append(ulm_patch)
                            dynamic_patch_groups[bottom_section_perf_keys[section_index]].append(ulm_patch)
                    current_x += section_width
                else:
                    row_y = section_value_y
                    x_offset = self._scale_x(w, section["value_offset"])
                    for row_value in section["values"]:
                        value_patch = self._build_text_patch(
                            row_value,
                            "numeric",
                            section_value_size,
                            self._hud_palette["text_primary"],
                            250,
                            current_x + x_offset,
                            row_y,
                        )
                        if value_patch is not None:
                            dynamic_patches.append(value_patch)
                            dynamic_patch_groups[bottom_section_perf_keys[section_index]].append(value_patch)
                        row_y += self._scale_y(h, 24)
                    current_x += section_width
            self._hud_dynamic_overlay_cache = {
                "patches": dynamic_patches,
                "shapes": [],
                "patch_groups": dynamic_patch_groups,
            }
            self._hud_dynamic_overlay_key = dynamic_key
            dynamic_build_ms += (time.perf_counter() - dynamic_build_t0) * 1000.0

        fast_dynamic_key = (
            w,
            h,
            section_value_size,
            date_font_size,
            branding["link_y"],
            branding["brand_x"],
            hud_data["fps"],
            hud_data["date"],
            hud_data["time"],
            bool(hud_data["link_wcs"]),
            bool(hud_data["link_lcs"]),
            bool(hud_data["link_cam"]),
        )
        if self._hud_dynamic_fast_overlay_key != fast_dynamic_key or self._hud_dynamic_fast_overlay_cache is None:
            fast_dynamic_build_t0 = time.perf_counter()
            fast_dynamic_patches = []
            fast_dynamic_shapes = []
            fast_patch_groups = {
                "fast_fps_ms": [],
                "fast_datetime_ms": [],
                "fast_link_ms": [],
            }

            bottom_unit_width = 150
            total_bottom_width = self._scale_x(w, bottom_unit_width * 11)
            video_section_x = max(0, (w - total_bottom_width) // 2) + self._scale_x(w, bottom_unit_width * 10)
            fps_value_x = video_section_x + self._scale_x(w, 66)
            fps_value_y = section_value_y + self._scale_y(h, 24)
            fps_patch = self._build_text_patch(
                hud_data["fps"],
                "numeric",
                section_value_size,
                self._hud_palette["text_primary"],
                250,
                fps_value_x,
                fps_value_y,
            )
            if fps_patch is not None:
                fast_dynamic_patches.append(fps_patch)
                fast_patch_groups["fast_fps_ms"].append(fps_patch)

            date_text_w, _ = self._measure_text(hud_data["date"], "numeric", date_font_size)
            time_text_w, _ = self._measure_text(hud_data["time"], "numeric", date_font_size)
            date_block_w = max(date_text_w, time_text_w)
            date_center_x = w - top_right_margin - (date_block_w / 2.0)
            date_x = int(round(date_center_x - (date_text_w / 2.0)))
            time_x = int(round(date_center_x - (time_text_w / 2.0)))

            date_patch = self._build_text_patch(
                hud_data["date"],
                "numeric",
                date_font_size,
                self._hud_palette["text_primary"],
                247,
                date_x,
                top_right_y,
            )
            if date_patch is not None:
                fast_dynamic_patches.append(date_patch)
                fast_patch_groups["fast_datetime_ms"].append(date_patch)
            time_patch = self._build_text_patch(
                hud_data["time"],
                "numeric",
                date_font_size,
                self._hud_palette["text_primary"],
                247,
                time_x,
                top_right_y + self._scale_y(h, 28),
            )
            if time_patch is not None:
                fast_dynamic_patches.append(time_patch)
                fast_patch_groups["fast_datetime_ms"].append(time_patch)

            pill_font_size = max(12, self._scale_y(h, 16))
            pad_x = max(10, self._scale_x(w, 12))
            pad_y = max(6, self._scale_y(h, 6))
            dot_r = max(4, self._scale_y(h, 5))
            pill_y = branding["link_y"]
            pill_gap = self._scale_x(w, 10)
            link_states = [
                ("WCS", bool(hud_data["link_wcs"])),
                ("LCS", bool(hud_data["link_lcs"])),
                ("CAM", bool(hud_data["link_cam"])),
            ]
            pill_specs = []
            total_pill_width = 0
            for label, is_ok in link_states:
                pill_text_w, pill_text_h = self._measure_text(label, "label", pill_font_size)
                pill_w = pill_text_w + pad_x * 2 + dot_r * 2 + max(8, dot_r * 2)
                pill_h = pill_text_h + pad_y * 2
                pill_specs.append((label, is_ok, pill_w, pill_h))
                total_pill_width += pill_w
            total_pill_width += pill_gap * max(0, len(pill_specs) - 1)
            pill_x = branding["brand_x"]
            for label, is_ok, pill_w, pill_h in pill_specs:
                link_patch = self._build_text_patch(
                    label,
                    "label",
                    pill_font_size,
                    self._hud_palette["text_primary"],
                    250,
                    pill_x + pad_x,
                    pill_y + pad_y,
                )
                if link_patch is not None:
                    fast_dynamic_patches.append(link_patch)
                    fast_patch_groups["fast_link_ms"].append(link_patch)
                fast_dynamic_shapes.append(("rect", (pill_x, pill_y, pill_x + pill_w, pill_y + pill_h), tuple(int(round(channel * 0.45)) for channel in self._hud_palette["panel_border"])))
                fast_dynamic_shapes.append(("circle", (pill_x + pill_w - pad_x - dot_r, pill_y + pill_h // 2, dot_r), self._hud_palette["health"] if is_ok else self._hud_palette["warning"]))
                pill_x += pill_w + pill_gap

            self._hud_dynamic_fast_overlay_cache = {
                "patches": fast_dynamic_patches,
                "shapes": fast_dynamic_shapes,
                "patch_groups": fast_patch_groups,
            }
            self._hud_dynamic_fast_overlay_key = fast_dynamic_key
            dynamic_build_ms += (time.perf_counter() - fast_dynamic_build_t0) * 1000.0

        dynamic_blit_t0 = time.perf_counter()
        dynamic_main_t0 = time.perf_counter()
        if self._hud_dynamic_overlay_cache is not None:
            for perf_key, group_patches in self._hud_dynamic_overlay_cache.get("patch_groups", {}).items():
                if perf_key == "dyn_ulm_ms" and group_patches:
                    min_x = None
                    min_y = None
                    max_x = None
                    max_y = None
                    nz_count = 0
                    opaque_count = 0
                    partial_count = 0
                    for ulm_patch in group_patches:
                        ulm_alpha = ulm_patch.get("alpha")
                        ulm_array = ulm_patch.get("array")
                        if ulm_alpha is None or ulm_array is None or getattr(ulm_alpha, "size", 0) <= 0:
                            continue
                        alpha_u8 = np.asarray(ulm_alpha)
                        patch_h_px, patch_w_px = alpha_u8.shape[:2]
                        patch_x = int(ulm_patch.get("x", 0))
                        patch_y = int(ulm_patch.get("y", 0))
                        min_x = patch_x if min_x is None else min(min_x, patch_x)
                        min_y = patch_y if min_y is None else min(min_y, patch_y)
                        max_x = (patch_x + patch_w_px) if max_x is None else max(max_x, patch_x + patch_w_px)
                        max_y = (patch_y + patch_h_px) if max_y is None else max(max_y, patch_y + patch_h_px)
                        patch_nz = int(np.count_nonzero(alpha_u8 > 0))
                        patch_opaque = int(np.count_nonzero(alpha_u8 == 255))
                        nz_count += patch_nz
                        opaque_count += patch_opaque
                        partial_count += max(0, patch_nz - patch_opaque)
                    if min_x is not None and min_y is not None and max_x is not None and max_y is not None:
                        ulm_metrics["ulm_patch_w_px"] = float(max_x - min_x)
                        ulm_metrics["ulm_patch_h_px"] = float(max_y - min_y)
                        ulm_metrics["ulm_alpha_nz_kpx"] = float(nz_count) / 1000.0
                        ulm_metrics["ulm_alpha_opaque_kpx"] = float(opaque_count) / 1000.0
                        ulm_metrics["ulm_alpha_partial_kpx"] = float(partial_count) / 1000.0
                group_t0 = time.perf_counter()
                self.apply_patches(frame, group_patches)
                region_perf[perf_key] = (time.perf_counter() - group_t0) * 1000.0
        dynamic_main_ms = (time.perf_counter() - dynamic_main_t0) * 1000.0
        dynamic_fast_t0 = time.perf_counter()
        if self._hud_dynamic_fast_overlay_cache is not None:
            for perf_key, group_patches in self._hud_dynamic_fast_overlay_cache.get("patch_groups", {}).items():
                group_t0 = time.perf_counter()
                self.apply_patches(frame, group_patches)
                region_perf[perf_key] = (time.perf_counter() - group_t0) * 1000.0
            link_shape_t0 = time.perf_counter()
            for shape_kind, shape_data, shape_color in self._hud_dynamic_fast_overlay_cache["shapes"]:
                if shape_kind == "rect":
                    x1, y1, x2, y2 = shape_data
                    cv2.rectangle(frame, (x1, y1), (x2, y2), self._rgb_to_bgr(shape_color), 1, cv2.LINE_AA)
                elif shape_kind == "circle":
                    cx, cy, radius = shape_data
                    cv2.circle(frame, (cx, cy), radius, self._rgb_to_bgr(shape_color), -1, cv2.LINE_AA)
            region_perf["fast_link_ms"] += (time.perf_counter() - link_shape_t0) * 1000.0
        dynamic_fast_ms = (time.perf_counter() - dynamic_fast_t0) * 1000.0
        dynamic_blit_ms = (time.perf_counter() - dynamic_blit_t0) * 1000.0
        if bool(hud_data.get("combat_glyph_active")):
            self._draw_combat_glyph(frame, hud_data, center_x=left_hud_center_x, strip_y=strip_y)
        self._hud_perf_last_dynamic_build_ms = dynamic_build_ms
        self._hud_perf_last_dynamic_blit_ms = dynamic_blit_ms
        self._hud_perf_last_dynamic_main_ms = dynamic_main_ms
        self._hud_perf_last_dynamic_fast_ms = dynamic_fast_ms
        self._hud_perf_last_regions_ms = region_perf
        self._hud_perf_last_ulm_metrics = ulm_metrics
        self._hud_perf_last_dynamic_ms = (time.perf_counter() - dynamic_t0) * 1000.0
        return

    def _draw_combat_glyph(self, frame, hud_data: dict, *, center_x: int, strip_y: int) -> None:
        h, w = frame.shape[:2]
        color_major = self._rgb_to_bgr(self._hud_palette["text_primary"])
        flare_color = self._rgb_to_bgr(tuple(int(round(c * 0.88)) for c in self._hud_palette["warning"]))
        base_y = strip_y - self._scale_y(h, 14)
        box_w = max(self._scale_x(w, 92), 84)
        box_h = max(self._scale_y(h, 92), 84)
        x0 = max(0, center_x - box_w // 2)
        y0 = max(0, base_y - box_h)
        y1 = min(h - 1, base_y)

        target_kind = "aircraft" if str(hud_data.get("skr_tgt_spd", "")).upper() == "FAST" else "drone"
        chase_mode = str(hud_data.get("skr_chase", "")).upper()
        heat_on = str(hud_data.get("skr_heat_fil", "")).upper() == "ON"
        target_center_x = center_x
        igla_center_y = y1 - max(28, self._scale_y(h, 34))
        target_sprite_name = "jf17" if target_kind == "aircraft" else "burraq"
        target_sprite = self._get_combat_glyph_sprite(target_sprite_name, color_major)
        igla_sprite = self._get_combat_glyph_sprite("igla-s", color_major)
        target_h = max(51, self._scale_y(h, 60))
        igla_h = max(60, self._scale_y(h, 74))
        target_gap = max(12, int(round(igla_h * 0.5)))
        target_center_y = int(round(igla_center_y - (igla_h / 2.0) - target_gap - (target_h / 2.0)))
        self._draw_combat_sprite(
            frame,
            target_sprite,
            center=(target_center_x, target_center_y),
            target_height=target_h,
            flip_vertical=(chase_mode == "HEAD"),
        )
        self._draw_combat_sprite(
            frame,
            igla_sprite,
            center=(center_x, igla_center_y),
            target_height=igla_h,
            flip_vertical=False,
        )
        if heat_on:
            self._draw_target_flares(frame, target_center_x, target_center_y, flare_color)

    def _get_combat_glyph_sprite(
        self,
        sprite_name: str,
        color_bgr: Tuple[int, int, int],
    ) -> Optional[np.ndarray]:
        cache_key = (str(sprite_name), tuple(int(c) for c in color_bgr))
        cached = self._combat_glyph_cache.get(cache_key)
        if cached is not None:
            return cached.copy()

        path = self._combat_glyph_paths.get(str(sprite_name))
        if not path or not os.path.exists(path):
            return None
        raw = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if raw is None or raw.size == 0:
            return None
        if raw.ndim == 2:
            gray = raw
            alpha = np.clip(255 - gray.astype(np.int16), 0, 255).astype(np.uint8)
        else:
            if raw.shape[2] == 4:
                src_alpha = raw[:, :, 3]
                alpha = src_alpha.copy()
            else:
                bgr = raw[:, :, :3]
                src_alpha = np.full(raw.shape[:2], 255, dtype=np.uint8)
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                alpha = (((255 - gray.astype(np.int16)) * src_alpha.astype(np.int16)) // 255).clip(0, 255).astype(np.uint8)
        alpha = np.where(alpha >= 12, alpha, 0).astype(np.uint8)
        if not np.any(alpha):
            return None
        ys, xs = np.nonzero(alpha)
        min_y = int(ys.min())
        max_y = int(ys.max()) + 1
        min_x = int(xs.min())
        max_x = int(xs.max()) + 1
        alpha = alpha[min_y:max_y, min_x:max_x]
        sprite = np.zeros((alpha.shape[0], alpha.shape[1], 4), dtype=np.uint8)
        sprite[:, :, 0] = int(color_bgr[0])
        sprite[:, :, 1] = int(color_bgr[1])
        sprite[:, :, 2] = int(color_bgr[2])
        sprite[:, :, 3] = alpha
        self._combat_glyph_cache[cache_key] = sprite.copy()
        return sprite

    def _draw_combat_sprite(
        self,
        frame,
        sprite_rgba: Optional[np.ndarray],
        *,
        center: Tuple[int, int],
        target_height: int,
        flip_vertical: bool = False,
    ) -> None:
        if sprite_rgba is None or sprite_rgba.size == 0:
            return
        sprite = sprite_rgba.copy()
        if flip_vertical:
            sprite = cv2.flip(sprite, 0)
        src_h, src_w = sprite.shape[:2]
        if src_h <= 0 or src_w <= 0:
            return
        target_h = max(8, int(target_height))
        target_w = max(8, int(round((float(src_w) / float(src_h)) * target_h)))
        resized = cv2.resize(sprite, (target_w, target_h), interpolation=cv2.INTER_AREA if target_h < src_h else cv2.INTER_LINEAR)
        x = int(round(center[0] - target_w / 2.0))
        y = int(round(center[1] - target_h / 2.0))
        patch = self._make_roi_patch(resized, x, y, adaptive_contrast=False)
        if patch is not None:
            self.apply_patches(frame, [patch])

    def _draw_igla_s_glyph(
        self,
        frame,
        *,
        center_x: int,
        y_top: int,
        y_bottom: int,
        color_major: Tuple[int, int, int],
        color_minor: Tuple[int, int, int],
    ) -> None:
        h, w = frame.shape[:2]
        total_h = max(34, y_bottom - y_top)
        body_half = max(4, self._scale_x(w, 5))
        wide_half = max(5, self._scale_x(w, 6))
        fin_half = max(9, self._scale_x(w, 11))
        nose_h = max(8, int(round(total_h * 0.18)))
        fore_h = max(8, int(round(total_h * 0.18)))
        upper_body_h = max(9, int(round(total_h * 0.22)))
        band_h = max(2, self._scale_y(h, 2))
        lower_body_h = max(10, int(round(total_h * 0.24)))
        aft_h = max(6, total_h - (nose_h + fore_h + upper_body_h + band_h + lower_body_h))

        nose_tip_y = y_top
        nose_base_y = nose_tip_y + nose_h
        fore_base_y = nose_base_y + fore_h
        upper_base_y = fore_base_y + upper_body_h
        band_base_y = upper_base_y + band_h
        lower_base_y = band_base_y + lower_body_h
        aft_base_y = y_bottom

        nose_pts = np.array(
            [
                [center_x, nose_tip_y],
                [center_x - wide_half, nose_tip_y + nose_h // 2],
                [center_x - wide_half, nose_base_y],
                [center_x + wide_half, nose_base_y],
                [center_x + wide_half, nose_tip_y + nose_h // 2],
            ],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        cv2.fillPoly(frame, [nose_pts], color_major, cv2.LINE_AA)

        cv2.rectangle(frame, (center_x - wide_half, nose_base_y), (center_x + wide_half, fore_base_y), color_major, -1, cv2.LINE_AA)
        cv2.rectangle(frame, (center_x - body_half, fore_base_y), (center_x + body_half, upper_base_y), color_major, -1, cv2.LINE_AA)
        cv2.rectangle(frame, (center_x - body_half, band_base_y), (center_x + body_half, lower_base_y), color_major, -1, cv2.LINE_AA)

        aft_pts = np.array(
            [
                [center_x - body_half, lower_base_y],
                [center_x + body_half, lower_base_y],
                [center_x + wide_half, aft_base_y - self._scale_y(h, 3)],
                [center_x + max(3, self._scale_x(w, 3)), aft_base_y],
                [center_x - max(3, self._scale_x(w, 3)), aft_base_y],
                [center_x - wide_half, aft_base_y - self._scale_y(h, 3)],
            ],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        cv2.fillPoly(frame, [aft_pts], color_major, cv2.LINE_AA)

        fin_y0 = nose_base_y + max(4, self._scale_y(h, 5))
        fin_y1 = fore_base_y
        left_fore_fin = np.array(
            [
                [center_x - wide_half, fin_y0],
                [center_x - fin_half, fin_y1 - self._scale_y(h, 1)],
                [center_x - fin_half, fin_y1],
                [center_x - wide_half + 1, fin_y1],
            ],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        right_fore_fin = np.array(
            [
                [center_x + wide_half, fin_y0],
                [center_x + fin_half, fin_y1 - self._scale_y(h, 1)],
                [center_x + fin_half, fin_y1],
                [center_x + wide_half - 1, fin_y1],
            ],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        cv2.fillPoly(frame, [left_fore_fin, right_fore_fin], color_major, cv2.LINE_AA)

        tail_fin_y0 = lower_base_y - max(4, self._scale_y(h, 5))
        tail_fin_y1 = aft_base_y - self._scale_y(h, 2)
        left_tail_fin = np.array(
            [
                [center_x - body_half, tail_fin_y0],
                [center_x - fin_half, tail_fin_y1],
                [center_x - body_half - self._scale_x(w, 1), tail_fin_y1],
            ],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        right_tail_fin = np.array(
            [
                [center_x + body_half, tail_fin_y0],
                [center_x + fin_half, tail_fin_y1],
                [center_x + body_half + self._scale_x(w, 1), tail_fin_y1],
            ],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        cv2.fillPoly(frame, [left_tail_fin, right_tail_fin], color_major, cv2.LINE_AA)

        inner_channel = max(1, self._scale_x(w, 1))
        inner_top = nose_base_y + max(2, self._scale_y(h, 2))
        inner_bottom = fore_base_y - max(2, self._scale_y(h, 2))
        cv2.line(frame, (center_x, inner_top), (center_x, inner_bottom), color_minor, 1, cv2.LINE_AA)
        cv2.line(frame, (center_x - inner_channel, inner_top + self._scale_y(h, 2)), (center_x - inner_channel, inner_bottom - self._scale_y(h, 1)), color_minor, 1, cv2.LINE_AA)
        cv2.line(frame, (center_x + inner_channel, inner_top + self._scale_y(h, 2)), (center_x + inner_channel, inner_bottom - self._scale_y(h, 1)), color_minor, 1, cv2.LINE_AA)
        cv2.line(frame, (center_x - wide_half, upper_base_y), (center_x + wide_half, upper_base_y), color_minor, 1, cv2.LINE_AA)

        nozzle_top = aft_base_y - self._scale_y(h, 6)
        cv2.line(frame, (center_x - inner_channel, nozzle_top), (center_x - inner_channel, aft_base_y - 1), color_minor, 1, cv2.LINE_AA)
        cv2.line(frame, (center_x + inner_channel, nozzle_top), (center_x + inner_channel, aft_base_y - 1), color_minor, 1, cv2.LINE_AA)
        cv2.line(frame, (center_x, nozzle_top - self._scale_y(h, 1)), (center_x, aft_base_y - 1), color_minor, 1, cv2.LINE_AA)

    def _stroke_polyline(
        self,
        frame,
        points: Sequence[Tuple[int, int]],
        color_bgr: Tuple[int, int, int],
        *,
        closed: bool = False,
        thickness: int = 1,
    ) -> None:
        if len(points) < 2:
            return
        point_array = np.array(points, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(frame, [point_array], closed, color_bgr, thickness, cv2.LINE_AA)

    def _draw_aircraft_target_glyph(
        self,
        frame,
        cx: int,
        cy: int,
        chase_mode: str,
        color_major: Tuple[int, int, int],
        color_minor: Tuple[int, int, int],
    ) -> None:
        h, w = frame.shape[:2]
        scale_x = max(14, self._scale_x(w, 18))
        scale_y = max(14, self._scale_y(h, 18))
        planform = [
            (0.0, -2.55),
            (-0.18, -2.20),
            (-0.22, -1.10),
            (-0.55, -1.00),
            (-0.78, -0.20),
            (-0.80, 0.35),
            (-2.15, 1.55),
            (-2.15, 1.10),
            (-2.22, 0.95),
            (-2.26, 1.05),
            (-2.26, 1.95),
            (-2.20, 2.02),
            (-2.15, 1.95),
            (-2.15, 1.58),
            (-0.55, 1.62),
            (-0.55, 2.20),
            (-1.38, 3.02),
            (-1.28, 3.30),
            (-0.58, 3.28),
            (-0.22, 2.72),
            (-0.12, 3.48),
            (0.12, 3.48),
            (0.22, 2.72),
            (0.58, 3.28),
            (1.28, 3.30),
            (1.38, 3.02),
            (0.55, 2.20),
            (0.55, 1.62),
            (2.15, 1.58),
            (2.15, 1.95),
            (2.20, 2.02),
            (2.26, 1.95),
            (2.26, 1.05),
            (2.22, 0.95),
            (2.15, 1.10),
            (2.15, 1.55),
            (0.80, 0.35),
            (0.78, -0.20),
            (0.55, -1.00),
            (0.22, -1.10),
            (0.18, -2.20),
            (0.0, -2.55),
        ]
        if chase_mode == "HEAD":
            planform = [(px, -py) for px, py in planform]
        points = np.array(
            [[int(round(cx + px * scale_x)), int(round(cy + py * scale_y))] for px, py in planform],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        cv2.fillPoly(frame, [points], color_major, cv2.LINE_AA)
        cv2.polylines(frame, [points], True, color_major, 1, cv2.LINE_AA)
        nose_y = int(round(cy + ((2.05 if chase_mode == "HEAD" else -2.05) * scale_y)))
        tail_y = int(round(cy + ((-0.10 if chase_mode == "HEAD" else 0.10) * scale_y)))
        cv2.line(frame, (cx, nose_y), (cx, tail_y), color_minor, 1, cv2.LINE_AA)

    def _draw_drone_target_glyph(
        self,
        frame,
        cx: int,
        cy: int,
        chase_mode: str,
        color_major: Tuple[int, int, int],
        color_minor: Tuple[int, int, int],
    ) -> None:
        h, w = frame.shape[:2]
        scale_x = max(13, self._scale_x(w, 16))
        scale_y = max(13, self._scale_y(h, 16))
        planform = [
            (0.0, -2.65),
            (-0.04, -1.98),
            (-0.20, -1.72),
            (-0.34, -1.28),
            (-0.34, -0.18),
            (-2.55, 0.82),
            (-2.70, 1.02),
            (-2.76, 1.36),
            (-2.76, 2.02),
            (-2.62, 2.02),
            (-2.62, 1.54),
            (-0.86, 1.36),
            (-0.82, 3.92),
            (-1.02, 4.52),
            (-1.02, 5.18),
            (-0.92, 4.98),
            (-0.82, 4.86),
            (-0.72, 5.06),
            (-0.72, 4.58),
            (-0.52, 4.02),
            (0.52, 4.02),
            (0.72, 4.58),
            (0.72, 5.06),
            (0.82, 4.86),
            (0.92, 4.98),
            (1.02, 5.18),
            (1.02, 4.52),
            (0.82, 3.92),
            (0.86, 1.36),
            (2.62, 1.54),
            (2.62, 2.02),
            (2.76, 2.02),
            (2.76, 1.36),
            (2.70, 1.02),
            (2.55, 0.82),
            (0.34, -0.18),
            (0.34, -1.28),
            (0.20, -1.72),
            (0.04, -1.98),
            (0.0, -2.65),
        ]
        if chase_mode == "HEAD":
            planform = [(px, -py) for px, py in planform]
        points = np.array(
            [[int(round(cx + px * scale_x)), int(round(cy + py * scale_y))] for px, py in planform],
            dtype=np.int32,
        ).reshape((-1, 1, 2))
        cv2.fillPoly(frame, [points], color_major, cv2.LINE_AA)
        cv2.polylines(frame, [points], True, color_major, 1, cv2.LINE_AA)

        mast_tip_y = int(round(cy + ((2.92 if chase_mode == "HEAD" else -2.92) * scale_y)))
        body_top_y = int(round(cy + ((1.98 if chase_mode == "HEAD" else -1.98) * scale_y)))
        cv2.line(frame, (cx, mast_tip_y), (cx, body_top_y), color_minor, 1, cv2.LINE_AA)

        wing_root_y = int(round(cy + ((-0.06 if chase_mode == "HEAD" else 0.06) * scale_y)))
        wing_tip_y = int(round(cy + ((1.08 if chase_mode == "HEAD" else -1.08) * scale_y)))
        left_tip_x = int(round(cx - 2.56 * scale_x))
        right_tip_x = int(round(cx + 2.56 * scale_x))
        cv2.line(frame, (left_tip_x, wing_tip_y), (cx, wing_root_y), color_minor, 1, cv2.LINE_AA)
        cv2.line(frame, (cx, wing_root_y), (right_tip_x, wing_tip_y), color_minor, 1, cv2.LINE_AA)

        tail_bar_y = int(round(cy + ((4.02 if chase_mode == "HEAD" else -4.02) * scale_y)))
        left_tail_x = int(round(cx - 0.82 * scale_x))
        right_tail_x = int(round(cx + 0.82 * scale_x))
        cv2.line(frame, (left_tail_x, tail_bar_y), (right_tail_x, tail_bar_y), color_minor, 1, cv2.LINE_AA)

    def _draw_target_flares(self, frame, cx: int, cy: int, color_bgr: Tuple[int, int, int]) -> None:
        h, w = frame.shape[:2]
        flare_dx = max(20, self._scale_x(w, 26))
        flare_outer = max(30, self._scale_x(w, 38))
        flare_y = cy + self._scale_y(h, 2)
        for direction in (-1, 1):
            inner_x = cx + direction * flare_dx
            outer_x = cx + direction * flare_outer
            upper_y = flare_y - self._scale_y(h, 5)
            lower_y = flare_y + self._scale_y(h, 5)
            cv2.line(frame, (inner_x, flare_y), (outer_x, upper_y), color_bgr, 1, cv2.LINE_AA)
            cv2.line(frame, (inner_x, flare_y), (outer_x, lower_y), color_bgr, 1, cv2.LINE_AA)
            cv2.circle(frame, (outer_x, upper_y), max(1, self._scale_x(w, 2)), color_bgr, -1, cv2.LINE_AA)
            cv2.circle(frame, (outer_x, lower_y), max(1, self._scale_x(w, 2)), color_bgr, -1, cv2.LINE_AA)

    @staticmethod
    def format_heading_value(value: float) -> str:
        return f"{int(round(value)) % 360:03d}"

    @staticmethod
    def format_signed_degree(value: float) -> str:
        rounded = int(round(float(value)))
        if rounded == 0:
            return "0°"
        return f"{rounded:+d}°"

    @staticmethod
    def _wrap_delta_deg(value: float, center: float, wrap: Optional[float]) -> float:
        if wrap is None:
            return float(value) - float(center)
        half_wrap = float(wrap) / 2.0
        return ((float(value) - float(center) + half_wrap) % float(wrap)) - half_wrap

    def draw_horizontal_graticule(
        self,
        frame,
        *,
        title: str,
        center_value: float,
        title_center: Tuple[int, int],
        box_center: Tuple[int, int],
        tape_y: int,
        tape_width: int,
        display_range_deg: float,
        major_tick_spacing: float,
        minor_tick_spacing: float,
        sub_minor_tick_spacing: Optional[float],
        title_font_size: int,
        label_font_size: int,
        center_font_size: int,
        wrap_at: Optional[float],
        tick_label_formatter,
        center_formatter,
        show_center_box: bool = True,
        show_center_marker: bool = True,
        motion_offset_deg: Optional[float] = None,
    ) -> None:
        h, w = frame.shape[:2]
        pixels_per_deg = float(tape_width) / float(display_range_deg * 2)
        center_x = int(title_center[0])
        labels = []
        min_sub_minor_pixel_spacing = 8.0
        min_minor_label_pixel_spacing = 42.0
        sub_minor_tick_length = max(3, self._scale_y(h, 5))
        minor_tick_length = max(5, self._scale_y(h, 8))
        major_tick_length = max(minor_tick_length + 4, self._scale_y(h, 18))
        label_gap = max(8, self._scale_y(h, 10))

        effective_sub_minor_tick_spacing = None
        if sub_minor_tick_spacing is not None:
            candidate_sub_minor_spacing = float(sub_minor_tick_spacing)
            if (pixels_per_deg * candidate_sub_minor_spacing) >= min_sub_minor_pixel_spacing:
                effective_sub_minor_tick_spacing = candidate_sub_minor_spacing

        tick_spacing = effective_sub_minor_tick_spacing if effective_sub_minor_tick_spacing is not None else float(minor_tick_spacing)
        start_tick = float(center_value) - float(display_range_deg)
        end_tick = float(center_value) + float(display_range_deg)
        label_on_minor = (
            effective_sub_minor_tick_spacing is not None
            and (pixels_per_deg * float(minor_tick_spacing)) >= min_minor_label_pixel_spacing
        )
        last_tick_x = None
        line_major_bgr = self._rgb_to_bgr(self._hud_palette["line_major"])
        line_minor_bgr = self._rgb_to_bgr(self._hud_palette["line_minor"])

        for tick_value in self._iter_tick_values(start_tick, end_tick, tick_spacing):
            delta = self._wrap_delta_deg(tick_value, center_value, wrap_at)
            if abs(delta) > display_range_deg + 0.001:
                continue
            x = int(round(center_x + delta * pixels_per_deg))
            if x < 0 or x >= w:
                continue
            if last_tick_x == x:
                continue
            last_tick_x = x

            is_major = self._is_tick_multiple(tick_value, major_tick_spacing)
            is_minor = self._is_tick_multiple(tick_value, minor_tick_spacing)
            if is_major:
                tick_length = major_tick_length
                tick_color = line_major_bgr
                tick_thickness = 2
            elif is_minor:
                tick_length = minor_tick_length
                tick_color = line_minor_bgr
                tick_thickness = 1
            else:
                tick_length = sub_minor_tick_length
                tick_color = line_minor_bgr
                tick_thickness = 1
            cv2.line(
                frame,
                (x, tape_y),
                (x, tape_y + tick_length),
                tick_color,
                tick_thickness,
                cv2.LINE_AA,
            )

            if is_major or (label_on_minor and is_minor):
                labels.append((tick_label_formatter(tick_value), (x, tape_y - label_gap), "mb", label_font_size, self._hud_palette["text_primary"]))

        for label_text, label_pos, anchor, current_font_size, current_color in labels:
            self.draw_text(
                frame,
                label_text,
                label_pos,
                font_role="numeric",
                font_size=current_font_size,
                color=current_color,
                anchor=anchor,
                alpha=0.98,
                adaptive_contrast=False,
            )

        self.draw_text(
            frame,
            title,
            title_center,
            font_role="label",
            font_size=title_font_size,
            color=self._hud_palette["text_secondary"],
            anchor="mm",
            alpha=0.95,
            adaptive_contrast=False,
        )
        if show_center_box:
            self.draw_value_box(
                frame,
                center_formatter(center_value),
                box_center,
                font_size=center_font_size,
                padding_x=max(10, self._scale_x(w, 10)),
                padding_y=max(5, self._scale_y(h, 5)),
                font_role="numeric",
                text_color=self._hud_palette["text_primary"],
            )
        if show_center_marker:
            self.draw_triangle_marker(
                frame,
                (int(box_center[0]), int(box_center[1] - max(14, self._scale_y(h, 18)))),
                direction="down",
                width=max(10, self._scale_x(w, 14)),
                height=max(7, self._scale_y(h, 11)),
                color=self._hud_palette["text_primary"],
            )

        if motion_offset_deg is not None and abs(float(motion_offset_deg)) <= display_range_deg:
            motion_x = int(round(center_x + float(motion_offset_deg) * pixels_per_deg))
            if 0 <= motion_x < w:
                self.draw_triangle_marker(
                    frame,
                    (motion_x, tape_y + max(16, self._scale_y(h, 20))),
                    direction="up",
                    width=max(8, self._scale_x(w, 12)),
                    height=max(6, self._scale_y(h, 8)),
                    color=self._hud_palette["text_secondary"],
                    alpha=0.82,
                )

    def draw_vertical_graticule(
        self,
        frame,
        *,
        title: str,
        center_value: float,
        scale_x: int,
        title_center: Tuple[int, int],
        y0: int,
        y1: int,
        display_range_deg: float,
        major_tick_spacing: float,
        minor_tick_spacing: float,
        sub_minor_tick_spacing: Optional[float],
        title_font_size: int,
        label_font_size: int,
        motion_offset_deg: Optional[float] = None,
    ) -> None:
        h, w = frame.shape[:2]
        center_y = int(round((y0 + y1) / 2.0))
        pixels_per_deg = float(max(1, (y1 - y0))) / float(display_range_deg * 2)
        labels = []
        min_sub_minor_pixel_spacing = 8.0
        min_minor_label_pixel_spacing = 42.0
        sub_minor_tick_length = max(3, self._scale_x(w, 5))
        minor_tick_length = max(5, self._scale_x(w, 8))
        major_tick_length = max(minor_tick_length + 4, self._scale_x(w, 18))
        label_gap = max(12, self._scale_x(w, 16))

        effective_sub_minor_tick_spacing = None
        if sub_minor_tick_spacing is not None:
            candidate_sub_minor_spacing = float(sub_minor_tick_spacing)
            if (pixels_per_deg * candidate_sub_minor_spacing) >= min_sub_minor_pixel_spacing:
                effective_sub_minor_tick_spacing = candidate_sub_minor_spacing

        tick_spacing = effective_sub_minor_tick_spacing if effective_sub_minor_tick_spacing is not None else float(minor_tick_spacing)
        start_tick = float(center_value) - float(display_range_deg)
        end_tick = float(center_value) + float(display_range_deg)
        label_on_minor = (
            effective_sub_minor_tick_spacing is not None
            and (pixels_per_deg * float(minor_tick_spacing)) >= min_minor_label_pixel_spacing
        )
        last_tick_y = None
        line_major_bgr = self._rgb_to_bgr(self._hud_palette["line_major"])
        line_minor_bgr = self._rgb_to_bgr(self._hud_palette["line_minor"])

        for tick_value in self._iter_tick_values(start_tick, end_tick, tick_spacing):
            delta = float(tick_value) - float(center_value)
            if abs(delta) > display_range_deg + 0.001:
                continue
            y = int(round(center_y - delta * pixels_per_deg))
            if y < y0 or y > y1:
                continue
            if last_tick_y == y:
                continue
            last_tick_y = y

            is_major = self._is_tick_multiple(tick_value, major_tick_spacing)
            is_minor = self._is_tick_multiple(tick_value, minor_tick_spacing)
            if is_major:
                tick_length = major_tick_length
                tick_color = line_major_bgr
                tick_thickness = 2
            elif is_minor:
                tick_length = minor_tick_length
                tick_color = line_minor_bgr
                tick_thickness = 1
            else:
                tick_length = sub_minor_tick_length
                tick_color = line_minor_bgr
                tick_thickness = 1
            cv2.line(
                frame,
                (scale_x, y),
                (scale_x - tick_length, y),
                tick_color,
                tick_thickness,
                cv2.LINE_AA,
            )

            if is_major or (label_on_minor and is_minor):
                labels.append((self.format_signed_degree(tick_value), (scale_x + label_gap, y), "lm", label_font_size, self._hud_palette["text_primary"]))
        for label_text, label_pos, anchor, current_font_size, current_color in labels:
            self.draw_text(
                frame,
                label_text,
                label_pos,
                font_role="numeric",
                font_size=current_font_size,
                color=current_color,
                anchor=anchor,
                alpha=0.98,
                adaptive_contrast=False,
            )

        self.draw_text(
            frame,
            title,
            title_center,
            font_role="label",
            font_size=title_font_size,
            color=self._hud_palette["text_secondary"],
            anchor="mm",
            alpha=0.95,
            adaptive_contrast=False,
        )
        self.draw_triangle_marker(
            frame,
            (scale_x - max(14, self._scale_x(w, 18)), center_y),
            direction="left",
            width=max(10, self._scale_x(w, 14)),
            height=max(12, self._scale_y(h, 14)),
            color=self._hud_palette["text_primary"],
        )

        if motion_offset_deg is not None and abs(float(motion_offset_deg)) <= display_range_deg:
            motion_y = int(round(center_y - float(motion_offset_deg) * pixels_per_deg))
            if y0 <= motion_y <= y1:
                self.draw_triangle_marker(
                    frame,
                    (scale_x - max(30, self._scale_x(w, 34)), motion_y),
                    direction="right",
                    width=max(8, self._scale_x(w, 10)),
                    height=max(10, self._scale_y(h, 10)),
                    color=self._hud_palette["text_secondary"],
                    alpha=0.82,
                )

    @staticmethod
    def format_signed_degree(value: float) -> str:
        rounded = int(round(float(value)))
        degree_symbol = "\N{DEGREE SIGN}"
        if rounded == 0:
            return f"0{degree_symbol}"
        return f"{rounded:+d}{degree_symbol}"

    @staticmethod
    def _iter_tick_values(start_value: float, end_value: float, spacing: float):
        spacing = float(spacing)
        if spacing <= 0.0:
            return
        tick_index = int(math.floor(float(start_value) / spacing))
        tick_value = tick_index * spacing
        limit = float(end_value) + (spacing * 0.5)
        while tick_value <= limit:
            yield round(tick_value, 6)
            tick_index += 1
            tick_value = tick_index * spacing

    @staticmethod
    def _is_tick_multiple(value: float, spacing: float, tol: float = 1e-4) -> bool:
        spacing = float(spacing)
        if spacing <= 0.0:
            return False
        ratio = float(value) / spacing
        return abs(ratio - round(ratio)) <= tol

    @staticmethod
    def _is_right_mouse_event(event: int, flags: int) -> bool:
        right_button_events = {
            getattr(cv2, "EVENT_RBUTTONDOWN", None),
            getattr(cv2, "EVENT_RBUTTONUP", None),
            getattr(cv2, "EVENT_RBUTTONDBLCLK", None),
        }
        right_button_events.discard(None)
        if event in right_button_events:
            return True

        right_button_flag = getattr(cv2, "EVENT_FLAG_RBUTTON", 0)
        return bool(right_button_flag and (int(flags) & int(right_button_flag)))

    def set_active_camera_fov(self, horizontal_fov_deg: Optional[float], source_resolution: Optional[Tuple[int, int]] = None) -> None:
        if horizontal_fov_deg is None or float(horizontal_fov_deg) <= 0.0:
            self.FOV_H = self._default_fov_h
            self.FOV_V = self._default_fov_v
            return

        if source_resolution is None:
            self.FOV_H = self._default_fov_h
            self.FOV_V = self._default_fov_v
            return

        src_w, src_h = source_resolution
        if src_w <= 0 or src_h <= 0:
            self.FOV_H = self._default_fov_h
            self.FOV_V = self._default_fov_v
            return

        horizontal_fov_deg, vertical_fov_deg = self._horizontal_fov_to_axes(
            horizontal_fov_deg=float(horizontal_fov_deg),
            source_resolution=source_resolution,
        )
        self.FOV_H = horizontal_fov_deg
        self.FOV_V = vertical_fov_deg

    def _get_content_rect(self, source_resolution: Tuple[int, int]) -> Tuple[int, int, int, int]:
        src_w, src_h = source_resolution
        target_w = max(1, int(self.display_width))
        target_h = max(1, int(self.display_height))
        scale = min(target_w / max(1, src_w), target_h / max(1, src_h))
        scaled_w = max(1, int(round(src_w * scale)))
        scaled_h = max(1, int(round(src_h * scale)))
        x_offset = (target_w - scaled_w) // 2
        y_offset = (target_h - scaled_h) // 2
        return x_offset, y_offset, scaled_w, scaled_h

    def map_display_point_to_remote(
        self,
        display_x: int,
        display_y: int,
        source_resolution: Tuple[int, int],
        remote_resolution: Tuple[int, int],
        source_canvas_resolution: Optional[Tuple[int, int]] = None,
    ) -> Optional[Tuple[int, int]]:
        x_offset, y_offset, scaled_w, scaled_h = self._get_content_rect(source_resolution)
        if scaled_w <= 0 or scaled_h <= 0:
            return None

        if (
            display_x < x_offset
            or display_y < y_offset
            or display_x >= (x_offset + scaled_w)
            or display_y >= (y_offset + scaled_h)
        ):
            return None

        remote_w = max(1, int(remote_resolution[0]))
        remote_h = max(1, int(remote_resolution[1]))
        local_x = display_x - x_offset
        local_y = display_y - y_offset

        if source_canvas_resolution is not None:
            canvas_w = max(1, int(source_canvas_resolution[0]))
            canvas_h = max(1, int(source_canvas_resolution[1]))
            canvas_x = int(round((local_x / max(1, scaled_w - 1)) * max(0, canvas_w - 1)))
            canvas_y = int(round((local_y / max(1, scaled_h - 1)) * max(0, canvas_h - 1)))
            remote_x_offset = max(0.0, (float(canvas_w) - float(remote_w)) / 2.0)
            remote_y_offset = max(0.0, (float(canvas_h) - float(remote_h)) / 2.0)
            remote_x = int(round(canvas_x - remote_x_offset))
            remote_y = int(round(canvas_y - remote_y_offset))
            if (
                remote_x < 0
                or remote_y < 0
                or remote_x >= remote_w
                or remote_y >= remote_h
            ):
                return None
            return remote_x, remote_y

        remote_x = int(round((local_x / max(1, scaled_w - 1)) * max(0, remote_w - 1)))
        remote_y = int(round((local_y / max(1, scaled_h - 1)) * max(0, remote_h - 1)))
        remote_x = min(max(0, remote_x), max(0, remote_w - 1))
        remote_y = min(max(0, remote_y), max(0, remote_h - 1))
        return remote_x, remote_y

    def clamp_display_point_to_content(
        self,
        display_x: int,
        display_y: int,
        source_resolution: Tuple[int, int],
    ) -> Optional[Tuple[int, int]]:
        x_offset, y_offset, scaled_w, scaled_h = self._get_content_rect(source_resolution)
        if scaled_w <= 0 or scaled_h <= 0:
            return None

        clamped_x = min(max(int(display_x), x_offset), x_offset + scaled_w - 1)
        clamped_y = min(max(int(display_y), y_offset), y_offset + scaled_h - 1)
        return clamped_x, clamped_y

    def map_remote_point_to_display(
        self,
        remote_x: float,
        remote_y: float,
        source_resolution: Tuple[int, int],
        remote_resolution: Tuple[int, int],
        source_canvas_resolution: Optional[Tuple[int, int]] = None,
    ) -> Optional[Tuple[int, int]]:
        x_offset, y_offset, scaled_w, scaled_h = self._get_content_rect(source_resolution)
        if scaled_w <= 0 or scaled_h <= 0:
            return None

        remote_w = max(1, int(remote_resolution[0]))
        remote_h = max(1, int(remote_resolution[1]))

        if source_canvas_resolution is not None:
            canvas_w = max(1, int(source_canvas_resolution[0]))
            canvas_h = max(1, int(source_canvas_resolution[1]))
            remote_x_offset = max(0.0, (float(canvas_w) - float(remote_w)) / 2.0)
            remote_y_offset = max(0.0, (float(canvas_h) - float(remote_h)) / 2.0)
            canvas_x = float(remote_x) + remote_x_offset
            canvas_y = float(remote_y) + remote_y_offset
            if canvas_x < 0.0 or canvas_y < 0.0 or canvas_x > float(canvas_w - 1) or canvas_y > float(canvas_h - 1):
                return None
            local_x = (canvas_x / max(1.0, float(canvas_w - 1))) * max(0.0, float(scaled_w - 1))
            local_y = (canvas_y / max(1.0, float(canvas_h - 1))) * max(0.0, float(scaled_h - 1))
            return int(round(x_offset + local_x)), int(round(y_offset + local_y))

        if remote_x < 0.0 or remote_y < 0.0 or remote_x > float(remote_w - 1) or remote_y > float(remote_h - 1):
            return None
        local_x = (float(remote_x) / max(1.0, float(remote_w - 1))) * max(0.0, float(scaled_w - 1))
        local_y = (float(remote_y) / max(1.0, float(remote_h - 1))) * max(0.0, float(scaled_h - 1))
        return int(round(x_offset + local_x)), int(round(y_offset + local_y))

    def _display_point_to_angle_deg(
        self,
        display_x: float,
        display_y: float,
        source_resolution: Tuple[int, int],
    ) -> Optional[Tuple[float, float]]:
        x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
        if active_w <= 1 or active_h <= 1:
            return None
        center_x = float(x_offset) + (float(active_w) / 2.0)
        center_y = float(y_offset) + (float(active_h) / 2.0)
        norm_x = (float(display_x) - center_x) / max(1.0, float(active_w) / 2.0)
        norm_y = (center_y - float(display_y)) / max(1.0, float(active_h) / 2.0)
        half_hfov_rad = math.radians(max(1e-6, float(self.FOV_H))) / 2.0
        half_vfov_rad = math.radians(max(1e-6, float(self.FOV_V))) / 2.0
        angle_x = math.degrees(math.atan(norm_x * math.tan(half_hfov_rad)))
        angle_y = math.degrees(math.atan(norm_y * math.tan(half_vfov_rad)))
        return angle_x, angle_y

    def _angle_to_display_point(
        self,
        angle_x_deg: float,
        angle_y_deg: float,
        source_resolution: Tuple[int, int],
    ) -> Optional[Tuple[float, float]]:
        x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
        if active_w <= 1 or active_h <= 1:
            return None
        half_hfov_rad = math.radians(max(1e-6, float(self.FOV_H))) / 2.0
        half_vfov_rad = math.radians(max(1e-6, float(self.FOV_V))) / 2.0
        norm_x = math.tan(math.radians(float(angle_x_deg))) / max(1e-6, math.tan(half_hfov_rad))
        norm_y = math.tan(math.radians(float(angle_y_deg))) / max(1e-6, math.tan(half_vfov_rad))
        center_x = float(x_offset) + (float(active_w) / 2.0)
        center_y = float(y_offset) + (float(active_h) / 2.0)
        display_x = center_x + (norm_x * (float(active_w) / 2.0))
        display_y = center_y - (norm_y * (float(active_h) / 2.0))
        return display_x, display_y

    @staticmethod
    def _offset_angles_at_range(offset_x_mm: float, offset_y_mm: float, range_m: float) -> Tuple[float, float]:
        range_mm = max(1.0, float(range_m) * 1000.0)
        angle_x = math.degrees(math.atan2(float(offset_x_mm), range_mm))
        angle_y = math.degrees(math.atan2(float(offset_y_mm), range_mm))
        return angle_x, angle_y

    def draw_spotlight_overlay(
        self,
        frame,
        *,
        tracker_snapshot: TrackerTelemetrySnapshot,
        camera_key: str,
        source_resolution: Tuple[int, int],
        camera_offset_mm: Tuple[float, float],
        spotlight_offsets_mm: dict[str, Tuple[float, float]],
        beamwidth_deg: float,
        min_range_m: float,
        max_range_m: float,
        source_canvas_resolution: Optional[Tuple[int, int]] = None,
    ) -> None:
        if not spotlight_offsets_mm:
            return
        x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
        if active_w <= 1 or active_h <= 1:
            return

        reticle_x, reticle_y = self._get_reticle_center(tracker_snapshot, camera_key)
        half_beam_deg = max(0.05, float(beamwidth_deg) / 2.0)
        beam_radius_x = max(
            2.0,
            (float(active_w) / 2.0)
            * (math.tan(math.radians(half_beam_deg)) / max(1e-6, math.tan(math.radians(float(self.FOV_H)) / 2.0))),
        )
        beam_radius_y = max(
            2.0,
            (float(active_h) / 2.0)
            * (math.tan(math.radians(half_beam_deg)) / max(1e-6, math.tan(math.radians(float(self.FOV_V)) / 2.0))),
        )
        near_color = (0, 80, 255)
        far_color = (80, 235, 80)

        cam_x_mm, cam_y_mm = (float(camera_offset_mm[0]), float(camera_offset_mm[1]))
        for article_label, spotlight_offset_mm in spotlight_offsets_mm.items():
            if not self.is_spotlight_article_enabled(article_label):
                continue
            spot_x_mm = float(spotlight_offset_mm[0]) - cam_x_mm
            spot_y_mm = float(spotlight_offset_mm[1]) - cam_y_mm
            near_angle_x_deg, near_angle_y_deg = self._offset_angles_at_range(spot_x_mm, spot_y_mm, min_range_m)
            far_angle_x_deg, far_angle_y_deg = self._offset_angles_at_range(spot_x_mm, spot_y_mm, max_range_m)
            near_point = self._angle_to_display_point(near_angle_x_deg, near_angle_y_deg, source_resolution)
            far_point = self._angle_to_display_point(far_angle_x_deg, far_angle_y_deg, source_resolution)
            if near_point is None or far_point is None:
                continue
            cv2.ellipse(
                frame,
                (int(round(near_point[0])), int(round(near_point[1]))),
                (int(round(beam_radius_x)), int(round(beam_radius_y))),
                0.0,
                0.0,
                360.0,
                near_color,
                1,
                cv2.LINE_AA,
            )
            cv2.ellipse(
                frame,
                (int(round(far_point[0])), int(round(far_point[1]))),
                (int(round(beam_radius_x)), int(round(beam_radius_y))),
                0.0,
                0.0,
                360.0,
                far_color,
                1,
                cv2.LINE_AA,
            )
            label_point = (
                int(round((near_point[0] + far_point[0]) / 2.0)),
                int(round(min(near_point[1], far_point[1]) - beam_radius_y - 8)),
            )
            self.draw_text(
                frame,
                article_label,
                label_point,
                font_role="label",
                font_size=max(11, self._scale_y(frame.shape[0], 14)),
                color=self._hud_palette["text_primary"],
                anchor="mb",
                alpha=0.92,
            )

    def draw_article_activation_reticle(
        self,
        frame,
        *,
        source_resolution: Tuple[int, int],
        camera_offset_mm: Tuple[float, float],
        article_offset_mm: Tuple[float, float],
        range_m: float,
        diameter_deg: float = 4.0,
    ) -> None:
        x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
        if active_w <= 1 or active_h <= 1:
            return

        article_x_mm = float(article_offset_mm[0]) - float(camera_offset_mm[0])
        article_y_mm = float(article_offset_mm[1]) - float(camera_offset_mm[1])
        angle_x_deg, angle_y_deg = self._offset_angles_at_range(article_x_mm, article_y_mm, range_m)
        reticle_center = self._angle_to_display_point(angle_x_deg, angle_y_deg, source_resolution)
        if reticle_center is None:
            return

        half_span_deg = max(0.05, float(diameter_deg) / 2.0)
        radius_x = max(
            3,
            int(round(
                (float(active_w) / 2.0)
                * (math.tan(math.radians(half_span_deg)) / max(1e-6, math.tan(math.radians(float(self.FOV_H)) / 2.0)))
            )),
        )
        radius_y = max(
            3,
            int(round(
                (float(active_h) / 2.0)
                * (math.tan(math.radians(half_span_deg)) / max(1e-6, math.tan(math.radians(float(self.FOV_V)) / 2.0)))
            )),
        )
        center = (int(round(reticle_center[0])), int(round(reticle_center[1])))
        cv2.ellipse(
            frame,
            center,
            (radius_x, radius_y),
            0.0,
            0.0,
            360.0,
            (255, 255, 255),
            4,
            cv2.LINE_AA,
        )

    def draw_manual_track_selection(
        self,
        frame,
        start_point: Optional[Tuple[int, int]],
        current_point: Optional[Tuple[int, int]],
        source_resolution: Tuple[int, int],
        prompt_text: str = "Drag a tracking box and release",
    ):
        overlay = frame.copy()
        x_offset, y_offset, scaled_w, scaled_h = self._get_content_rect(source_resolution)
        x2 = x_offset + scaled_w - 1
        y2 = y_offset + scaled_h - 1

        cv2.rectangle(overlay, (x_offset, y_offset), (x2, y2), (0, 120, 255), 2)
        cv2.addWeighted(overlay, 0.25, frame, 0.75, 0, frame)

        if start_point is not None and current_point is not None:
            left = min(int(start_point[0]), int(current_point[0]))
            top = min(int(start_point[1]), int(current_point[1]))
            right = max(int(start_point[0]), int(current_point[0]))
            bottom = max(int(start_point[1]), int(current_point[1]))

            selection_overlay = frame.copy()
            cv2.rectangle(selection_overlay, (left, top), (right, bottom), (0, 140, 255), -1)
            cv2.addWeighted(selection_overlay, 0.18, frame, 0.82, 0, frame)
            cv2.rectangle(frame, (left, top), (right, bottom), (0, 220, 255), 2)
            center_x = left + (right - left) // 2
            center_y = top + (bottom - top) // 2
            cv2.drawMarker(
                frame,
                (center_x, center_y),
                (0, 255, 255),
                markerType=cv2.MARKER_CROSS,
                markerSize=20,
                thickness=2,
            )
            cv2.drawMarker(
                frame,
                (int(start_point[0]), int(start_point[1])),
                (255, 255, 255),
                markerType=cv2.MARKER_TILTED_CROSS,
                markerSize=18,
                thickness=2,
            )

        font = cv2.FONT_HERSHEY_SIMPLEX
        text_scale = 0.72
        text_thickness = 2
        padding_x = 12
        padding_y = 10
        text_size, baseline = cv2.getTextSize(prompt_text, font, text_scale, text_thickness)
        box_x1 = max(10, x_offset + 12)
        box_y1 = max(10, y_offset + 12)
        box_x2 = min(frame.shape[1] - 10, box_x1 + text_size[0] + padding_x * 2)
        box_y2 = min(frame.shape[0] - 10, box_y1 + text_size[1] + baseline + padding_y * 2)
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (18, 18, 18), -1)
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (0, 220, 255), 1)
        self._draw_cv_text_with_outline(
            frame,
            prompt_text,
            (box_x1 + padding_x, box_y1 + padding_y + text_size[1]),
            font=font,
            font_scale=text_scale,
            color_bgr=(255, 255, 255),
            thickness=text_thickness,
        )
        return frame

    def draw_point_designation_overlay(
        self,
        frame,
        current_point: Optional[Tuple[int, int]],
        source_resolution: Tuple[int, int],
        prompt_text: str = "Move cursor and left click to slew",
    ):
        overlay = frame.copy()
        x_offset, y_offset, scaled_w, scaled_h = self._get_content_rect(source_resolution)
        x2 = x_offset + scaled_w - 1
        y2 = y_offset + scaled_h - 1

        cv2.rectangle(overlay, (x_offset, y_offset), (x2, y2), (0, 120, 255), 2)
        cv2.addWeighted(overlay, 0.20, frame, 0.80, 0, frame)

        if current_point is not None:
            cursor_x = int(current_point[0])
            cursor_y = int(current_point[1])
            ring_radius = 18
            tick_len = 12
            gap = 8
            cv2.circle(frame, (cursor_x, cursor_y), ring_radius, (0, 220, 255), 2, cv2.LINE_AA)
            cv2.line(frame, (cursor_x - ring_radius - tick_len, cursor_y), (cursor_x - gap, cursor_y), (255, 255, 255), 2, cv2.LINE_AA)
            cv2.line(frame, (cursor_x + gap, cursor_y), (cursor_x + ring_radius + tick_len, cursor_y), (255, 255, 255), 2, cv2.LINE_AA)
            cv2.line(frame, (cursor_x, cursor_y - ring_radius - tick_len), (cursor_x, cursor_y - gap), (255, 255, 255), 2, cv2.LINE_AA)
            cv2.line(frame, (cursor_x, cursor_y + gap), (cursor_x, cursor_y + ring_radius + tick_len), (255, 255, 255), 2, cv2.LINE_AA)
            cv2.drawMarker(
                frame,
                (cursor_x, cursor_y),
                (0, 255, 255),
                markerType=cv2.MARKER_CROSS,
                markerSize=16,
                thickness=2,
            )

        font = cv2.FONT_HERSHEY_SIMPLEX
        text_scale = 0.72
        text_thickness = 2
        padding_x = 12
        padding_y = 10
        text_size, baseline = cv2.getTextSize(prompt_text, font, text_scale, text_thickness)
        box_x1 = max(10, x_offset + 12)
        box_y1 = max(10, y_offset + 12)
        box_x2 = min(frame.shape[1] - 10, box_x1 + text_size[0] + padding_x * 2)
        box_y2 = min(frame.shape[0] - 10, box_y1 + text_size[1] + baseline + padding_y * 2)
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (18, 18, 18), -1)
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (0, 220, 255), 1)
        self._draw_cv_text_with_outline(
            frame,
            prompt_text,
            (box_x1 + padding_x, box_y1 + padding_y + text_size[1]),
            font=font,
            font_scale=text_scale,
            color_bgr=(255, 255, 255),
            thickness=text_thickness,
        )
        return frame

    @staticmethod
    def _scale_point_to_rect(
        x: int,
        y: int,
        source_resolution: Tuple[int, int],
        content_rect: Tuple[int, int, int, int],
    ) -> Tuple[int, int]:
        src_w, src_h = source_resolution
        x_offset, y_offset, scaled_w, scaled_h = content_rect
        x_clamped = min(max(0, x), max(0, src_w - 1))
        y_clamped = min(max(0, y), max(0, src_h - 1))
        px = x_offset + int(round((x_clamped / max(1, src_w - 1)) * max(0, scaled_w - 1)))
        py = y_offset + int(round((y_clamped / max(1, src_h - 1)) * max(0, scaled_h - 1)))
        return px, py

    @staticmethod
    def _resolve_tracker_camera_key(track_cam_id: int) -> str:
        # Tracker telemetry camera IDs follow the source ordering used by this app:
        # 1=THERMAL, 2=LOW_LIGHT, 3=DAY.
        if track_cam_id == 1:
            return "thermal"
        if track_cam_id == 2:
            return "low_light"
        if track_cam_id == 3:
            return "day"
        return "unknown"

    @staticmethod
    def _camera_key_to_display_id(camera_key: str) -> int:
        if camera_key == "thermal":
            return 1
        if camera_key == "low_light":
            return 2
        if camera_key == "day":
            return 3
        return 0

    @classmethod
    def _get_tracker_center(cls, tracker_snapshot: TrackerTelemetrySnapshot, camera_key: Optional[str] = None) -> Tuple[int, int]:
        camera_key = camera_key or cls._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
        if camera_key == "thermal":
            fallback_x = tracker_snapshot.thermal_ret_x
            fallback_y = tracker_snapshot.thermal_ret_y
        elif camera_key == "day":
            fallback_x = tracker_snapshot.day_ret_x
            fallback_y = tracker_snapshot.day_ret_y
        elif camera_key == "low_light":
            fallback_x = tracker_snapshot.low_light_ret_x
            fallback_y = tracker_snapshot.low_light_ret_y
        else:
            fallback_x = tracker_snapshot.day_ret_x or tracker_snapshot.low_light_ret_x or tracker_snapshot.thermal_ret_x
            fallback_y = tracker_snapshot.day_ret_y or tracker_snapshot.low_light_ret_y or tracker_snapshot.thermal_ret_y

        center_x = tracker_snapshot.tracker_ret_x if tracker_snapshot.tracker_ret_x > 0 else fallback_x
        center_y = tracker_snapshot.tracker_ret_y if tracker_snapshot.tracker_ret_y > 0 else fallback_y
        return center_x, center_y

    @classmethod
    def _get_reticle_center(cls, tracker_snapshot: TrackerTelemetrySnapshot, camera_key: Optional[str] = None) -> Tuple[int, int]:
        camera_key = camera_key or cls._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
        if camera_key == "thermal":
            return tracker_snapshot.thermal_ret_x, tracker_snapshot.thermal_ret_y
        if camera_key == "day":
            return tracker_snapshot.day_ret_x, tracker_snapshot.day_ret_y
        if camera_key == "low_light":
            return tracker_snapshot.low_light_ret_x, tracker_snapshot.low_light_ret_y
        return (
            tracker_snapshot.day_ret_x or tracker_snapshot.low_light_ret_x or tracker_snapshot.thermal_ret_x,
            tracker_snapshot.day_ret_y or tracker_snapshot.low_light_ret_y or tracker_snapshot.thermal_ret_y,
        )

    @classmethod
    def _get_camera_fov_deg(cls, tracker_snapshot: TrackerTelemetrySnapshot, camera_key: Optional[str] = None) -> float:
        camera_key = camera_key or cls._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
        return cls._get_camera_fov_deg_for_key(tracker_snapshot, camera_key)

    @staticmethod
    def _get_camera_fov_deg_for_key(tracker_snapshot: TrackerTelemetrySnapshot, camera_key: str) -> float:
        if camera_key == "thermal":
            return float(tracker_snapshot.thermal_fov_deg)
        if camera_key == "day":
            return float(tracker_snapshot.day_fov_deg)
        if camera_key == "low_light":
            return float(tracker_snapshot.low_light_fov_deg)
        return 0.0

    @staticmethod
    def _get_reticle_center_for_key(tracker_snapshot: TrackerTelemetrySnapshot, camera_key: str) -> Tuple[int, int]:
        if camera_key == "thermal":
            return tracker_snapshot.thermal_ret_x, tracker_snapshot.thermal_ret_y
        if camera_key == "day":
            return tracker_snapshot.day_ret_x, tracker_snapshot.day_ret_y
        if camera_key == "low_light":
            return tracker_snapshot.low_light_ret_x, tracker_snapshot.low_light_ret_y
        return 0, 0

    @staticmethod
    def _horizontal_fov_to_axes(horizontal_fov_deg: float, source_resolution: Tuple[int, int]) -> Tuple[float, float]:
        src_w, src_h = source_resolution
        if horizontal_fov_deg <= 0.0 or src_w <= 0 or src_h <= 0:
            return 0.0, 0.0

        half_h_rad = math.radians(horizontal_fov_deg) / 2.0
        half_v_rad = math.atan(math.tan(half_h_rad) * (float(src_h) / float(src_w)))
        return horizontal_fov_deg, math.degrees(2.0 * half_v_rad)

    @staticmethod
    def _compute_tracker_angles_deg(
        tracker_center_x: int,
        tracker_center_y: int,
        reticle_x: int,
        reticle_y: int,
        remote_w: int,
        remote_h: int,
        horizontal_fov_deg: float,
    ) -> Tuple[float, float]:
        if remote_w <= 0 or remote_h <= 0 or horizontal_fov_deg <= 0.0:
            return 0.0, 0.0

        horizontal_fov_deg, vertical_fov_deg = WindowManager._horizontal_fov_to_axes(
            horizontal_fov_deg=horizontal_fov_deg,
            source_resolution=(remote_w, remote_h),
        )
        if horizontal_fov_deg <= 0.0 or vertical_fov_deg <= 0.0:
            return 0.0, 0.0

        half_w = max(1.0, remote_w / 2.0)
        half_h = max(1.0, remote_h / 2.0)
        norm_x = (float(tracker_center_x) - float(reticle_x)) / half_w
        norm_y = (float(tracker_center_y) - float(reticle_y)) / half_h

        half_hfov_rad = math.radians(horizontal_fov_deg) / 2.0
        half_vfov_rad = math.radians(vertical_fov_deg) / 2.0
        pan_deg = math.degrees(math.atan(norm_x * math.tan(half_hfov_rad)))
        tilt_deg = -math.degrees(math.atan(norm_y * math.tan(half_vfov_rad)))
        return pan_deg, tilt_deg

    @staticmethod
    def _get_remote_frame_size(reticle_x: int, reticle_y: int, fallback_resolution: Tuple[int, int]) -> Tuple[int, int]:
        fallback_w, fallback_h = fallback_resolution
        remote_w = reticle_x * 2 if reticle_x > 0 else fallback_w
        remote_h = reticle_y * 2 if reticle_y > 0 else fallback_h
        for standard in (640, 720, 1080, 1280, 1920, 2048, 3840):
            if abs(int(remote_w) - standard) <= 2:
                remote_w = standard
                break
        for standard in (640, 720, 1080, 1280, 1920, 2048, 3840):
            if abs(int(remote_h) - standard) <= 2:
                remote_h = standard
                break
        return max(1, int(remote_w)), max(1, int(remote_h))

    @staticmethod
    def _normalize_signed_angle_deg(angle_deg: float) -> float:
        angle = float(angle_deg)
        while angle >= 180.0:
            angle -= 360.0
        while angle < -180.0:
            angle += 360.0
        return angle

    @staticmethod
    def _draw_tracker_debug_panel(
        frame,
        lines: Sequence[str],
        panel_right: int = 20,
        panel_top: int = 20,
    ) -> None:
        if not lines:
            return

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.58
        thickness = 1
        line_gap = 8
        pad_x = 12
        pad_y = 12

        text_sizes = [cv2.getTextSize(line, font, font_scale, thickness)[0] for line in lines]
        text_width = max((size[0] for size in text_sizes), default=0)
        line_height = max((size[1] for size in text_sizes), default=0)
        panel_w = text_width + pad_x * 2
        panel_h = len(lines) * line_height + max(0, len(lines) - 1) * line_gap + pad_y * 2

        frame_h, frame_w = frame.shape[:2]
        x1 = max(0, frame_w - panel_right - panel_w)
        y1 = max(0, panel_top)
        x2 = min(frame_w - 1, x1 + panel_w)
        y2 = min(frame_h - 1, y1 + panel_h)

        overlay = frame.copy()
        cv2.rectangle(overlay, (x1, y1), (x2, y2), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.45, frame, 0.55, 0, frame)
        cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 255, 255), 1)

        baseline_y = y1 + pad_y + line_height
        for idx, line in enumerate(lines):
            text_y = baseline_y + idx * (line_height + line_gap)
            self._draw_cv_text_with_outline(
                frame,
                line,
                (x1 + pad_x, text_y),
                font=font,
                font_scale=font_scale,
                color_bgr=(0, 255, 255),
                thickness=thickness,
            )

    def draw_tracker_overlay(
        self,
        frame,
        tracker_snapshot: TrackerTelemetrySnapshot,
        camera_key: Optional[str],
        source_resolution: Tuple[int, int],
        use_source_frame_mapping: bool = False,
        source_canvas_resolution: Optional[Tuple[int, int]] = None,
        drive_tracking_active: bool = False,
    ):
        resolved_camera_key = camera_key or self._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
        tracker_center_x, tracker_center_y = self._get_tracker_center(tracker_snapshot, resolved_camera_key)
        if (
            use_source_frame_mapping
            and tracker_snapshot.tracker_ret_x > 0
            and tracker_snapshot.tracker_ret_y > 0
            and tracker_snapshot.tracker_bb_w > 0
            and tracker_snapshot.tracker_bb_h > 0
        ):
            tracker_center_x = float(tracker_snapshot.tracker_ret_x)
            tracker_center_y = float(tracker_snapshot.tracker_ret_y)
        has_tracker_box = (
            tracker_center_x > 0
            and tracker_center_y > 0
            and tracker_snapshot.tracker_bb_w > 0
            and tracker_snapshot.tracker_bb_h > 0
        )
        if not tracker_snapshot.active and not has_tracker_box:
            self._tracker_pan_overlay_raw_deg = None
            self._tracker_tilt_overlay_raw_deg = None
            self._tracker_pan_publish_deg = None
            self._tracker_tilt_publish_deg = None
            return frame

        if not has_tracker_box:
            return frame

        content_rect = self._get_content_rect(source_resolution)
        reticle_x, reticle_y = self._get_reticle_center(tracker_snapshot, resolved_camera_key)
        x_offset, y_offset, scaled_w, scaled_h = content_rect
        remote_w, remote_h = self._get_remote_frame_size(reticle_x, reticle_y, source_resolution)

        if use_source_frame_mapping:
            if source_canvas_resolution is None:
                src_w = max(1, int(source_resolution[0]))
                src_h = max(1, int(source_resolution[1]))
            else:
                src_w = max(1, int(source_canvas_resolution[0]))
                src_h = max(1, int(source_canvas_resolution[1]))
            remote_x_offset = max(0.0, (float(src_w) - float(remote_w)) / 2.0)
            remote_y_offset = max(0.0, (float(src_h) - float(remote_h)) / 2.0)
            source_scale_x = scaled_w / max(1.0, float(src_w))
            source_scale_y = scaled_h / max(1.0, float(src_h))

            display_reticle_x = x_offset + int(round((remote_x_offset + float(reticle_x)) * source_scale_x))
            display_reticle_y = y_offset + int(round((remote_y_offset + float(reticle_y)) * source_scale_y))
            center_x = x_offset + int(round((remote_x_offset + float(tracker_center_x)) * source_scale_x))
            center_y = y_offset + int(round((remote_y_offset + float(tracker_center_y)) * source_scale_y))
            box_w = int(round(tracker_snapshot.tracker_bb_w * source_scale_x))
            box_h = int(round(tracker_snapshot.tracker_bb_h * source_scale_y))
        else:
            scale_x = scaled_w / max(1.0, float(remote_w))
            scale_y = scaled_h / max(1.0, float(remote_h))
            display_reticle_x = x_offset + int(round(reticle_x * scale_x))
            display_reticle_y = y_offset + int(round(reticle_y * scale_y))
            center_x = x_offset + int(round(tracker_center_x * scale_x))
            center_y = y_offset + int(round(tracker_center_y * scale_y))
            box_w = int(round(tracker_snapshot.tracker_bb_w * scale_x))
            box_h = int(round(tracker_snapshot.tracker_bb_h * scale_y))
        if box_w <= 0 or box_h <= 0:
            return frame

        content_x1 = x_offset
        content_y1 = y_offset
        content_x2 = x_offset + scaled_w - 1
        content_y2 = y_offset + scaled_h - 1
        center_x = min(max(center_x, content_x1), content_x2)
        center_y = min(max(center_y, content_y1), content_y2)

        x1 = max(content_x1, center_x - box_w // 2)
        y1 = max(content_y1, center_y - box_h // 2)
        x2 = min(content_x2, center_x + box_w // 2)
        y2 = min(content_y2, center_y + box_h // 2)

        guide_x = display_reticle_x
        guide_y = display_reticle_y

        own_center_x = x_offset + scaled_w // 2
        own_center_y = y_offset + scaled_h // 2
        display_cam_id = self._camera_key_to_display_id(resolved_camera_key)
        own_box_x = center_x - box_w // 2
        own_box_y = center_y - box_h // 2
        publish_horizontal_fov_deg = self._get_camera_fov_deg(tracker_snapshot, resolved_camera_key)
        overlay_horizontal_fov_deg = (
            float(publish_horizontal_fov_deg)
            if float(publish_horizontal_fov_deg) > 0.0
            else float(self.FOV_H)
        )
        pan_offset_deg, tilt_offset_deg = self._compute_tracker_angles_deg(
            tracker_center_x=tracker_center_x,
            tracker_center_y=tracker_center_y,
            reticle_x=reticle_x,
            reticle_y=reticle_y,
            remote_w=remote_w,
            remote_h=remote_h,
            horizontal_fov_deg=overlay_horizontal_fov_deg,
        )
        self._tracker_pan_overlay_raw_deg = pan_offset_deg
        self._tracker_tilt_overlay_raw_deg = tilt_offset_deg
        self._update_tracker_publish_measurement(
            tracker_center_x=float(tracker_center_x),
            tracker_center_y=float(tracker_center_y),
            reticle_x=float(reticle_x),
            reticle_y=float(reticle_y),
            frame_width=int(remote_w),
            frame_height=int(remote_h),
            hfov_deg=float(publish_horizontal_fov_deg),
            camera_key=resolved_camera_key,
            track_cam_id=int(getattr(tracker_snapshot, "track_cam_id", 0) or 0),
        )
        box_color = (0, 255, 0) if drive_tracking_active else (255, 0, 0)
        cv2.drawMarker(
            frame,
            (guide_x, guide_y),
            box_color,
            markerType=cv2.MARKER_TILTED_CROSS,
            markerSize=22,
            thickness=3,
            line_type=cv2.LINE_AA,
        )
        cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 4)
        angle_text = f"P {pan_offset_deg:+.2f}  T {tilt_offset_deg:+.2f}"
        text_font = cv2.FONT_HERSHEY_SIMPLEX
        text_scale = 0.65
        text_thickness = 2
        text_size, text_baseline = cv2.getTextSize(angle_text, text_font, text_scale, text_thickness)
        text_x = max(content_x1 + 4, min(x1, content_x2 - text_size[0] - 8))
        text_y = y1 - 10
        if text_y - text_size[1] < content_y1:
            text_y = min(content_y2 - 6, y2 + text_size[1] + text_baseline + 10)
        box_x1 = max(content_x1, text_x - 4)
        box_y1 = max(content_y1, text_y - text_size[1] - 4)
        box_x2 = min(content_x2, text_x + text_size[0] + 4)
        box_y2 = min(content_y2, text_y + text_baseline + 4)
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (0, 0, 0), -1)
        self._draw_cv_text_with_outline(
            frame,
            angle_text,
            (text_x, text_y),
            font=text_font,
            font_scale=text_scale,
            color_bgr=(255, 255, 255),
            thickness=text_thickness,
        )
        cv2.drawMarker(
            frame,
            (center_x, center_y),
            box_color,
            markerType=cv2.MARKER_CROSS,
            markerSize=32,
            thickness=4,
            line_type=cv2.LINE_AA,
        )
        return frame

    def draw_local_tracker_overlay(
        self,
        frame,
        *,
        bbox: Tuple[int, int, int, int],
        history_points: Sequence[Tuple[float, float]],
        reticle_x: int,
        reticle_y: int,
        horizontal_fov_deg: float,
        source_resolution: Tuple[int, int],
        camera_key: str = "unknown",
        track_cam_id: int = 0,
    ):
        x, y, w, h = [int(v) for v in bbox]
        if w <= 0 or h <= 0:
            self.reset_dynamic_tracker_state()
            return frame

        remote_w = max(1, int(source_resolution[0]))
        remote_h = max(1, int(source_resolution[1]))
        if reticle_x <= 0:
            reticle_x = remote_w // 2
        if reticle_y <= 0:
            reticle_y = remote_h // 2
        center_x = x + (w / 2.0)
        center_y = y + (h / 2.0)
        pan_offset_deg, tilt_offset_deg = self._compute_tracker_angles_deg(
            tracker_center_x=float(center_x),
            tracker_center_y=float(center_y),
            reticle_x=int(reticle_x),
            reticle_y=int(reticle_y),
            remote_w=remote_w,
            remote_h=remote_h,
            horizontal_fov_deg=float(horizontal_fov_deg),
        )
        self._tracker_pan_overlay_raw_deg = pan_offset_deg
        self._tracker_tilt_overlay_raw_deg = tilt_offset_deg
        self._update_tracker_publish_measurement(
            tracker_center_x=float(center_x),
            tracker_center_y=float(center_y),
            reticle_x=float(reticle_x),
            reticle_y=float(reticle_y),
            frame_width=int(remote_w),
            frame_height=int(remote_h),
            hfov_deg=float(horizontal_fov_deg),
            camera_key=str(camera_key or "unknown"),
            track_cam_id=int(track_cam_id),
        )

        box_color = (0, 165, 255)
        trail_color = (0, 220, 255)
        center_color = (0, 240, 255)
        guide_point = self.map_remote_point_to_display(
            float(reticle_x),
            float(reticle_y),
            source_resolution=source_resolution,
            remote_resolution=source_resolution,
        )
        top_left = self.map_remote_point_to_display(
            float(x),
            float(y),
            source_resolution=source_resolution,
            remote_resolution=source_resolution,
        )
        bottom_right = self.map_remote_point_to_display(
            float(x + w - 1),
            float(y + h - 1),
            source_resolution=source_resolution,
            remote_resolution=source_resolution,
        )
        center_display = self.map_remote_point_to_display(
            float(center_x),
            float(center_y),
            source_resolution=source_resolution,
            remote_resolution=source_resolution,
        )
        if guide_point is None or top_left is None or bottom_right is None or center_display is None:
            return frame

        display_history = []
        for point_x, point_y in history_points:
            display_point = self.map_remote_point_to_display(
                float(point_x),
                float(point_y),
                source_resolution=source_resolution,
                remote_resolution=source_resolution,
            )
            if display_point is not None:
                display_history.append(display_point)
        if len(display_history) > 48:
            step = max(1, len(display_history) // 48)
            display_history = display_history[::step]
            if display_history[-1] != self.map_remote_point_to_display(
                float(history_points[-1][0]),
                float(history_points[-1][1]),
                source_resolution=source_resolution,
                remote_resolution=source_resolution,
            ):
                display_history.append(
                    self.map_remote_point_to_display(
                        float(history_points[-1][0]),
                        float(history_points[-1][1]),
                        source_resolution=source_resolution,
                        remote_resolution=source_resolution,
                    )
                )
            display_history = [point for point in display_history if point is not None]
        if len(display_history) >= 2:
            for index in range(1, len(display_history)):
                thickness = 1 if index < len(display_history) - 2 else 2
                cv2.line(
                    frame,
                    tuple(int(v) for v in display_history[index - 1]),
                    tuple(int(v) for v in display_history[index]),
                    trail_color,
                    thickness,
                    cv2.LINE_AA,
                )

        x1 = min(int(top_left[0]), int(bottom_right[0]))
        y1 = min(int(top_left[1]), int(bottom_right[1]))
        x2 = max(int(top_left[0]), int(bottom_right[0]))
        y2 = max(int(top_left[1]), int(bottom_right[1]))
        cv2.drawMarker(
            frame,
            (int(guide_point[0]), int(guide_point[1])),
            box_color,
            markerType=cv2.MARKER_TILTED_CROSS,
            markerSize=22,
            thickness=3,
            line_type=cv2.LINE_AA,
        )
        cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 3, cv2.LINE_AA)
        cv2.drawMarker(
            frame,
            (int(center_display[0]), int(center_display[1])),
            center_color,
            markerType=cv2.MARKER_CROSS,
            markerSize=26,
            thickness=3,
            line_type=cv2.LINE_AA,
        )

        angle_text = f"LOCAL CSRT  P {pan_offset_deg:+.2f}  T {tilt_offset_deg:+.2f}"
        text_font = cv2.FONT_HERSHEY_SIMPLEX
        text_scale = 0.62
        text_thickness = 2
        text_size, text_baseline = cv2.getTextSize(angle_text, text_font, text_scale, text_thickness)
        content_x1, content_y1, content_w, content_h = self._get_content_rect(source_resolution)
        content_x2 = content_x1 + content_w - 1
        content_y2 = content_y1 + content_h - 1
        text_x = max(content_x1 + 4, min(x1, content_x2 - text_size[0] - 8))
        text_y = y1 - 10
        if text_y - text_size[1] < content_y1:
            text_y = min(content_y2 - 6, y2 + text_size[1] + text_baseline + 10)
        box_x1 = max(content_x1, text_x - 4)
        box_y1 = max(content_y1, text_y - text_size[1] - 4)
        box_x2 = min(content_x2, text_x + text_size[0] + 4)
        box_y2 = min(content_y2, text_y + text_baseline + 4)
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (0, 0, 0), -1)
        self._draw_cv_text_with_outline(
            frame,
            angle_text,
            (text_x, text_y),
            font=text_font,
            font_scale=text_scale,
            color_bgr=(255, 255, 255),
            thickness=text_thickness,
        )
        return frame

    def _set_fullscreen_state(self, enabled: bool):
        self.fullscreen = bool(enabled)
        fullscreen_flag = cv2.WINDOW_FULLSCREEN if self.fullscreen else cv2.WINDOW_NORMAL
        cv2.setWindowProperty(self.window_name, cv2.WND_PROP_FULLSCREEN, fullscreen_flag)

        # Preserve aspect ratio and handle scaling in show_frame on a fixed canvas.
        try:
            cv2.setWindowProperty(self.window_name, cv2.WND_PROP_ASPECT_RATIO, cv2.WINDOW_KEEPRATIO)
        except Exception:
            pass

    def create_window(self):
        window_flags = cv2.WINDOW_NORMAL
        try:
            window_flags |= cv2.WINDOW_KEEPRATIO
        except Exception:
            pass
        if not self.highgui_mouse_bindings:
            try:
                window_flags |= cv2.WINDOW_GUI_NORMAL
            except Exception:
                pass
        cv2.namedWindow(self.window_name, window_flags)

        target_width, target_height = self.get_active_monitor_geometry(self.window_name)
        self.display_width = target_width
        self.display_height = target_height

        cv2.moveWindow(self.window_name, 0, 0)
        cv2.resizeWindow(self.window_name, target_width, target_height)
        try:
            self._set_fullscreen_state(True)
        except Exception:
            self.fullscreen = False

    def refresh_display_geometry(self, *, force: bool = False) -> None:
        if self.fullscreen:
            return
        now = time.perf_counter()
        if not force and (now - float(self._display_geometry_last_refresh)) < float(self._display_geometry_refresh_interval_sec):
            return
        try:
            x, y, width, height = cv2.getWindowImageRect(self.window_name)
            if width > 0 and height > 0:
                self.display_width = int(width)
                self.display_height = int(height)
                self._display_geometry_last_refresh = now
                return
        except Exception:
            pass

    def set_mouse_callback(self, callback):
        def _filtered_callback(event, x, y, flags, param):
            if (
                event != getattr(cv2, "EVENT_RBUTTONDBLCLK", None)
                and self._is_right_mouse_event(event, flags)
            ):
                return
            callback(event, x, y, flags, param)

        cv2.setMouseCallback(self.window_name, _filtered_callback)

    def get_active_monitor_geometry(self,window_title="Webcam OSD App"):
        if get_monitors is None:
            return self.frame_width, self.frame_height
        monitors = get_monitors()
        if not monitors:
            return self.frame_width, self.frame_height

        # Linux deployments commonly run through X11/Wayland where pygetwindow is
        # unavailable or unreliable, so fall back to the primary monitor geometry.
        if IS_LINUX or gw is None:
            primary_monitor = monitors[0]
            return primary_monitor.width, primary_monitor.height

        try:
            # Find the window by title
            window = gw.getWindowsWithTitle(window_title)[0]
            win_x, win_y = window.topleft

            # Iterate through all monitors
            for monitor in monitors:
                if (monitor.x <= win_x < monitor.x + monitor.width) and (monitor.y <= win_y < monitor.y + monitor.height):
                    return monitor.width, monitor.height

            # If not found, fallback to primary
            primary_monitor = monitors[0]
            return primary_monitor.width, primary_monitor.height

        except Exception as e:
            print(f"[ERROR] Active monitor detection failed: {e}")
            primary_monitor = monitors[0]
            return primary_monitor.width, primary_monitor.height

    def toggle_fullscreen(self):
        self._set_fullscreen_state(not self.fullscreen)

    def toggle_graticule_mode(self):
        self.current_mode_index = (self.current_mode_index + 1) % len(self.graticule_modes)
        print(f"Graticule mode changed to: {self.graticule_modes[self.current_mode_index]}")

    def set_graticule_mode(self, mode_name: str):
        if mode_name not in self.graticule_modes:
            return
        self.current_mode_index = self.graticule_modes.index(mode_name)
        print(f"Graticule mode changed to: {self.graticule_modes[self.current_mode_index]}")

    def get_graticule_mode(self) -> str:
        return self.graticule_modes[self.current_mode_index]

    def set_artificial_horizon_enabled(self, enabled: bool) -> None:
        self._artificial_horizon_enabled = bool(enabled)

    def toggle_artificial_horizon(self) -> bool:
        self._artificial_horizon_enabled = not self._artificial_horizon_enabled
        return self._artificial_horizon_enabled

    def is_artificial_horizon_enabled(self) -> bool:
        return bool(self._artificial_horizon_enabled)

    def set_star_field_enabled(self, enabled: bool) -> None:
        self._star_field_enabled = bool(enabled)

    def toggle_star_field(self) -> bool:
        self._star_field_enabled = not self._star_field_enabled
        return self._star_field_enabled

    def is_star_field_enabled(self) -> bool:
        return bool(self._star_field_enabled)

    def set_adsb_overlay_enabled(self, enabled: bool) -> None:
        self._adsb_overlay_enabled = bool(enabled)

    def toggle_adsb_overlay(self) -> bool:
        self._adsb_overlay_enabled = not self._adsb_overlay_enabled
        return self._adsb_overlay_enabled

    def is_adsb_overlay_enabled(self) -> bool:
        return bool(self._adsb_overlay_enabled)

    def set_adsb_cue_overlay_enabled(self, enabled: bool) -> None:
        self._adsb_cue_overlay_enabled = bool(enabled)

    def toggle_adsb_cue_overlay(self) -> bool:
        self._adsb_cue_overlay_enabled = not self._adsb_cue_overlay_enabled
        return self._adsb_cue_overlay_enabled

    def is_adsb_cue_overlay_enabled(self) -> bool:
        return bool(self._adsb_cue_overlay_enabled)

    def toggle_spotlight_article(self, article_label: str) -> bool:
        label = str(article_label or "").strip().upper()
        if not label:
            return False
        if label in self._spotlight_enabled_articles:
            self._spotlight_enabled_articles.remove(label)
            return False
        self._spotlight_enabled_articles.add(label)
        return True

    def is_spotlight_article_enabled(self, article_label: str) -> bool:
        return str(article_label or "").strip().upper() in self._spotlight_enabled_articles

    def get_enabled_spotlight_articles(self) -> Tuple[str, ...]:
        return tuple(sorted(self._spotlight_enabled_articles))

    @staticmethod
    def _rotation_x(angle_deg: float) -> np.ndarray:
        angle_rad = math.radians(float(angle_deg))
        c = math.cos(angle_rad)
        s = math.sin(angle_rad)
        return np.array(
            (
                (1.0, 0.0, 0.0),
                (0.0, c, -s),
                (0.0, s, c),
            ),
            dtype=np.float64,
        )

    @staticmethod
    def _rotation_y(angle_deg: float) -> np.ndarray:
        angle_rad = math.radians(float(angle_deg))
        c = math.cos(angle_rad)
        s = math.sin(angle_rad)
        return np.array(
            (
                (c, 0.0, s),
                (0.0, 1.0, 0.0),
                (-s, 0.0, c),
            ),
            dtype=np.float64,
        )

    @staticmethod
    def _rotation_z(angle_deg: float) -> np.ndarray:
        angle_rad = math.radians(float(angle_deg))
        c = math.cos(angle_rad)
        s = math.sin(angle_rad)
        return np.array(
            (
                (c, -s, 0.0),
                (s, c, 0.0),
                (0.0, 0.0, 1.0),
            ),
            dtype=np.float64,
        )

    @classmethod
    def _tracker_camera_basis(
        cls,
        *,
        mount_yaw_deg: float,
        mount_pitch_deg: float,
        pan_deg: float,
        tilt_deg: float,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        rotation = cls._rotation_z(float(mount_yaw_deg))
        rotation = rotation @ cls._rotation_z(float(pan_deg))
        rotation = rotation @ cls._rotation_y(-float(tilt_deg) + float(mount_pitch_deg))
        axis_right = rotation @ np.array((0.0, 1.0, 0.0), dtype=np.float64)
        axis_down = rotation @ np.array((0.0, 0.0, 1.0), dtype=np.float64)
        axis_forward = rotation @ np.array((1.0, 0.0, 0.0), dtype=np.float64)
        return axis_right, axis_down, axis_forward

    @classmethod
    def _gravity_vehicle_frame(cls, *, roll_deg: float, pitch_deg: float) -> np.ndarray:
        roll_rad = math.radians(float(roll_deg))
        pitch_rad = math.radians(float(pitch_deg))
        gravity = np.array(
            (
                -math.sin(pitch_rad),
                math.sin(roll_rad) * math.cos(pitch_rad),
                math.cos(roll_rad) * math.cos(pitch_rad),
            ),
            dtype=np.float64,
        )
        magnitude = float(np.linalg.norm(gravity))
        if magnitude <= 1e-9:
            return np.array((0.0, 0.0, 1.0), dtype=np.float64)
        return gravity / magnitude

    @staticmethod
    def _content_rect_for_source(
        frame_shape: tuple[int, int],
        source_resolution: Optional[Tuple[int, int]] = None,
        *,
        get_content_rect=None,
    ) -> tuple[int, int, int, int]:
        frame_h, frame_w = frame_shape
        if source_resolution is not None and callable(get_content_rect):
            return get_content_rect(source_resolution)
        return 0, 0, int(frame_w), int(frame_h)

    def draw_artificial_horizon(
        self,
        frame,
        *,
        roll_deg: float,
        pitch_deg: float,
        mount_yaw_deg: float,
        mount_pitch_deg: float,
        pan_deg: float,
        tilt_deg: float,
        source_resolution: Optional[Tuple[int, int]] = None,
    ) -> None:
        if not self._artificial_horizon_enabled:
            return

        frame_h, frame_w = frame.shape[:2]
        x_offset, y_offset, active_w, active_h = self._content_rect_for_source(
            (frame_h, frame_w),
            source_resolution,
            get_content_rect=self._get_content_rect,
        )
        if active_w <= 1 or active_h <= 1:
            return

        gravity_vehicle = self._gravity_vehicle_frame(roll_deg=roll_deg, pitch_deg=pitch_deg)
        axis_right, axis_down, axis_forward = self._tracker_camera_basis(
            mount_yaw_deg=mount_yaw_deg,
            mount_pitch_deg=mount_pitch_deg,
            pan_deg=pan_deg,
            tilt_deg=tilt_deg,
        )
        gravity_camera = np.array(
            (
                float(np.dot(gravity_vehicle, axis_right)),
                float(np.dot(gravity_vehicle, axis_down)),
                float(np.dot(gravity_vehicle, axis_forward)),
            ),
            dtype=np.float64,
        )
        gravity_norm = float(np.linalg.norm(gravity_camera))
        if gravity_norm <= 1e-9:
            return
        gravity_camera /= gravity_norm

        fx = (float(active_w) / 2.0) / max(1e-6, math.tan(math.radians(float(self.FOV_H)) / 2.0))
        fy = (float(active_h) / 2.0) / max(1e-6, math.tan(math.radians(float(self.FOV_V)) / 2.0))
        center_x = float(x_offset) + (float(active_w) / 2.0)
        center_y = float(y_offset) + (float(active_h) / 2.0)
        gx, gy, gz = (float(gravity_camera[0]), float(gravity_camera[1]), float(gravity_camera[2]))
        epsilon = 1e-6
        intersections: list[tuple[float, float]] = []

        def add_intersection(px: float, py: float) -> None:
            if px < float(x_offset) - 0.5 or px > float(x_offset + active_w - 1) + 0.5:
                return
            if py < float(y_offset) - 0.5 or py > float(y_offset + active_h - 1) + 0.5:
                return
            for existing_x, existing_y in intersections:
                if abs(existing_x - px) < 1.0 and abs(existing_y - py) < 1.0:
                    return
            intersections.append((px, py))

        if abs(gy) > epsilon:
            for px in (float(x_offset), float(x_offset + active_w - 1)):
                x_norm = (px - center_x) / fx
                y_norm = -((gx * x_norm) + gz) / gy
                add_intersection(px, center_y + (y_norm * fy))

        if abs(gx) > epsilon:
            for py in (float(y_offset), float(y_offset + active_h - 1)):
                y_norm = (py - center_y) / fy
                x_norm = -((gy * y_norm) + gz) / gx
                add_intersection(center_x + (x_norm * fx), py)

        if len(intersections) < 2:
            return

        best_pair: Optional[tuple[tuple[float, float], tuple[float, float]]] = None
        best_distance_sq = -1.0
        for index, first in enumerate(intersections):
            for second in intersections[index + 1:]:
                dx = float(second[0] - first[0])
                dy = float(second[1] - first[1])
                distance_sq = (dx * dx) + (dy * dy)
                if distance_sq > best_distance_sq:
                    best_distance_sq = distance_sq
                    best_pair = (first, second)
        if best_pair is None:
            return

        (x1, y1), (x2, y2) = best_pair
        direction = np.array((float(x2 - x1), float(y2 - y1)), dtype=np.float64)
        direction_norm = float(np.linalg.norm(direction))
        if direction_norm <= 1e-6:
            return
        direction /= direction_norm
        center_point = np.array((center_x, center_y), dtype=np.float64)
        gap_radius = max(10.0, float(min(active_w, active_h)) * 0.022)
        point_a = np.array((x1, y1), dtype=np.float64)
        point_b = np.array((x2, y2), dtype=np.float64)
        line_normal = np.array((-direction[1], direction[0]), dtype=np.float64)
        center_to_line = point_a - center_point
        line_offset = float(np.dot(center_to_line, line_normal))
        split_center = center_point + (line_normal * line_offset)
        projection_a = float(np.dot(point_a - split_center, direction))
        projection_b = float(np.dot(point_b - split_center, direction))
        if projection_a <= projection_b:
            segment_start = point_a
            segment_end = point_b
            split_projection_start = projection_a
            split_projection_end = projection_b
        else:
            segment_start = point_b
            segment_end = point_a
            split_projection_start = projection_b
            split_projection_end = projection_a
        left_end = split_center + (direction * max(split_projection_start, -gap_radius))
        right_start = split_center + (direction * min(split_projection_end, gap_radius))
        line_color = self._rgb_to_bgr(self._hud_palette["line_major"])
        line_thickness = 2

        if split_projection_start < -gap_radius:
            cv2.line(
                frame,
                (int(round(segment_start[0])), int(round(segment_start[1]))),
                (int(round(left_end[0])), int(round(left_end[1]))),
                line_color,
                line_thickness,
                cv2.LINE_AA,
            )
        if split_projection_end > gap_radius:
            cv2.line(
                frame,
                (int(round(right_start[0])), int(round(right_start[1]))),
                (int(round(segment_end[0])), int(round(segment_end[1]))),
                line_color,
                line_thickness,
                cv2.LINE_AA,
            )

    def show_fps(self, frame, fps, source_label: Optional[str] = None):
        h, w, _ = frame.shape

        # FPS block settings
        fps_block_width = 110
        fps_block_height = 20
        fps_padding = 20

        # FPS block position in the bottom-right corner.
        block_x = max(0, w - fps_block_width - fps_padding)
        block_y = max(0, h - fps_block_height - fps_padding)
        fps_text = f"FPS: {fps:.1f}"

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.5
        color = (0, 255, 255)  # Yellow
        thickness = 1

        if source_label:
            source_text = f"SRC: {source_label}"
            source_font_scale = 0.45
            source_padding_x = 8
            source_padding_y = 5
            max_source_w = max(120, min(360, w - fps_padding * 2))
            source_size, source_baseline = cv2.getTextSize(source_text, font, source_font_scale, thickness)
            while source_size[0] + source_padding_x * 2 > max_source_w and len(source_text) > 8:
                source_text = source_text[:-4].rstrip() + "..."
                source_size, source_baseline = cv2.getTextSize(source_text, font, source_font_scale, thickness)

            source_block_w = source_size[0] + source_padding_x * 2
            source_block_h = source_size[1] + source_baseline + source_padding_y * 2
            source_x = max(0, w - source_block_w - fps_padding)
            source_y = max(0, block_y - source_block_h - 5)
            source_overlay = frame.copy()
            cv2.rectangle(
                source_overlay,
                (source_x, source_y),
                (source_x + source_block_w, source_y + source_block_h),
                (0, 0, 0),
                -1,
            )
            frame = cv2.addWeighted(source_overlay, 0.8, frame, 0.2, 0)
            self._draw_cv_text_with_outline(
                frame,
                source_text,
                (source_x + source_padding_x, source_y + source_padding_y + source_size[1]),
                font=font,
                font_scale=source_font_scale,
                color_bgr=color,
                thickness=thickness,
            )

        # Draw translucent background
        overlay = frame.copy()
        cv2.rectangle(overlay, (block_x, block_y), (block_x + fps_block_width, block_y + fps_block_height),
                    (0, 0, 0), -1)
        alpha = 0.8
        frame = cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0)

        # Draw FPS text centered
        text_size, _ = cv2.getTextSize(fps_text, font, font_scale, thickness)
        text_x = block_x + (fps_block_width - text_size[0]) // 2
        text_y = block_y + fps_block_height - 5

        self._draw_cv_text_with_outline(
            frame,
            fps_text,
            (text_x, text_y),
            font=font,
            font_scale=font_scale,
            color_bgr=color,
            thickness=thickness,
        )

        return frame



    def draw_heading_graticule(self, frame, heading_angle):
        h, w, _ = frame.shape
        center_x = w // 2
        tape_y = self._scale_y(h, 80)
        title_center = (center_x, max(14, self._scale_y(h, 30)))
        box_center = (center_x, max(title_center[1] + 18, self._scale_y(h, 74)))
        self.draw_horizontal_graticule(
            frame,
            title="HEADING",
            center_value=float(heading_angle) % 360.0,
            title_center=title_center,
            box_center=box_center,
            tape_y=tape_y,
            tape_width=max(220, self._scale_x(w, 680)),
            display_range_deg=10,
            major_tick_spacing=5,
            minor_tick_spacing=1,
            sub_minor_tick_spacing=None,
            title_font_size=max(12, self._scale_y(h, 18)),
            label_font_size=max(12, self._scale_y(h, 18)),
            center_font_size=max(14, self._scale_y(h, 22)),
            wrap_at=360.0,
            tick_label_formatter=self.format_heading_value,
            center_formatter=self.format_heading_value,
            show_center_box=False,
        )

    def draw_tracking_box_helper(
        self,
        frame,
        *,
        source_resolution: Optional[Tuple[int, int]] = None,
        box_scale: float = 0.70,
    ) -> None:
        for p0, p1, color_rgb, thickness in self._build_tracking_box_helper_lines(
            frame.shape[:2],
            source_resolution=source_resolution,
            box_scale=box_scale,
        ):
            cv2.line(frame, p0, p1, self._rgb_to_bgr(color_rgb), thickness, cv2.LINE_AA)

    def _build_tracking_box_helper_lines(
        self,
        frame_shape: Tuple[int, int],
        *,
        source_resolution: Optional[Tuple[int, int]] = None,
        box_scale: float = 0.70,
    ) -> list[tuple[tuple[int, int], tuple[int, int], tuple[int, int, int], int]]:
        h, w = int(frame_shape[0]), int(frame_shape[1])
        box_scale = max(0.05, min(1.0, float(box_scale)))
        if source_resolution is not None:
            src_w = max(1, int(source_resolution[0]))
            src_h = max(1, int(source_resolution[1]))
            x_offset, y_offset, active_w, active_h = self._get_content_rect((src_w, src_h))
            scale_x = float(active_w) / float(src_w)
            scale_y = float(active_h) / float(src_h)
            box_w = max(2, int(round(src_w * box_scale * scale_x)))
            box_h = max(2, int(round(src_h * box_scale * scale_y)))
        else:
            x_offset, y_offset, active_w, active_h = 0, 0, w, h
            box_w = max(2, int(round(active_w * box_scale)))
            box_h = max(2, int(round(active_h * box_scale)))
        if active_w <= 0 or active_h <= 0:
            return []

        center_x = x_offset + active_w // 2
        center_y = y_offset + active_h // 2
        x1 = int(round(center_x - box_w / 2))
        y1 = int(round(center_y - box_h / 2))
        x2 = x1 + box_w
        y2 = y1 + box_h
        corner_len = max(16, min(box_w, box_h) // 10)
        color_rgb = self._hud_palette["line_major"]
        thickness = 2
        return [
            ((x1, y1), (x1 + corner_len, y1), color_rgb, thickness),
            ((x1, y1), (x1, y1 + corner_len), color_rgb, thickness),
            ((x2, y1), (x2 - corner_len, y1), color_rgb, thickness),
            ((x2, y1), (x2, y1 + corner_len), color_rgb, thickness),
            ((x1, y2), (x1 + corner_len, y2), color_rgb, thickness),
            ((x1, y2), (x1, y2 - corner_len), color_rgb, thickness),
            ((x2, y2), (x2 - corner_len, y2), color_rgb, thickness),
            ((x2, y2), (x2, y2 - corner_len), color_rgb, thickness),
        ]

    def draw_static_tracking_box_helper(
        self,
        frame,
        *,
        source_resolution: Optional[Tuple[int, int]] = None,
        box_scale: float = 0.70,
    ) -> None:
        h, w = frame.shape[:2]
        source_key = None if source_resolution is None else (int(source_resolution[0]), int(source_resolution[1]))
        cache_key = (w, h, source_key, round(float(box_scale), 4))
        if self._tracking_box_helper_overlay_key != cache_key or self._tracking_box_helper_overlay_cache is None:
            self._tracking_box_helper_overlay_cache = {
                "lines": self._build_tracking_box_helper_lines(
                    (h, w),
                    source_resolution=source_resolution,
                    box_scale=box_scale,
                )
            }
            self._tracking_box_helper_overlay_key = cache_key

        for p0, p1, color_rgb, thickness in self._tracking_box_helper_overlay_cache.get("lines", []):
            cv2.line(frame, p0, p1, self._rgb_to_bgr(color_rgb), thickness, cv2.LINE_AA)

    def draw_adsb_cue_overlays(
        self,
        frame,
        *,
        cues: Sequence[dict],
        source_resolution: Tuple[int, int],
    ) -> None:
        if not cues:
            return

        content_x, content_y, content_w, content_h = self._get_content_rect(source_resolution)
        content_x2 = content_x + content_w - 1
        content_y2 = content_y + content_h - 1
        box_color = (0, 220, 255)
        center_color = (0, 255, 255)
        text_font = cv2.FONT_HERSHEY_SIMPLEX
        text_scale = 0.56
        text_thickness = 2

        for cue in cues:
            try:
                remote_x = float(cue.get("remote_x"))
                remote_y = float(cue.get("remote_y"))
            except Exception:
                continue
            display_point = self.map_remote_point_to_display(
                remote_x,
                remote_y,
                source_resolution=source_resolution,
                remote_resolution=source_resolution,
            )
            if display_point is None:
                continue

            center_x = min(max(int(display_point[0]), content_x), content_x2)
            center_y = min(max(int(display_point[1]), content_y), content_y2)
            box_w = max(24, int(cue.get("box_width_px", 120) or 120))
            box_h = max(24, int(cue.get("box_height_px", 120) or 120))
            x1 = max(content_x, center_x - box_w // 2)
            y1 = max(content_y, center_y - box_h // 2)
            x2 = min(content_x2, center_x + box_w // 2)
            y2 = min(content_y2, center_y + box_h // 2)
            corner_len = max(12, min(x2 - x1, y2 - y1) // 5)
            for p0, p1 in (
                ((x1, y1), (x1 + corner_len, y1)),
                ((x1, y1), (x1, y1 + corner_len)),
                ((x2, y1), (x2 - corner_len, y1)),
                ((x2, y1), (x2, y1 + corner_len)),
                ((x1, y2), (x1 + corner_len, y2)),
                ((x1, y2), (x1, y2 - corner_len)),
                ((x2, y2), (x2 - corner_len, y2)),
                ((x2, y2), (x2, y2 - corner_len)),
            ):
                cv2.line(frame, p0, p1, box_color, 2, cv2.LINE_AA)

            cv2.drawMarker(
                frame,
                (center_x, center_y),
                center_color,
                markerType=cv2.MARKER_CROSS,
                markerSize=18,
                thickness=2,
                line_type=cv2.LINE_AA,
            )

            squawk = str(cue.get("squawk") or "").strip()
            callsign = str(cue.get("callsign") or "").strip()
            range_km = cue.get("range_km")
            range_text = ""
            try:
                if range_km is not None:
                    range_value = float(range_km)
                    if math.isfinite(range_value) and range_value >= 0.0:
                        range_text = f"{range_value:.1f}km"
            except Exception:
                range_text = ""
            label = " ".join(part for part in (squawk, callsign, range_text) if part)
            if not label:
                continue

            text_size, text_baseline = cv2.getTextSize(label, text_font, text_scale, text_thickness)
            text_x = max(content_x + 4, min(x1, content_x2 - text_size[0] - 8))
            text_y = y1 - 8
            if text_y - text_size[1] < content_y:
                text_y = min(content_y2 - 6, y2 + text_size[1] + text_baseline + 8)
            box_x1 = max(content_x, text_x - 4)
            box_y1 = max(content_y, text_y - text_size[1] - 4)
            box_x2 = min(content_x2, text_x + text_size[0] + 4)
            box_y2 = min(content_y2, text_y + text_baseline + 4)
            cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (0, 0, 0), -1)
            self._draw_cv_text_with_outline(
                frame,
                label,
                (text_x, text_y),
                font=text_font,
                font_scale=text_scale,
                color_bgr=(255, 255, 255),
                thickness=text_thickness,
            )

    def draw_lrf_readout(self, frame, range_m=None):
        return frame

    def draw_status_banner(self, frame, status_text, blink=True, font_scale=4.0, thickness=3, center=None, text_color=(0, 0, 255)):
        if not status_text:
            return frame

        blink_rate_hz = getattr(self, "status_blink_hz", 2.0)
        if blink and blink_rate_hz > 0 and int(time.time() * blink_rate_hz) % 2:
            return frame

        h, w, _ = frame.shape
        font = cv2.FONT_HERSHEY_SIMPLEX
        padding = 10

        font_scale = max(0.4, float(font_scale))
        thickness = max(1, int(thickness))
        text_size, baseline = cv2.getTextSize(status_text, font, font_scale, thickness)
        text_w, text_h = text_size
        max_text_w = max(40, w - 40 - padding * 2)
        if text_w > max_text_w:
            resize_ratio = float(max_text_w) / float(max(1, text_w))
            font_scale = max(0.4, font_scale * resize_ratio)
            text_size, baseline = cv2.getTextSize(status_text, font, font_scale, thickness)
            text_w, text_h = text_size

        if center is None:
            center_x = w // 2
            center_y = h // 2
        else:
            center_x = int(center[0])
            center_y = int(center[1])
        box_x1 = max(10, center_x - text_w // 2 - padding)
        box_x2 = min(w - 10, center_x + text_w // 2 + padding)
        box_y1 = center_y - (text_h + baseline + padding * 2) // 2
        box_y2 = box_y1 + text_h + baseline + padding * 2

        overlay = frame.copy()
        cv2.rectangle(overlay, (box_x1, box_y1), (box_x2, box_y2), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.4, frame, 0.6, 0, frame)

        text_x = center_x - text_w // 2
        text_y = box_y1 + padding + text_h
        self._draw_cv_text_with_outline(
            frame,
            status_text,
            (text_x, text_y),
            font=font,
            font_scale=font_scale,
            color_bgr=text_color,
            thickness=thickness,
        )
        return frame

    def draw_hover_pan_tilt_tooltip(
        self,
        frame,
        tracker_snapshot: TrackerTelemetrySnapshot,
        camera_key: str,
        source_resolution: Tuple[int, int],
        source_canvas_resolution: Optional[Tuple[int, int]] = None,
    ):
        if self._mouse_display_x is None or self._mouse_display_y is None:
            return frame

        reticle_x, reticle_y = self._get_reticle_center_for_key(tracker_snapshot, camera_key)
        if reticle_x <= 0 or reticle_y <= 0:
            return frame

        remote_w, remote_h = self._get_remote_frame_size(reticle_x, reticle_y, source_resolution)
        horizontal_fov_deg = self._get_camera_fov_deg_for_key(tracker_snapshot, camera_key)
        native_point = self.map_display_point_to_remote(
            display_x=self._mouse_display_x,
            display_y=self._mouse_display_y,
            source_resolution=source_resolution,
            remote_resolution=(remote_w, remote_h),
            source_canvas_resolution=source_canvas_resolution,
        )
        if native_point is None:
            return frame

        native_pan_offset_deg, native_tilt_offset_deg = self._compute_tracker_angles_deg(
            tracker_center_x=int(native_point[0]),
            tracker_center_y=int(native_point[1]),
            reticle_x=reticle_x,
            reticle_y=reticle_y,
            remote_w=remote_w,
            remote_h=remote_h,
            horizontal_fov_deg=horizontal_fov_deg,
        )
        primary_text = f"P {native_pan_offset_deg:+.2f}  T {native_tilt_offset_deg:+.2f}"
        secondary_text = f"Offset P {native_pan_offset_deg:+.2f}  T {native_tilt_offset_deg:+.2f}"

        h, w = frame.shape[:2]
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.62
        thickness = 2
        padding_x = 8
        padding_y = 6
        primary_size, primary_baseline = cv2.getTextSize(primary_text, font, font_scale, thickness)
        secondary_size, secondary_baseline = cv2.getTextSize(secondary_text, font, font_scale, thickness)
        primary_w, primary_h = primary_size
        secondary_w, secondary_h = secondary_size

        anchor_x = int(self._mouse_display_x) + 16
        anchor_y = int(self._mouse_display_y) - 14
        box_w = max(primary_w, secondary_w) + padding_x * 2
        primary_box_h = primary_h + primary_baseline + padding_y * 2
        secondary_box_h = secondary_h + secondary_baseline + padding_y * 2
        stack_gap = 4
        stack_h = primary_box_h + stack_gap + secondary_box_h

        box_x1 = min(max(0, anchor_x), max(0, w - box_w - 1))
        stack_y1 = anchor_y - primary_h - padding_y
        if stack_y1 < 0:
            stack_y1 = min(max(0, h - stack_h - 1), int(self._mouse_display_y) + 16)

        primary_y1 = stack_y1
        primary_y2 = min(h - 1, primary_y1 + primary_box_h)
        secondary_y1 = min(h - 1, primary_y2 + stack_gap)
        secondary_y2 = min(h - 1, secondary_y1 + secondary_box_h)
        box_x2 = min(w - 1, box_x1 + box_w)

        cv2.rectangle(frame, (box_x1, primary_y1), (box_x2, primary_y2), (0, 255, 255), -1)
        self._draw_cv_text_with_outline(
            frame,
            primary_text,
            (box_x1 + padding_x, primary_y1 + padding_y + primary_h),
            font=font,
            font_scale=font_scale,
            color_bgr=(0, 0, 0),
            thickness=thickness,
        )
        cv2.rectangle(frame, (box_x1, secondary_y1), (box_x2, secondary_y2), (0, 165, 255), -1)
        self._draw_cv_text_with_outline(
            frame,
            secondary_text,
            (box_x1 + padding_x, secondary_y1 + padding_y + secondary_h),
            font=font,
            font_scale=font_scale,
            color_bgr=(0, 0, 0),
            thickness=thickness,
        )
        return frame




    def draw_pan_graticule(self, frame, angle, source_resolution: Optional[Tuple[int, int]] = None):
        h, w, _ = frame.shape
        center_x = w // 2
        tape_y = self._scale_y(h, 815)
        title_center = (center_x, self._scale_y(h, 756))
        box_center = (center_x, self._scale_y(h, 804))
        if source_resolution is not None:
            _, _, active_w, _ = self._get_content_rect(source_resolution)
        else:
            active_w = w
        tape_width = max(260, self._scale_x(w, 880))
        half_fov_rad = math.radians(max(1e-6, float(self.FOV_H))) / 2.0
        display_range_deg = math.degrees(
            math.atan(
                (float(tape_width) / max(1.0, float(active_w)))
                * math.tan(half_fov_rad)
            )
        )
        display_range_deg = max(1.0, display_range_deg)
        sub_minor_tick_spacing = 0.1 if float(self.FOV_H) < 25.0 else None
        self.draw_horizontal_graticule(
            frame,
            title="PAN",
            center_value=float(angle),
            title_center=title_center,
            box_center=box_center,
            tape_y=tape_y,
            tape_width=tape_width,
            display_range_deg=display_range_deg,
            major_tick_spacing=5,
            minor_tick_spacing=1,
            sub_minor_tick_spacing=sub_minor_tick_spacing,
            title_font_size=max(12, self._scale_y(h, 18)),
            label_font_size=max(12, self._scale_y(h, 18)),
            center_font_size=max(14, self._scale_y(h, 22)),
            wrap_at=None,
            tick_label_formatter=self.format_signed_degree,
            center_formatter=self.format_signed_degree,
            show_center_box=False,
            motion_offset_deg=self._tracker_pan_overlay_raw_deg,
        )



    def draw_tilt_graticule(self, frame, angle, source_resolution: Optional[Tuple[int, int]] = None):
        h, w, _ = frame.shape
        scale_x = w - self._scale_x(w, 92)
        base_y0 = self._scale_y(h, 215)
        base_y1 = self._scale_y(h, 765)
        if source_resolution is not None:
            _, y_offset, _, active_h = self._get_content_rect(source_resolution)
        else:
            y_offset = 0
            active_h = h
        center_y = int(round(float(y_offset) + (float(active_h) / 2.0)))
        tape_height = max(220, base_y1 - base_y0)
        half_fov_rad = math.radians(max(1e-6, float(self.FOV_V))) / 2.0
        display_range_deg = math.degrees(
            math.atan(
                (float(tape_height) / max(1.0, float(active_h)))
                * math.tan(half_fov_rad)
            )
        )
        display_range_deg = max(1.0, display_range_deg)
        sub_minor_tick_spacing = 0.1 if float(self.FOV_V) < 25.0 else None
        active_y0 = int(y_offset)
        active_y1 = int(y_offset + active_h - 1)
        y0 = max(active_y0, center_y - (tape_height // 2))
        y1 = min(active_y1, center_y + (tape_height // 2))
        title_center = (scale_x + self._scale_x(w, 20), max(18, y0 - self._scale_y(h, 34)))
        self.draw_vertical_graticule(
            frame,
            title="ELEVATION",
            center_value=float(angle),
            scale_x=scale_x,
            title_center=title_center,
            y0=y0,
            y1=y1,
            display_range_deg=display_range_deg,
            major_tick_spacing=5,
            minor_tick_spacing=1,
            sub_minor_tick_spacing=sub_minor_tick_spacing,
            title_font_size=max(12, self._scale_y(h, 18)),
            label_font_size=max(12, self._scale_y(h, 18)),
            motion_offset_deg=self._tracker_tilt_overlay_raw_deg,
        )




    def draw_graticule(self, frame, source_resolution: Optional[Tuple[int, int]] = None):
        mode = self.graticule_modes[self.current_mode_index]
        h, w, _ = frame.shape
        color = (0, 255, 0)
        thickness = 2
        font = cv2.FONT_HERSHEY_SIMPLEX

        tick_spacing = 10
        long_tick_every = 50
        label_every = 50
        tick_length = 10
        long_tick_length = 20

        if source_resolution is not None:
            x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
            center_x = x_offset + active_w // 2
            center_y = y_offset + active_h // 2
        else:
            x_offset, y_offset, active_w, active_h = 0, 0, w, h
            center_x = w // 2
            center_y = h // 2

        deg_range_x = int(self.FOV_H / 2)  # Half left, half right
        deg_range_y = int(self.FOV_V / 2)
        half_hfov_rad = math.radians(max(1e-6, self.FOV_H)) / 2.0
        half_vfov_rad = math.radians(max(1e-6, self.FOV_V)) / 2.0
        tan_half_hfov = math.tan(half_hfov_rad)
        tan_half_vfov = math.tan(half_vfov_rad)


        if mode == "Horizontal" or mode == "Both":
            for deg in range(0, (deg_range_x + 1)//3):  # from 0 to FOV/3
                angle_rad = math.radians(float(deg))
                px = int(round((math.tan(angle_rad) / max(1e-6, tan_half_hfov)) * (active_w / 2.0)))
                for direction in [-1, 1]:
                    x = center_x + px * direction
                    if x < x_offset or x >= x_offset + active_w:
                        continue
                    is_long = (deg % 5 == 0)
                    line_length = long_tick_length if is_long else tick_length
                    cv2.line(frame, (x, center_y - line_length // 2), (x, center_y + line_length // 2), color, thickness)
                    if is_long and deg != 0:
                        label_value = deg * direction
                        label = f"{abs(label_value):d}"
                        text_size = cv2.getTextSize(label, font, 0.65, 2)[0]
                        text_x = x - text_size[0] // 2
                        text_y = center_y + line_length + 15
                        self._draw_cv_text_with_outline(
                            frame,
                            label,
                            (text_x, text_y),
                            font=font,
                            font_scale=0.65,
                            color_bgr=color,
                            thickness=2,
                        )

        if mode == "Vertical" or mode == "Both":
            for deg in range(0, (deg_range_y + 1)//3):
                angle_rad = math.radians(float(deg))
                py = int(round((math.tan(angle_rad) / max(1e-6, tan_half_vfov)) * (active_h / 2.0)))
                for direction in [-1, 1]:
                    y = center_y + py * direction
                    if y < y_offset or y >= y_offset + active_h:
                        continue
                    is_long = (deg % 5 == 0)
                    line_length = long_tick_length if is_long else tick_length
                    cv2.line(frame, (center_x - line_length // 2, y), (center_x + line_length // 2, y), color, thickness)
                    if is_long and deg != 0:
                        label_value = deg * direction
                        label = f"{abs(label_value):d}"
                        self._draw_cv_text_with_outline(
                            frame,
                            label,
                            (center_x + line_length + 5, y + 5),
                            font=font,
                            font_scale=0.65,
                            color_bgr=color,
                            thickness=2,
                        )

        if mode == "CROSSHAIR":
            cv2.line(frame, (center_x - 50, center_y), (center_x + 50, center_y), color, 3)
            cv2.line(frame, (center_x, center_y-50), (center_x, center_y + 50), color, 3)

        elif mode == "CircleCROSSHAIR":
            center_x, center_y = w // 2, h // 2
            radius = min(w, h) // 4
            tick_outer = radius + 5
            label_radius = radius + 20
            font = cv2.FONT_HERSHEY_SIMPLEX

            # Draw base circle and center cross
            cv2.circle(frame, (center_x, center_y), radius, (0, 255, 0), 2)
            cv2.line(frame, (center_x, 0+h//6), (center_x, h-h//6), (0, 255, 0), 2)
            cv2.line(frame, (0+w//6, center_y), (w-w//6, center_y), (0, 255, 0), 2)

            for angle in range(0, 360, 10):
                theta = np.radians(-angle + 90)  # CLOCKWISE with 0° at top

                # Tick marks
                x1 = int(center_x + radius * np.cos(theta))
                y1 = int(center_y - radius * np.sin(theta))
                x2 = int(center_x + tick_outer * np.cos(theta))
                y2 = int(center_y - tick_outer * np.sin(theta))
                cv2.line(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

                # Labels every 10°
                if angle % 10 == 0:
                    label = f"{angle}"
                    label_color = (255, 255, 255)  # Always white
                    text_size, _ = cv2.getTextSize(label, font, 0.75, 2)
                    lw, lh = text_size

                    # Label center
                    lx = int(center_x + label_radius * np.cos(theta))
                    ly = int(center_y - label_radius * np.sin(theta))

                    # Angle to rotate text outward (upright optional)
                    rot_angle = angle - 90  # keep upright outward
                    rot_angle = rot_angle if rot_angle <= 180 else rot_angle - 360  # Normalize

                    # Create label image
                    rotated = self._make_rotated_text_sprite(
                        label,
                        font=font,
                        font_scale=0.75,
                        color_bgr=label_color,
                        thickness=2,
                        rotation_deg=-rot_angle,
                        outline_bgr=(18, 18, 18) if self.hud_text_outline_enabled else None,
                    )

                    # Overlay the rotated label
                    tx = lx - lw
                    ty = ly - lh
                    h_, w_ = rotated.shape[:2]

                    if 0 <= tx < w and 0 <= ty < h:
                        x1_clip = max(0, tx)
                        y1_clip = max(0, ty)
                        x2_clip = min(w, tx + w_)
                        y2_clip = min(h, ty + h_)

                        roi = frame[y1_clip:y2_clip, x1_clip:x2_clip]
                        rot_crop = rotated[0:(y2_clip - y1_clip), 0:(x2_clip - x1_clip)]
                        mask = cv2.cvtColor(rot_crop, cv2.COLOR_BGR2GRAY)
                        _, mask = cv2.threshold(mask, 10, 255, cv2.THRESH_BINARY)
                        mask_inv = cv2.bitwise_not(mask)

                        bg = cv2.bitwise_and(roi, roi, mask=mask_inv)
                        fg = cv2.bitwise_and(rot_crop, rot_crop, mask=mask)
                        dst = cv2.add(bg, fg)
                        frame[y1_clip:y2_clip, x1_clip:x2_clip] = dst

    def draw_graticule(self, frame, source_resolution: Optional[Tuple[int, int]] = None):
        mode = self.graticule_modes[self.current_mode_index]
        h, w, _ = frame.shape
        center_major_color = self._hud_palette["line_major"]
        center_minor_color = self._hud_palette["line_minor"]
        center_text_color = self._hud_palette["text_primary"]
        center_alpha = 0.65
        font = cv2.FONT_HERSHEY_SIMPLEX

        tick_length = 10
        long_tick_length = 20

        if source_resolution is not None:
            x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
            center_x = x_offset + active_w // 2
            center_y = y_offset + active_h // 2
        else:
            x_offset, y_offset, active_w, active_h = 0, 0, w, h
            center_x = w // 2
            center_y = h // 2

        deg_range_x = int(self.FOV_H / 2)
        deg_range_y = int(self.FOV_V / 2)
        half_hfov_rad = math.radians(max(1e-6, self.FOV_H)) / 2.0
        half_vfov_rad = math.radians(max(1e-6, self.FOV_V)) / 2.0
        tan_half_hfov = math.tan(half_hfov_rad)
        tan_half_vfov = math.tan(half_vfov_rad)

        if mode == "Horizontal" or mode == "Both":
            for deg in range(0, (deg_range_x + 1) // 3):
                angle_rad = math.radians(float(deg))
                px = int(round((math.tan(angle_rad) / max(1e-6, tan_half_hfov)) * (active_w / 2.0)))
                for direction in [-1, 1]:
                    x = center_x + px * direction
                    if x < x_offset or x >= x_offset + active_w:
                        continue
                    is_long = (deg % 5 == 0)
                    line_length = long_tick_length if is_long else tick_length
                    tick_color = center_major_color if is_long else center_minor_color
                    tick_thickness = 2 if is_long else 1
                    cv2.line(
                        frame,
                        (x, center_y - line_length // 2),
                        (x, center_y + line_length // 2),
                        self._rgb_to_bgr(tick_color),
                        tick_thickness,
                        cv2.LINE_AA,
                    )
                    if is_long and deg != 0:
                        self.draw_text(
                            frame,
                            f"{abs(deg * direction):d}",
                            (x, center_y + line_length + 10),
                            font_role="numeric",
                            font_size=max(10, self._scale_y(h, 14)),
                            color=center_text_color,
                            anchor="mt",
                            alpha=center_alpha,
                        )

        if mode == "Vertical" or mode == "Both":
            for deg in range(0, (deg_range_y + 1) // 3):
                angle_rad = math.radians(float(deg))
                py = int(round((math.tan(angle_rad) / max(1e-6, tan_half_vfov)) * (active_h / 2.0)))
                for direction in [-1, 1]:
                    y = center_y + py * direction
                    if y < y_offset or y >= y_offset + active_h:
                        continue
                    is_long = (deg % 5 == 0)
                    line_length = long_tick_length if is_long else tick_length
                    tick_color = center_major_color if is_long else center_minor_color
                    tick_thickness = 2 if is_long else 1
                    cv2.line(
                        frame,
                        (center_x - line_length // 2, y),
                        (center_x + line_length // 2, y),
                        self._rgb_to_bgr(tick_color),
                        tick_thickness,
                        cv2.LINE_AA,
                    )
                    if is_long and deg != 0:
                        self.draw_text(
                            frame,
                            f"{abs(deg * direction):d}",
                            (center_x + line_length + 8, y),
                            font_role="numeric",
                            font_size=max(10, self._scale_y(h, 14)),
                            color=center_text_color,
                            anchor="lm",
                            alpha=center_alpha,
                        )

        if mode == "CROSSHAIR":
            cv2.line(frame, (center_x - 50, center_y), (center_x + 50, center_y), self._rgb_to_bgr(center_major_color), 2, cv2.LINE_AA)
            cv2.line(frame, (center_x, center_y - 50), (center_x, center_y + 50), self._rgb_to_bgr(center_major_color), 2, cv2.LINE_AA)

        elif mode == "CircleCROSSHAIR":
            center_x, center_y = w // 2, h // 2
            radius = min(w, h) // 4
            tick_outer = radius + 5
            label_radius = radius + 20

            cv2.circle(frame, (center_x, center_y), radius, self._rgb_to_bgr(center_major_color), 1, cv2.LINE_AA)
            cv2.line(frame, (center_x, h // 6), (center_x, h - h // 6), self._rgb_to_bgr(center_major_color), 1, cv2.LINE_AA)
            cv2.line(frame, (w // 6, center_y), (w - w // 6, center_y), self._rgb_to_bgr(center_major_color), 1, cv2.LINE_AA)

            for angle in range(0, 360, 10):
                theta = np.radians(-angle + 90)
                x1 = int(center_x + radius * np.cos(theta))
                y1 = int(center_y - radius * np.sin(theta))
                x2 = int(center_x + tick_outer * np.cos(theta))
                y2 = int(center_y - tick_outer * np.sin(theta))
                cv2.line(frame, (x1, y1), (x2, y2), self._rgb_to_bgr(center_major_color), 1, cv2.LINE_AA)

                if angle % 10 == 0:
                    label = f"{angle}"
                    text_size, _ = cv2.getTextSize(label, font, 0.58, 1)
                    lw, lh = text_size
                    lx = int(center_x + label_radius * np.cos(theta))
                    ly = int(center_y - label_radius * np.sin(theta))
                    rot_angle = angle - 90
                    rot_angle = rot_angle if rot_angle <= 180 else rot_angle - 360
                    rotated = self._make_rotated_text_sprite(
                        label,
                        font=font,
                        font_scale=0.58,
                        color_bgr=self._rgb_to_bgr(center_text_color),
                        thickness=1,
                        rotation_deg=-rot_angle,
                        outline_bgr=(18, 18, 18) if self.hud_text_outline_enabled else None,
                    )
                    tx = lx - lw
                    ty = ly - lh
                    h_, w_ = rotated.shape[:2]

                    if 0 <= tx < w and 0 <= ty < h:
                        x1_clip = max(0, tx)
                        y1_clip = max(0, ty)
                        x2_clip = min(w, tx + w_)
                        y2_clip = min(h, ty + h_)
                        roi = frame[y1_clip:y2_clip, x1_clip:x2_clip]
                        rot_crop = rotated[0:(y2_clip - y1_clip), 0:(x2_clip - x1_clip)]
                        mask = cv2.cvtColor(rot_crop, cv2.COLOR_BGR2GRAY)
                        _, mask = cv2.threshold(mask, 10, 255, cv2.THRESH_BINARY)
                        mask_inv = cv2.bitwise_not(mask)
                        bg = cv2.bitwise_and(roi, roi, mask=mask_inv)
                        fg = cv2.bitwise_and(rot_crop, rot_crop, mask=mask)
                        frame[y1_clip:y2_clip, x1_clip:x2_clip] = cv2.add(bg, fg)

    def draw_navigation_block(self, frame, lat, lon, cog, sog, alt, accuracy,utc_datetime, satellites_used):
        if not self.show_imu_gps:
            return frame
        h, w, _ = frame.shape
        padding = 20
        block_width = 250
        block_height = 150

        block_x = w - block_width - padding
        block_y = h - block_height - padding

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.65
        text_color = (0, 255, 255)  # Yellowish
        thickness = 1
        line_height =20

        # === Draw translucent background ===
        overlay = frame.copy()
        cv2.rectangle(overlay, (block_x, block_y), (block_x + block_width, block_y + block_height),
                    (0, 0, 0), -1)  # Black rectangle
        alpha = 0.8  # Transparency factor (0: fully transparent, 1: fully opaque)
        frame = cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0)

        # === Formatted Data ===
        lat_str = f"Lat: {lat:+.5f} deg"
        lon_str = f"Lon: {lon:+.5f} deg"
        cog_str = f"COG: {0.0 if cog is None else int(cog):03f} deg"
        sog_str = f"SOG: {0.0 if sog is None else sog:.1f} kt"
        alt_str = f"Alt: {0.0 if alt is None else alt:.1f} m"
        accu_str =f"Accuracy: {0.0 if accuracy is None else accuracy:.4f} m"
        date_str = utc_datetime.strftime("%d %b %y")
        time_str = utc_datetime.strftime("%H:%M:%S")
        satellites_used = 0 if satellites_used is None else satellites_used

        lines = [
            lat_str,
            lon_str,
            cog_str,
            sog_str,
            alt_str,
            accu_str,
            f"{time_str}  {date_str}"
        ]

        x_text = block_x + 8  # small padding from left inside box
        y_text = block_y + 22  # start near top inside box

        # === Draw all text lines ===
        for line in lines:
            self._draw_cv_text_with_outline(
                frame,
                line,
                (x_text, y_text),
                font=font,
                font_scale=font_scale,
                color_bgr=text_color,
                thickness=thickness,
            )
            y_text += line_height

        # === Satellite Icon and Fix Status ===
        sat_x = block_x + block_width - 35
        sat_y = int((block_y + block_height/2))

        fix_color = (0, 255, 0) if satellites_used >= 4 else (0, 0, 255)

        current_time = time.time()
        blink_on = (int(current_time * 2) % 2) == 0  # Slow blink at 2 Hz

        # Always show satellite icon
        self.draw_satellite_icon(frame, sat_x, sat_y, fix_color)

        # Satellite count
        sat_count_text = str(satellites_used)
        self._draw_cv_text_with_outline(
            frame,
            sat_count_text,
            (sat_x + 12, sat_y + 4),
            font=font,
            font_scale=font_scale,
            color_bgr=fix_color,
            thickness=thickness,
        )

        # Blink "NO FIX" if bad fix
        if satellites_used < 4 and blink_on:
            self._draw_cv_text_with_outline(
                frame,
                "NO FIX",
                (x_text, block_y + block_height - 10),
                font=font,
                font_scale=font_scale,
                color_bgr=(0, 0, 255),
                thickness=thickness,
            )

        return frame






    def format_dms_simple(self, decimal_deg, is_lat=True):
        degrees = int(decimal_deg)
        minutes_float = abs(decimal_deg - degrees) * 60
        minutes = int(minutes_float)
        seconds = (minutes_float - minutes) * 60

        hemi = 'N' if decimal_deg >= 0 else 'S' if is_lat else ('E' if decimal_deg >= 0 else 'W')
        return f"{abs(degrees)}deg{minutes}'{seconds:.2f}\" {hemi}"



    def draw_satellite_icon(self, frame, x, y, color=(0, 255, 0)):
        # Smaller, cleaner cross with optional center dot
        size = 2
        cv2.line(frame, (x - size, y), (x + size, y), color, 1)
        cv2.line(frame, (x, y - size), (x, y + size), color, 1)
        cv2.rectangle(frame, (x - 1, y - 1), (x + 1, y + 1), color, 1)

    def show_pip_zoom(self,draw_frame,on_track,bbox):
         # Position the PIPs in the top right corner
        if (on_track):
            x, y, w, h = bbox
            roi = draw_frame[y:y+h, x:x+w]
            zoom = cv2.resize(roi, (160, 160))
            h_full, w_full = draw_frame.shape[:2]
            pip_x = 10
            pip_y = 10
            draw_frame[pip_y:pip_y+160, pip_x:pip_x+160] = zoom
            cv2.rectangle(draw_frame, (pip_x, pip_y), (pip_x+160, pip_y+160), (255, 255, 255), 1)
            self._draw_cv_text_with_outline(
                draw_frame,
                "Zoom",
                (15, 160 - 10),
                font=cv2.FONT_HERSHEY_SIMPLEX,
                font_scale=0.5,
                color_bgr=(255, 255, 255),
                thickness=1,
            )

    def prepare_frame(self, frame):
        prep_perf = {
            "prep_resize_ms": 0.0,
            "prep_clear_ms": 0.0,
            "prep_copy_ms": 0.0,
            "prep_alloc_ms": 0.0,
        }
        target_w = max(1, int(self.display_width))
        target_h = max(1, int(self.display_height))
        src_h, src_w = frame.shape[:2]

        if src_w == target_w and src_h == target_h:
            self._hud_perf_last_prep_ms = prep_perf
            return frame

        scale = min(target_w / src_w, target_h / src_h)
        scaled_w = max(1, int(round(src_w * scale)))
        scaled_h = max(1, int(round(src_h * scale)))
        x_offset = (target_w - scaled_w) // 2
        y_offset = (target_h - scaled_h) // 2
        interpolation = cv2.INTER_LINEAR
        layout = (src_w, src_h, target_w, target_h, scaled_w, scaled_h, x_offset, y_offset, str(frame.dtype))
        if self._prepare_frame_layout != layout or self._prepare_frame_canvas is None or self._prepare_frame_resized is None:
            alloc_t0 = time.perf_counter()
            self._prepare_frame_layout = layout
            self._prepare_frame_canvas = np.zeros((target_h, target_w, 3), dtype=frame.dtype)
            self._prepare_frame_resized = np.empty((scaled_h, scaled_w, 3), dtype=frame.dtype)
            prep_perf["prep_alloc_ms"] = (time.perf_counter() - alloc_t0) * 1000.0

        canvas = self._prepare_frame_canvas
        resized = self._prepare_frame_resized
        resize_t0 = time.perf_counter()
        cv2.resize(frame, (scaled_w, scaled_h), dst=resized, interpolation=interpolation)
        prep_perf["prep_resize_ms"] = (time.perf_counter() - resize_t0) * 1000.0
        clear_t0 = time.perf_counter()
        if y_offset > 0:
            canvas[:y_offset, :, :] = 0
        bottom = y_offset + scaled_h
        if bottom < target_h:
            canvas[bottom:, :, :] = 0
        if x_offset > 0:
            canvas[:, :x_offset, :] = 0
        right = x_offset + scaled_w
        if right < target_w:
            canvas[:, right:, :] = 0
        prep_perf["prep_clear_ms"] = (time.perf_counter() - clear_t0) * 1000.0
        copy_t0 = time.perf_counter()
        canvas[y_offset:y_offset + scaled_h, x_offset:x_offset + scaled_w] = resized
        prep_perf["prep_copy_ms"] = (time.perf_counter() - copy_t0) * 1000.0
        self._hud_perf_last_prep_ms = prep_perf
        return canvas

    def show_frame(self, frame):
        cv2.imshow(self.window_name, frame)



    def destroy_window(self):
        cv2.destroyAllWindows()
