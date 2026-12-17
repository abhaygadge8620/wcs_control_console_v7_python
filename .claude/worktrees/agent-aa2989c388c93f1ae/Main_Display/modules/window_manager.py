import cv2
import os
import numpy as np
import datetime
import time
import platform
import math
from typing import Optional, Sequence, Tuple
from PIL import ImageFont, ImageDraw, Image
from screeninfo import get_monitors

IS_LINUX = platform.system().lower() == "linux"

if not IS_LINUX:
    try:
        import pygetwindow as gw
    except Exception:
        gw = None
else:
    gw = None

from modules.config_loader import WindowSettings
from modules.multicast_telemetry import TrackerTelemetrySnapshot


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
    def __init__(self, cam_resolution, window_name="Webcam Viewer", settings: Optional[WindowSettings] = None):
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
        self.highgui_mouse_bindings = bool(self._settings.highgui_mouse_bindings)
        self._tracker_pan_motion_deg: Optional[float] = None
        self._tracker_tilt_motion_deg: Optional[float] = None
        self._tracker_pan_publish_deg: Optional[float] = None
        self._tracker_tilt_publish_deg: Optional[float] = None
        self._mouse_display_x: Optional[int] = None
        self._mouse_display_y: Optional[int] = None

    def reset_dynamic_tracker_state(self) -> None:
        self._tracker_pan_motion_deg = None
        self._tracker_tilt_motion_deg = None
        self._tracker_pan_publish_deg = None
        self._tracker_tilt_publish_deg = None

    def get_tracker_motion_deg(self) -> Tuple[Optional[float], Optional[float]]:
        return self._tracker_pan_motion_deg, self._tracker_tilt_motion_deg

    def get_tracker_publish_deg(self) -> Tuple[Optional[float], Optional[float]]:
        return self._tracker_pan_publish_deg, self._tracker_tilt_publish_deg

    def update_mouse_position(self, display_x: int, display_y: int) -> None:
        self._mouse_display_x = int(display_x)
        self._mouse_display_y = int(display_y)

    def clear_mouse_position(self) -> None:
        self._mouse_display_x = None
        self._mouse_display_y = None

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
        cv2.putText(
            frame,
            prompt_text,
            (box_x1 + padding_x, box_y1 + padding_y + text_size[1]),
            font,
            text_scale,
            (255, 255, 255),
            text_thickness,
            cv2.LINE_AA,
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
    def _get_tracker_center(cls, tracker_snapshot: TrackerTelemetrySnapshot) -> Tuple[int, int]:
        camera_key = cls._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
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
    def _get_reticle_center(cls, tracker_snapshot: TrackerTelemetrySnapshot) -> Tuple[int, int]:
        camera_key = cls._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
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
    def _get_camera_fov_deg(cls, tracker_snapshot: TrackerTelemetrySnapshot) -> float:
        camera_key = cls._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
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
            cv2.putText(
                frame,
                line,
                (x1 + pad_x, text_y),
                font,
                font_scale,
                (0, 255, 255),
                thickness,
                cv2.LINE_AA,
            )

    def draw_tracker_overlay(
        self,
        frame,
        tracker_snapshot: TrackerTelemetrySnapshot,
        source_resolution: Tuple[int, int],
        camera_name: str,
        use_source_frame_mapping: bool = False,
    ):
        tracker_center_x, tracker_center_y = self._get_tracker_center(tracker_snapshot)
        has_tracker_box = (
            tracker_center_x > 0
            and tracker_center_y > 0
            and tracker_snapshot.tracker_bb_w > 0
            and tracker_snapshot.tracker_bb_h > 0
        )
        if not tracker_snapshot.active and not has_tracker_box:
            self._tracker_pan_motion_deg = None
            self._tracker_tilt_motion_deg = None
            self._tracker_pan_publish_deg = None
            self._tracker_tilt_publish_deg = None
            return frame

        blink_rate_hz = getattr(self, "status_blink_hz", 2.0)
        blink_on = True
        if blink_rate_hz > 0:
            blink_on = int(time.time() * blink_rate_hz) % 2 == 0

        overlay = frame.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        panel_x = 20
        panel_y = 20
        panel_w = 280
        panel_h = 78
        cv2.rectangle(overlay, (panel_x, panel_y), (panel_x + panel_w, panel_y + panel_h), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.45, frame, 0.55, 0, frame)

        if blink_on:
            cv2.putText(frame, "TRACKING", (panel_x + 12, panel_y + 30), font, 0.9, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.putText(frame, camera_name, (panel_x + 12, panel_y + 62), font, 0.9, (255, 255, 255), 2, cv2.LINE_AA)

        if not has_tracker_box:
            return frame

        content_rect = self._get_content_rect(source_resolution)
        reticle_x, reticle_y = self._get_reticle_center(tracker_snapshot)
        x_offset, y_offset, scaled_w, scaled_h = content_rect
        remote_w, remote_h = self._get_remote_frame_size(reticle_x, reticle_y, source_resolution)

        if use_source_frame_mapping:
            src_w = max(1, int(source_resolution[0]))
            src_h = max(1, int(source_resolution[1]))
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
        camera_key = self._resolve_tracker_camera_key(tracker_snapshot.track_cam_id)
        display_cam_id = self._camera_key_to_display_id(camera_key)
        own_box_x = center_x - box_w // 2
        own_box_y = center_y - box_h // 2
        horizontal_fov_deg = self._get_camera_fov_deg(tracker_snapshot)
        pan_offset_deg, tilt_offset_deg = self._compute_tracker_angles_deg(
            tracker_center_x=tracker_center_x,
            tracker_center_y=tracker_center_y,
            reticle_x=reticle_x,
            reticle_y=reticle_y,
            remote_w=remote_w,
            remote_h=remote_h,
            horizontal_fov_deg=horizontal_fov_deg,
        )
        self._tracker_pan_motion_deg = pan_offset_deg
        self._tracker_tilt_motion_deg = tilt_offset_deg
        self._tracker_pan_publish_deg = pan_offset_deg
        self._tracker_tilt_publish_deg = tilt_offset_deg
        debug_lines = [
            f"Track cam: {display_cam_id} ({camera_key.upper()})",
            f"Own image: {scaled_w} x {scaled_h}",
            f"Tracker telem C: ({tracker_snapshot.tracker_ret_x}, {tracker_snapshot.tracker_ret_y})",
            f"Tracker telem B: {tracker_snapshot.tracker_bb_w} x {tracker_snapshot.tracker_bb_h}",
            f"Tracker frame: {remote_w} x {remote_h}",
            f"Own box TL: ({own_box_x}, {own_box_y})",
            f"Own box C: ({center_x}, {center_y})",
            f"Own box B: {box_w} x {box_h}",
        ]
        if use_source_frame_mapping:
            debug_lines.insert(2, f"Source image: {source_resolution[0]} x {source_resolution[1]}")
        if self.show_tracker_telemetry:
            self._draw_tracker_debug_panel(frame, debug_lines)

        cv2.drawMarker(
            frame,
            (guide_x, guide_y),
            (255, 0, 0),
            markerType=cv2.MARKER_TILTED_CROSS,
            markerSize=22,
            thickness=3,
            line_type=cv2.LINE_AA,
        )
        cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 0, 0), 4)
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
        overlay = frame.copy()
        cv2.rectangle(overlay, (box_x1, box_y1), (box_x2, box_y2), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.45, frame, 0.55, 0, frame)
        cv2.putText(
            frame,
            angle_text,
            (text_x, text_y),
            text_font,
            text_scale,
            (255, 255, 255),
            text_thickness,
            cv2.LINE_AA,
        )
        cv2.drawMarker(
            frame,
            (center_x, center_y),
            (255, 0, 0),
            markerType=cv2.MARKER_CROSS,
            markerSize=32,
            thickness=4,
            line_type=cv2.LINE_AA,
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

    def refresh_display_geometry(self) -> None:
        if self.fullscreen:
            return
        try:
            x, y, width, height = cv2.getWindowImageRect(self.window_name)
            if width > 0 and height > 0:
                self.display_width = int(width)
                self.display_height = int(height)
                return
        except Exception:
            pass

    def set_mouse_callback(self, callback):
        def _filtered_callback(event, x, y, flags, param):
            if self._is_right_mouse_event(event, flags):
                return
            callback(event, x, y, flags, param)

        cv2.setMouseCallback(self.window_name, _filtered_callback)

    def get_active_monitor_geometry(self,window_title="Webcam OSD App"):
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
            cv2.putText(
                frame,
                source_text,
                (source_x + source_padding_x, source_y + source_padding_y + source_size[1]),
                font,
                source_font_scale,
                color,
                thickness,
                cv2.LINE_AA,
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

        cv2.putText(
            frame,
            fps_text,
            (text_x, text_y),
            font,
            font_scale,
            color,
            thickness,
            cv2.LINE_AA
        )

        return frame



    def draw_heading_graticule(self, frame, heading_angle):
        h, w, _ = frame.shape
        center_x = w // 2
        bar_width = int(w * 0.4)  # Width of visible heading tape
        display_range_deg = 10
        pixels_per_deg = bar_width / (display_range_deg * 2)

        tape_y = 5  # Tape baseline
        direction = 1  # Ticks below the tape

        # --- Tick Style (for graticule labels) ---
        major_tick_spacing = 5
        minor_tick_spacing = 1
        major_tick_length = 16
        major_tick_thickness = 3
        minor_tick_length = 8
        minor_tick_thickness = 2
        label_font_scale = 1.15
        label_font_thickness = 3

        # --- Box Text Style (for heading box) ---
        box_font_scale = 1.5
        box_font_thickness = 2

        # --- Draw fixed blue triangle pointer ---
        pt1 = (center_x, tape_y)
        pt2 = (center_x - 16, tape_y + direction * 20)
        pt3 = (center_x + 16, tape_y + direction * 20)
        cv2.drawContours(frame, [np.array([pt1, pt2, pt3], dtype=np.int32)], 0, (255, 0, 0), -1)

        # === Draw Heading Angle Readout Box ===
        heading_angle = heading_angle % 360  # Normalize between 0-359
        angle_text = f"{heading_angle:05.1f}"  # Always 6 characters: xxx.yy

        font = cv2.FONT_HERSHEY_SIMPLEX
        text_color = (0, 165, 255)  # Orange
        box_border_color = (255, 255, 255)  # White

        # Measure text size for box
        text_size, baseline = cv2.getTextSize(angle_text, font, box_font_scale, box_font_thickness)
        text_w, text_h = text_size

        # Center the box horizontally
        box_x1 = center_x - (text_w + 8) // 2
        box_y1 = tape_y + 50  # Positioned lower under triangle
        box_x2 = box_x1 + text_w + 8
        box_y2 = box_y1 + text_h + 8

        # Draw box
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), box_border_color, thickness=1)

        # Draw angle text inside box
        text_x = box_x1 + 4
        text_y = box_y1 + text_h + 4
        cv2.putText(frame, angle_text, (text_x, text_y), font, box_font_scale, text_color, box_font_thickness, cv2.LINE_AA)

        # --- Draw tape ticks ---
        start_angle = heading_angle - display_range_deg
        end_angle = heading_angle + display_range_deg
        first_tick = int(np.floor(start_angle / minor_tick_spacing)) * minor_tick_spacing
        last_tick = int(np.ceil(end_angle / minor_tick_spacing)) * minor_tick_spacing

        for tick_angle in range(first_tick, last_tick + 1, minor_tick_spacing):
            delta = tick_angle - heading_angle
            x = int(center_x + delta * pixels_per_deg)

            if 0 <= x < w:
                wrapped_angle = tick_angle % 360

                # Determine if major or minor tick
                if wrapped_angle % major_tick_spacing == 0:
                    tick_length = major_tick_length
                    tick_thickness = major_tick_thickness
                else:
                    tick_length = minor_tick_length
                    tick_thickness = minor_tick_thickness

                # Draw tick
                cv2.line(frame, (x, tape_y), (x, tape_y + direction * tick_length), (255, 255, 255), tick_thickness)

                # Only draw labels at major ticks
                if wrapped_angle % major_tick_spacing == 0:
                    label = f"{wrapped_angle:03d}"  # Always 3 digits (e.g., 005, 015)
                    if 0 <= wrapped_angle <= 180:
                        label_color = (0, 255, 0)  # Green
                    else:
                        label_color = (0, 0, 255)  # Red

                    label_size, _ = cv2.getTextSize(label, font, label_font_scale, label_font_thickness)
                    label_x = x - label_size[0] // 2
                    label_y = tape_y + direction * (tick_length + 25)

                    cv2.putText(frame, label, (label_x, label_y),
                                font, label_font_scale, label_color, label_font_thickness, cv2.LINE_AA)

    def draw_lrf_readout(self, frame, range_m=None):
        h, w, _ = frame.shape
        center_x = w // 2
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 1.0
        thickness = 2
        padding_x = 10
        padding_y = 8

        if range_m is None:
            lrf_text = "--- m"
        else:
            lrf_text = f"LRF: {float(range_m):.1f} m"

        text_size, baseline = cv2.getTextSize(lrf_text, font, font_scale, thickness)
        text_w, text_h = text_size

        box_x1 = center_x - (text_w + padding_x * 2) // 2
        box_y1 = 105
        box_x2 = center_x + (text_w + padding_x * 2) // 2
        box_y2 = box_y1 + text_h + baseline + padding_y * 2

        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), (0, 0, 0), -1)

        text_x = center_x - text_w // 2
        text_y = box_y1 + padding_y + text_h
        cv2.putText(frame, lrf_text, (text_x, text_y), font, font_scale, (255, 255, 255), thickness, cv2.LINE_AA)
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
        cv2.putText(frame, status_text, (text_x, text_y), font, font_scale, text_color, thickness, cv2.LINE_AA)
        return frame

    @staticmethod
    def _draw_motion_triangle_horizontal(frame, x: int, tape_y: int, direction: int, color) -> None:
        pt1 = (x, tape_y)
        pt2 = (x - 12, tape_y + direction * 14)
        pt3 = (x + 12, tape_y + direction * 14)
        cv2.drawContours(frame, [np.array([pt1, pt2, pt3], dtype=np.int32)], 0, color, -1)

    @staticmethod
    def _draw_motion_triangle_vertical(frame, tape_x: int, y: int, color) -> None:
        pt1 = (tape_x, y)
        pt2 = (tape_x + 14, y - 12)
        pt3 = (tape_x + 14, y + 12)
        cv2.drawContours(frame, [np.array([pt1, pt2, pt3], dtype=np.int32)], 0, color, -1)

    def draw_hover_pan_tilt_tooltip(
        self,
        frame,
        tracker_snapshot: TrackerTelemetrySnapshot,
        camera_key: str,
        source_resolution: Tuple[int, int],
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
            source_resolution=(remote_w, remote_h),
            remote_resolution=(remote_w, remote_h),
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
        cv2.putText(
            frame,
            primary_text,
            (box_x1 + padding_x, primary_y1 + padding_y + primary_h),
            font,
            font_scale,
            (0, 0, 0),
            thickness,
            cv2.LINE_AA,
        )
        cv2.rectangle(frame, (box_x1, secondary_y1), (box_x2, secondary_y2), (0, 165, 255), -1)
        cv2.putText(
            frame,
            secondary_text,
            (box_x1 + padding_x, secondary_y1 + padding_y + secondary_h),
            font,
            font_scale,
            (0, 0, 0),
            thickness,
            cv2.LINE_AA,
        )
        return frame




    def draw_pan_graticule(self, frame, angle, source_resolution: Optional[Tuple[int, int]] = None):
        h, w, _ = frame.shape
        if source_resolution is not None:
            x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
            center_x = x_offset + active_w // 2
            tape_y = y_offset + active_h - 5
            x_min = x_offset
            x_max = x_offset + active_w
        else:
            center_x = w // 2
            active_w = w
            tape_y = h - 5
            x_min = 0
            x_max = w
        display_range_deg = 15
        pixels_per_deg = active_w / max(1.0, self.FOV_H)
        direction = -1  # ticks drawn above tape

        # --- Tick Style (for graticule labels) ---
        major_tick_spacing = 5
        minor_tick_spacing = 1
        major_tick_length = 16
        major_tick_thickness = 3
        minor_tick_length = 8
        minor_tick_thickness = 2
        label_font_scale = 1.15
        label_font_thickness = 3

        # --- Box Text Style (for angle box) ---
        box_font_scale = 1.5
        box_font_thickness = 2

        # --- Draw fixed red triangle pointer ---
        pt1 = (center_x, tape_y)
        pt2 = (center_x - 16, tape_y + direction * 20)
        pt3 = (center_x + 16, tape_y + direction * 20)
        cv2.drawContours(frame, [np.array([pt1, pt2, pt3], dtype=np.int32)], 0, (0, 0, 255), -1)

        # === Draw Pan Angle Readout Box ===
        angle_text = f"{angle:+.2f}"

        font = cv2.FONT_HERSHEY_SIMPLEX
        text_color = (0, 165, 255)  # Orange
        box_border_color = (255, 255, 255)  # White

        # Measure text size for box
        text_size, baseline = cv2.getTextSize(angle_text, font, box_font_scale, box_font_thickness)
        text_w, text_h = text_size

        # Center the box horizontally
        box_x1 = center_x - (text_w + 8) // 2
        box_y1 = tape_y - 105
        box_x2 = box_x1 + text_w + 8
        box_y2 = box_y1 + text_h + 8

        # Draw box
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), box_border_color, thickness=1)

        # Draw angle text inside box
        text_x = box_x1 + 4
        text_y = box_y1 + text_h + 2
        cv2.putText(frame, angle_text, (text_x, text_y), font, box_font_scale, text_color, box_font_thickness, cv2.LINE_AA)

        # --- Draw tape ticks ---
        start_angle = angle - display_range_deg
        end_angle = angle + display_range_deg
        first_tick = int(np.floor(start_angle / minor_tick_spacing)) * minor_tick_spacing
        last_tick = int(np.ceil(end_angle / minor_tick_spacing)) * minor_tick_spacing

        for tick_angle in range(first_tick, last_tick + 1, minor_tick_spacing):
            delta = tick_angle - angle
            x = int(center_x + delta * pixels_per_deg)

            if x_min <= x < x_max:
                # Determine if major or minor tick
                if tick_angle % major_tick_spacing == 0:
                    tick_length = major_tick_length
                    tick_thickness = major_tick_thickness
                else:
                    tick_length = minor_tick_length
                    tick_thickness = minor_tick_thickness

                # Draw tick
                cv2.line(frame, (x, tape_y), (x, tape_y + direction * tick_length), (0, 255, 0), tick_thickness)

                # Only draw labels at major ticks
                if tick_angle % major_tick_spacing == 0:
                    label_value = int(round(float(tick_angle)))
                    label = f"{abs(label_value):d}"
                    label_color = (0, 0, 255) if label_value < 0 else (0, 255, 0)

                    label_size, _ = cv2.getTextSize(label, font, label_font_scale, label_font_thickness)
                    label_x = x - label_size[0] // 2
                    label_y = tape_y + direction * (tick_length + 20)

                    cv2.putText(frame, label, (label_x, label_y),
                                font, label_font_scale, label_color, label_font_thickness, cv2.LINE_AA)

        motion_pan_deg = self._tracker_pan_motion_deg
        if motion_pan_deg is not None and abs(float(motion_pan_deg)) <= display_range_deg:
            motion_x = int(round(center_x + float(motion_pan_deg) * pixels_per_deg))
            if x_min <= motion_x < x_max:
                self._draw_motion_triangle_horizontal(frame, motion_x, tape_y, direction, (0, 255, 255))



    def draw_tilt_graticule(self, frame, angle, source_resolution: Optional[Tuple[int, int]] = None):
        h, w, _ = frame.shape
        if source_resolution is not None:
            x_offset, y_offset, active_w, active_h = self._get_content_rect(source_resolution)
            center_y = y_offset + active_h // 2
            tape_x = x_offset + 5
            y_min = y_offset
            y_max = y_offset + active_h
        else:
            center_y = h // 2
            active_h = h
            tape_x = 5
            y_min = 0
            y_max = h
        display_range_deg = 15
        pixels_per_deg = active_h / max(1.0, self.FOV_V)
        direction = 1  # ticks towards right

        # --- Tick Style (for graticule labels) ---
        major_tick_spacing = 5
        minor_tick_spacing = 1
        major_tick_length = 16
        major_tick_thickness = 3
        minor_tick_length = 8
        minor_tick_thickness = 2
        label_font_scale = 1.15
        label_font_thickness = 3

        # --- Box Text Style (for angle box) ---
        box_font_scale = 1.5
        box_font_thickness = 2

        # --- Draw fixed red triangle pointer (right facing) ---
        pt1 = (tape_x, center_y)
        pt2 = (tape_x + 20, center_y - 16)
        pt3 = (tape_x + 20, center_y + 16)
        cv2.drawContours(frame, [np.array([pt1, pt2, pt3], dtype=np.int32)], 0, (0, 0, 255), -1)

        # === Draw Angle Readout Box ===
        angle_text = f"{angle:+.2f}"

        font = cv2.FONT_HERSHEY_SIMPLEX
        text_color = (0, 165, 255)  # Orange
        box_border_color = (255, 255, 255)  # White

        # Measure text size
        text_size, baseline = cv2.getTextSize(angle_text, font, box_font_scale, box_font_thickness)
        text_w, text_h = text_size

        # Position the box just beside the triangle
        box_x1 = tape_x + 120  # Move the box clear of the tilt tape labels
        box_y1 = center_y - text_h // 2 - 4
        box_x2 = box_x1 + text_w + 8
        box_y2 = center_y + text_h // 2 + 4

        # Draw white border box
        cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), box_border_color, thickness=-1)

        # Draw orange angle text inside
        text_x = box_x1 + 4
        text_y = center_y + text_h // 2 - 2
        cv2.putText(frame, angle_text, (text_x, text_y), font, box_font_scale, text_color, box_font_thickness, cv2.LINE_AA)

        # --- Draw tape ticks ---
        start_angle = angle - display_range_deg
        end_angle = angle + display_range_deg
        first_tick = int(np.floor(start_angle / minor_tick_spacing)) * minor_tick_spacing
        last_tick = int(np.ceil(end_angle / minor_tick_spacing)) * minor_tick_spacing

        for tick_angle in range(first_tick, last_tick + 1, minor_tick_spacing):
            delta = tick_angle - angle
            y = int(center_y - delta * pixels_per_deg)

            if y_min <= y < y_max:
                # Determine if major or minor tick
                if tick_angle % major_tick_spacing == 0:
                    tick_length = major_tick_length
                    tick_thickness = major_tick_thickness
                else:
                    tick_length = minor_tick_length
                    tick_thickness = minor_tick_thickness

                # Draw tick
                cv2.line(frame, (tape_x, y), (tape_x + direction * tick_length, y), (0, 255, 0), tick_thickness)

                # Draw label only at major ticks
                if tick_angle % major_tick_spacing == 0:
                    label_value = int(round(float(tick_angle)))
                    label = f"{abs(label_value):d}"
                    label_color = (0, 0, 255) if label_value < 0 else (0, 255, 0)
                    label_size, _ = cv2.getTextSize(label, font, label_font_scale, label_font_thickness)
                    label_x = tape_x + direction * (tick_length + 5)
                    label_y = y + label_size[1] // 2

                    cv2.putText(frame, label, (label_x, label_y),
                                font, label_font_scale, label_color, label_font_thickness, cv2.LINE_AA)

        motion_tilt_deg = self._tracker_tilt_motion_deg
        if motion_tilt_deg is not None and abs(float(motion_tilt_deg)) <= display_range_deg:
            motion_y = int(round(center_y - float(motion_tilt_deg) * pixels_per_deg))
            if y_min <= motion_y < y_max:
                self._draw_motion_triangle_vertical(frame, tape_x, motion_y, (0, 255, 255))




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
                        cv2.putText(frame, label, (text_x, text_y), font, 0.65, color, 2, cv2.LINE_AA)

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
                        cv2.putText(frame, label, (center_x + line_length + 5, y + 5), font, 0.65, color, 2, cv2.LINE_AA)

        if mode == "Crosshair":
            cv2.line(frame, (center_x - 50, center_y), (center_x + 50, center_y), color, 3)
            cv2.line(frame, (center_x, center_y-50), (center_x, center_y + 50), color, 3)

        elif mode == "CircleCrosshair":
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
                    label_img = np.zeros((lh * 2, lw * 2, 3), dtype=np.uint8)
                    cv2.putText(label_img, label, (lw // 2, lh + 2), font, 0.75, label_color, 2, cv2.LINE_AA)
                    M = cv2.getRotationMatrix2D((lw, lh), -rot_angle, 1)
                    rotated = cv2.warpAffine(label_img, M, (lw * 2, lh * 2), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0))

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
            cv2.putText(frame, line, (x_text, y_text), font, font_scale, text_color, thickness, cv2.LINE_AA)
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
        cv2.putText(frame, sat_count_text, (sat_x + 12, sat_y + 4),
                    font, font_scale, fix_color, thickness, cv2.LINE_AA)

        # Blink "NO FIX" if bad fix
        if satellites_used < 4 and blink_on:
            cv2.putText(frame, "NO FIX", (x_text, block_y + block_height - 10),
                        font, font_scale, (0, 0, 255), thickness, cv2.LINE_AA)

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
            cv2.putText(draw_frame, "Zoom", (15, 160 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    def prepare_frame(self, frame):
        target_w = max(1, int(self.display_width))
        target_h = max(1, int(self.display_height))
        src_h, src_w = frame.shape[:2]

        if src_w == target_w and src_h == target_h:
            return frame

        scale = min(target_w / src_w, target_h / src_h)
        scaled_w = max(1, int(round(src_w * scale)))
        scaled_h = max(1, int(round(src_h * scale)))
        interpolation = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
        resized = cv2.resize(frame, (scaled_w, scaled_h), interpolation=interpolation)

        canvas = np.zeros((target_h, target_w, 3), dtype=frame.dtype)
        x_offset = (target_w - scaled_w) // 2
        y_offset = (target_h - scaled_h) // 2
        canvas[y_offset:y_offset + scaled_h, x_offset:x_offset + scaled_w] = resized
        return canvas

    def show_frame(self, frame):
        cv2.imshow(self.window_name, frame)



    def destroy_window(self):
        cv2.destroyAllWindows()
