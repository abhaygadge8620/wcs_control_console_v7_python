from __future__ import annotations
from dataclasses import dataclass
import os
from typing import Callable, List, Sequence, Tuple

import cv2
import numpy as np
try:
    from PIL import ImageFont, ImageDraw, Image
    PIL_AVAILABLE = True
except Exception:
    ImageFont = None
    ImageDraw = None
    Image = None
    PIL_AVAILABLE = False

from modules.video_sources import VideoSource


@dataclass(frozen=True)
class _MenuHitBox:
    kind: str
    value: str
    rect: Tuple[int, int, int, int]


class ContextMenuManager:
    ROOT_VIDEO_SOURCE = "video_source"
    ROOT_GRID_SELECT = "grid_select"
    ROOT_OVERLAYS = "overlays"
    ROOT_TRACING = "tracing"
    ROOT_QUIT = "quit"
    MENU_BUTTON_SIZE = 44
    MENU_MARGIN = 10
    ROOT_WIDTH = 180
    ROOT_ROW_HEIGHT = 36
    ROOT_ROW_COUNT = 5

    def __init__(self, text_outline_enabled: bool = False):
        self._visible = False
        self._anchor = (40, 40)
        self._last_frame_size = (0, 0)
        self._active_root = self.ROOT_TRACING
        self._selected_video_index = -1
        self._selected_grid_mode = ""
        self._artificial_horizon_enabled = False
        self._star_field_enabled = False
        self._adsb_overlay_enabled = False
        self._adsb_cue_overlay_enabled = False
        self._spotlight_enabled_articles = set()
        self._active_tracking_source = "none"
        self._root_hitboxes: List[_MenuHitBox] = []
        self._submenu_hitboxes: List[_MenuHitBox] = []
        self._panel_fill_bgr = (14, 12, 10)
        self._panel_border_bgr = (44, 47, 42)
        self._text_bgr = (230, 232, 230)
        self._text_secondary_bgr = (170, 174, 168)
        self._active_fill_bgr = (34, 38, 40)
        self._text_outline_enabled = bool(text_outline_enabled)
        repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self._font_paths = {
            "label": os.path.join(repo_root, "assets", "fonts", "Inter", "static", "Inter_18pt-Medium.ttf"),
            "label_fallback": os.path.join(repo_root, "assets", "fonts", "Inter", "static", "Inter_18pt-Regular.ttf"),
        }
        self._font_cache = {}
        self._text_cache = {}

    def _root_order(self) -> Tuple[str, ...]:
        return (
            self.ROOT_TRACING,
            self.ROOT_GRID_SELECT,
            self.ROOT_OVERLAYS,
            self.ROOT_VIDEO_SOURCE,
            self.ROOT_QUIT,
        )

    def _root_label(self, root_value: str) -> str:
        if root_value == self.ROOT_TRACING:
            return "Tracking"
        if root_value == self.ROOT_GRID_SELECT:
            return "Grid Select"
        if root_value == self.ROOT_OVERLAYS:
            return "Overlays"
        if root_value == self.ROOT_VIDEO_SOURCE:
            return "Video Source"
        return "Quit"

    def _load_font(self, font_size: int):
        key = int(font_size)
        cached = self._font_cache.get(key)
        if cached is not None:
            return cached
        font = None
        if PIL_AVAILABLE and ImageFont is not None:
            for font_path in (self._font_paths["label"], self._font_paths["label_fallback"]):
                if os.path.exists(font_path):
                    try:
                        font = ImageFont.truetype(font_path, size=max(8, int(font_size)))
                        break
                    except OSError:
                        continue
            if font is None:
                font = ImageFont.load_default()
        self._font_cache[key] = font
        return font

    def _measure_text(self, text: str, font_size: int) -> Tuple[int, int]:
        font = self._load_font(font_size)
        if font is not None and hasattr(font, "getbbox"):
            bbox = font.getbbox(text)
            return int(bbox[2] - bbox[0]), int(bbox[3] - bbox[1])
        font_scale = max(0.38, float(font_size) / 28.0)
        text_size, _baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 1)
        return int(text_size[0]), int(text_size[1])

    def _get_text_bitmap(self, text: str, font_size: int, color_bgr: Tuple[int, int, int]):
        outline_bgr = (18, 18, 18) if self._text_outline_enabled else None
        outline_width = max(1, int(round(float(font_size) / 18.0))) if outline_bgr is not None else 0
        key = (
            text,
            int(font_size),
            tuple(int(c) for c in color_bgr),
            outline_bgr,
            outline_width,
        )
        cached = self._text_cache.get(key)
        if cached is not None:
            return cached
        font = self._load_font(font_size)
        if font is None or not PIL_AVAILABLE or Image is None or ImageDraw is None:
            return None
        bbox = font.getbbox(text)
        pad = max(2, outline_width + 2)
        patch_w = max(1, int(bbox[2] - bbox[0]) + pad * 2)
        patch_h = max(1, int(bbox[3] - bbox[1]) + pad * 2)
        patch = Image.new("RGBA", (patch_w, patch_h), (0, 0, 0, 0))
        draw = ImageDraw.Draw(patch)
        color_rgb = (int(color_bgr[2]), int(color_bgr[1]), int(color_bgr[0]), 255)
        draw.text(
            (pad - bbox[0], pad - bbox[1]),
            text,
            font=font,
            fill=color_rgb,
            stroke_width=outline_width,
            stroke_fill=None if outline_bgr is None else (outline_bgr[2], outline_bgr[1], outline_bgr[0], 255),
        )
        bitmap = np.array(patch)
        self._text_cache[key] = bitmap
        return bitmap

    @staticmethod
    def _alpha_blit(frame, bitmap_rgba, x: int, y: int) -> None:
        if bitmap_rgba is None or bitmap_rgba.size == 0:
            return
        frame_h, frame_w = frame.shape[:2]
        ph, pw = bitmap_rgba.shape[:2]
        src_x1 = max(0, -int(x))
        src_y1 = max(0, -int(y))
        dst_x1 = max(0, int(x))
        dst_y1 = max(0, int(y))
        dst_x2 = min(frame_w, int(x) + pw)
        dst_y2 = min(frame_h, int(y) + ph)
        if dst_x2 <= dst_x1 or dst_y2 <= dst_y1:
            return
        src_x2 = src_x1 + (dst_x2 - dst_x1)
        src_y2 = src_y1 + (dst_y2 - dst_y1)
        patch = bitmap_rgba[src_y1:src_y2, src_x1:src_x2]
        alpha = patch[:, :, 3]
        mask = alpha > 0
        if not np.any(mask):
            return
        roi = frame[dst_y1:dst_y2, dst_x1:dst_x2]
        patch_bgr = patch[:, :, :3][:, :, ::-1]
        if np.all(alpha[mask] == 255):
            roi[mask] = patch_bgr[mask]
            return
        src_pixels = patch_bgr[mask].astype(np.uint16)
        dst_pixels = roi[mask].astype(np.uint16)
        alpha_values = alpha[mask].astype(np.uint16)[:, None]
        roi[mask] = ((src_pixels * alpha_values + dst_pixels * (255 - alpha_values) + 127) // 255).astype(np.uint8)

    def _draw_text(
        self,
        frame,
        text: str,
        position: Tuple[int, int],
        *,
        font_size: int,
        color_bgr: Tuple[int, int, int],
    ) -> None:
        bitmap = self._get_text_bitmap(text, font_size, color_bgr)
        if bitmap is not None:
            _text_w, text_h = self._measure_text(text, font_size)
            self._alpha_blit(frame, bitmap, int(position[0]), int(position[1]) - text_h)
            return
        cv2.putText(
            frame,
            text,
            position,
            cv2.FONT_HERSHEY_SIMPLEX,
            max(0.38, float(font_size) / 28.0),
            (18, 18, 18) if self._text_outline_enabled else color_bgr,
            2 if self._text_outline_enabled else 1,
            cv2.LINE_AA,
        )
        if self._text_outline_enabled:
            cv2.putText(
                frame,
                text,
                position,
                cv2.FONT_HERSHEY_SIMPLEX,
                max(0.38, float(font_size) / 28.0),
                color_bgr,
                1,
                cv2.LINE_AA,
            )

    def _draw_text_in_rect(
        self,
        frame,
        text: str,
        rect: Tuple[int, int, int, int],
        *,
        font_size: int,
        color_bgr: Tuple[int, int, int],
        pad_x: int = 8,
        align: str = "left",
    ) -> None:
        x1, y1, x2, y2 = rect
        text_w, text_h = self._measure_text(text, font_size)
        if align == "center":
            text_x = int(round(x1 + ((x2 - x1) - text_w) / 2.0))
        else:
            text_x = x1 + int(pad_x)
        baseline_y = int(round(y1 + ((y2 - y1) + text_h) / 2.0))
        self._draw_text(frame, text, (text_x, baseline_y), font_size=font_size, color_bgr=color_bgr)

    def show_menu(
        self,
        selected_video_index: int,
        selected_grid_mode: str,
        artificial_horizon_enabled: bool,
        star_field_enabled: bool,
        adsb_overlay_enabled: bool,
        adsb_cue_overlay_enabled: bool,
        spotlight_enabled_articles: Sequence[str],
        active_tracking_source: str,
        anchor: Tuple[int, int],
    ) -> None:
        self._visible = True
        self._selected_video_index = int(selected_video_index)
        self._selected_grid_mode = str(selected_grid_mode)
        self._artificial_horizon_enabled = bool(artificial_horizon_enabled)
        self._star_field_enabled = bool(star_field_enabled)
        self._adsb_overlay_enabled = bool(adsb_overlay_enabled)
        self._adsb_cue_overlay_enabled = bool(adsb_cue_overlay_enabled)
        self._spotlight_enabled_articles = {str(label).upper() for label in spotlight_enabled_articles}
        self._active_tracking_source = str(active_tracking_source or "none").strip().lower()
        self._anchor = (max(0, int(anchor[0])), max(0, int(anchor[1])))
        self._active_root = self.ROOT_TRACING

    def hide(self) -> None:
        self._visible = False
        self._root_hitboxes = []
        self._submenu_hitboxes = []

    def menu_button_rect(self, frame_w: int = 0, frame_h: int = 0) -> Tuple[int, int, int, int]:
        if frame_w > 0 and frame_h > 0:
            self._last_frame_size = (int(frame_w), int(frame_h))
        else:
            frame_w, frame_h = self._last_frame_size
        size = int(self.MENU_BUTTON_SIZE)
        margin = int(self.MENU_MARGIN)
        if frame_w <= 0 or frame_h <= 0:
            return (margin, margin, margin + size, margin + size)
        x2 = max(margin + size, int(frame_w) - margin)
        y2 = max(margin + size, int(frame_h) - margin)
        return (x2 - size, y2 - size, x2, y2)

    def menu_anchor_for_frame(self, frame_w: int, frame_h: int) -> Tuple[int, int]:
        button_x1, button_y1, button_x2, _button_y2 = self.menu_button_rect(frame_w, frame_h)
        root_h = int(self.ROOT_ROW_HEIGHT * self.ROOT_ROW_COUNT)
        return (button_x2 - int(self.ROOT_WIDTH), button_y1 - root_h)

    def toggle_menu(
        self,
        selected_video_index: int,
        selected_grid_mode: str,
        artificial_horizon_enabled: bool,
        star_field_enabled: bool,
        adsb_overlay_enabled: bool,
        adsb_cue_overlay_enabled: bool,
        spotlight_enabled_articles: Sequence[str],
        active_tracking_source: str,
        anchor: Tuple[int, int],
    ) -> None:
        if self._visible:
            self.hide()
            return
        self.show_menu(
            selected_video_index,
            selected_grid_mode,
            artificial_horizon_enabled,
            star_field_enabled,
            adsb_overlay_enabled,
            adsb_cue_overlay_enabled,
            spotlight_enabled_articles,
            active_tracking_source,
            anchor,
        )

    def handle_mouse(
        self,
        event: int,
        x: int,
        y: int,
        video_sources: Sequence[VideoSource],
        selected_video_index: int,
        grid_modes: Sequence[str],
        selected_grid_mode: str,
        artificial_horizon_enabled: bool,
        star_field_enabled: bool,
        adsb_overlay_enabled: bool,
        adsb_cue_overlay_enabled: bool,
        spotlight_enabled_articles: Sequence[str],
        active_tracking_source: str,
        on_select_video: Callable[[int], None],
        on_select_grid: Callable[[str], None],
        on_toggle_artificial_horizon: Callable[[], None],
        on_toggle_star_field: Callable[[], None],
        on_toggle_adsb_overlay: Callable[[], None],
        on_toggle_adsb_cue_overlay: Callable[[], None],
        on_toggle_spotlight_article: Callable[[str], None],
        on_trace_slew_point_start: Callable[[Tuple[int, int]], None],
        on_trace_remote_start: Callable[[Tuple[int, int]], None],
        on_trace_local_start: Callable[[Tuple[int, int]], None],
        on_trace_drop: Callable[[], None],
        on_confirm_quit: Callable[[], None],
    ) -> bool:
        menu_button_rect = self.menu_button_rect()
        if event == cv2.EVENT_LBUTTONUP and self._point_in_rect(x, y, menu_button_rect):
            self.toggle_menu(
                selected_video_index,
                selected_grid_mode,
                artificial_horizon_enabled,
                star_field_enabled,
                adsb_overlay_enabled,
                adsb_cue_overlay_enabled,
                spotlight_enabled_articles,
                active_tracking_source,
                (menu_button_rect[2] - int(self.ROOT_WIDTH), menu_button_rect[1] - int(self.ROOT_ROW_HEIGHT * self.ROOT_ROW_COUNT)),
            )
            return True

        if not self._visible or event != cv2.EVENT_LBUTTONUP:
            return False

        for hitbox in self._root_hitboxes:
            if self._point_in_rect(x, y, hitbox.rect):
                self._active_root = hitbox.value
                return True

        for hitbox in self._submenu_hitboxes:
            if self._point_in_rect(x, y, hitbox.rect):
                if hitbox.kind == "video_item":
                    self.hide()
                    on_select_video(int(hitbox.value))
                elif hitbox.kind == "grid_item":
                    self.hide()
                    on_select_grid(hitbox.value)
                elif hitbox.kind == "overlay_toggle":
                    self.hide()
                    if hitbox.value == "artificial_horizon":
                        on_toggle_artificial_horizon()
                    elif hitbox.value == "star_field":
                        on_toggle_star_field()
                    elif hitbox.value == "adsb":
                        on_toggle_adsb_overlay()
                    elif hitbox.value == "adsb_cues":
                        on_toggle_adsb_cue_overlay()
                    else:
                        on_toggle_spotlight_article(hitbox.value)
                elif hitbox.kind == "trace_slew_point_start":
                    anchor = self._anchor
                    self.hide()
                    on_trace_slew_point_start(anchor)
                elif hitbox.kind == "trace_remote_start":
                    anchor = self._anchor
                    self.hide()
                    on_trace_remote_start(anchor)
                elif hitbox.kind == "trace_local_start":
                    anchor = self._anchor
                    self.hide()
                    on_trace_local_start(anchor)
                elif hitbox.kind == "trace_drop":
                    self.hide()
                    on_trace_drop()
                elif hitbox.kind == "quit_cancel":
                    self.hide()
                elif hitbox.kind == "quit_confirm":
                    self.hide()
                    on_confirm_quit()
                return True

        self.hide()
        return True

    def draw(self, frame, video_sources: Sequence[VideoSource], grid_modes: Sequence[str], show_button: bool = True) -> None:
        frame_h, frame_w = frame.shape[:2]
        self._last_frame_size = (frame_w, frame_h)
        if show_button:
            button_x1, button_y1, button_x2, button_y2 = self.menu_button_rect(frame_w, frame_h)
            cv2.rectangle(frame, (button_x1, button_y1), (button_x2, button_y2), self._panel_fill_bgr, -1)
            cv2.rectangle(frame, (button_x1, button_y1), (button_x2, button_y2), self._panel_border_bgr, 1)
            self._draw_text_in_rect(
                frame,
                "MENU",
                (button_x1, button_y1, button_x2, button_y2),
                font_size=13,
                color_bgr=self._text_bgr,
                align="center",
            )

        if not self._visible:
            return

        anchor_x, anchor_y = self._clamp_anchor(frame_w, frame_h)
        root_rect, submenu_rect, root_hitboxes, submenu_hitboxes = self._build_layout(
            anchor_x,
            anchor_y,
            frame_w,
            frame_h,
            video_sources,
            grid_modes,
        )
        self._root_hitboxes = root_hitboxes
        self._submenu_hitboxes = submenu_hitboxes

        root_x1, root_y1, root_x2, root_y2 = root_rect
        submenu_x1, submenu_y1, submenu_x2, submenu_y2 = submenu_rect

        cv2.rectangle(frame, (root_x1, root_y1), (root_x2, root_y2), self._panel_fill_bgr, -1)
        cv2.rectangle(frame, (submenu_x1, submenu_y1), (submenu_x2, submenu_y2), self._panel_fill_bgr, -1)

        cv2.rectangle(frame, (root_x1, root_y1), (root_x2, root_y2), self._panel_border_bgr, 1)
        cv2.rectangle(frame, (submenu_x1, submenu_y1), (submenu_x2, submenu_y2), self._panel_border_bgr, 1)

        for hitbox in root_hitboxes:
            x1, y1, x2, y2 = hitbox.rect
            if hitbox.value == self._active_root:
                cv2.rectangle(frame, (x1, y1), (x2, y2), self._active_fill_bgr, -1)
            label = self._root_label(hitbox.value)
            self._draw_text_in_rect(frame, label, hitbox.rect, font_size=14, color_bgr=self._text_bgr, pad_x=10)

        if self._active_root == self.ROOT_VIDEO_SOURCE:
            title = "Video Source"
        elif self._active_root == self.ROOT_GRID_SELECT:
            title = "Grid Select"
        elif self._active_root == self.ROOT_OVERLAYS:
            title = "Overlays"
        elif self._active_root == self.ROOT_TRACING:
            title = "Tracking"
        else:
            title = "Confirm Quit"
        self._draw_text_in_rect(
            frame,
            title,
            (submenu_x1, submenu_y1, submenu_x2, submenu_y1 + 30),
            font_size=15,
            color_bgr=self._text_secondary_bgr,
            pad_x=10,
        )

        for hitbox in submenu_hitboxes:
            x1, y1, x2, y2 = hitbox.rect
            is_selected = (
                hitbox.kind == "video_item" and int(hitbox.value) == self._selected_video_index
            ) or (
                hitbox.kind == "grid_item" and hitbox.value == self._selected_grid_mode
            ) or (
                hitbox.kind == "overlay_toggle" and hitbox.value == "artificial_horizon" and self._artificial_horizon_enabled
            ) or (
                hitbox.kind == "overlay_toggle" and hitbox.value == "star_field" and self._star_field_enabled
            ) or (
                hitbox.kind == "overlay_toggle" and hitbox.value == "adsb" and self._adsb_overlay_enabled
            ) or (
                hitbox.kind == "overlay_toggle" and hitbox.value == "adsb_cues" and self._adsb_cue_overlay_enabled
            ) or (
                hitbox.kind == "overlay_toggle" and hitbox.value in self._spotlight_enabled_articles
            ) or (
                hitbox.kind == "trace_slew_point_start" and self._active_tracking_source == "slew_point"
            ) or (
                hitbox.kind == "trace_remote_start" and self._active_tracking_source == "remote"
            ) or (
                hitbox.kind == "trace_local_start" and self._active_tracking_source == "local"
            )
            if is_selected:
                cv2.rectangle(frame, (x1, y1), (x2, y2), self._active_fill_bgr, -1)

            label = hitbox.value
            if hitbox.kind == "video_item":
                label = video_sources[int(hitbox.value)].label
            elif hitbox.kind == "overlay_toggle":
                if hitbox.value == "artificial_horizon":
                    label = "Artificial Horizon: ON" if self._artificial_horizon_enabled else "Artificial Horizon: OFF"
                elif hitbox.value == "star_field":
                    label = "Star Field: ON" if self._star_field_enabled else "Star Field: OFF"
                elif hitbox.value == "adsb":
                    label = "ADSB Overlay: ON" if self._adsb_overlay_enabled else "ADSB Overlay: OFF"
                elif hitbox.value == "adsb_cues":
                    label = "ADSB Boxes: ON" if self._adsb_cue_overlay_enabled else "ADSB Boxes: OFF"
                else:
                    article_name = str(hitbox.value).upper()
                    state = "ON" if article_name in self._spotlight_enabled_articles else "OFF"
                    label = f"Article {article_name}: {state}"
            elif hitbox.kind == "trace_slew_point_start":
                label = "Slew to Point"
            elif hitbox.kind == "trace_remote_start":
                label = "Track Remote"
            elif hitbox.kind == "trace_local_start":
                label = "Track Local"
            elif hitbox.kind == "trace_drop":
                label = "Drop Active Track"
            elif hitbox.kind == "quit_confirm":
                label = "Quit Application"
            elif hitbox.kind == "quit_cancel":
                label = "Cancel"
            self._draw_text_in_rect(frame, label, hitbox.rect, font_size=13, color_bgr=self._text_bgr, pad_x=8)

    def _build_layout(
        self,
        anchor_x: int,
        anchor_y: int,
        frame_w: int,
        frame_h: int,
        video_sources: Sequence[VideoSource],
        grid_modes: Sequence[str],
    ) -> Tuple[Tuple[int, int, int, int], Tuple[int, int, int, int], List[_MenuHitBox], List[_MenuHitBox]]:
        root_w = int(self.ROOT_WIDTH)
        root_row_h = int(self.ROOT_ROW_HEIGHT)
        submenu_w = min(520, max(260, frame_w // 3))
        title_h = 30
        header_h = 24
        row_h = 32

        root_h = root_row_h * int(self.ROOT_ROW_COUNT)
        root_rect = (anchor_x, anchor_y, min(frame_w - 10, anchor_x + root_w), min(frame_h - 10, anchor_y + root_h))

        if self._active_root == self.ROOT_VIDEO_SOURCE:
            configured_count = sum(1 for source in video_sources if source.origin == "configured")
            local_count = sum(1 for source in video_sources if source.origin == "local")
            submenu_rows = configured_count + local_count
            submenu_h = title_h + submenu_rows * row_h
            if configured_count and local_count:
                submenu_h += header_h * 2
            elif configured_count or local_count:
                submenu_h += header_h
        elif self._active_root == self.ROOT_GRID_SELECT:
            submenu_h = title_h + len(grid_modes) * row_h
        elif self._active_root == self.ROOT_OVERLAYS:
            submenu_h = title_h + (row_h * 8)
        elif self._active_root == self.ROOT_TRACING:
            submenu_h = title_h + 4 * row_h
        else:
            submenu_h = title_h + 2 * row_h

        root_right = min(frame_w - 10, anchor_x + root_w)
        button_x1, button_y1, _button_x2, _button_y2 = self.menu_button_rect(frame_w, frame_h)
        if root_right + 8 + submenu_w <= frame_w - 10:
            submenu_x = root_right + 8
        else:
            submenu_x = max(10, anchor_x - submenu_w - 8)
        submenu_y = min(max(10, button_y1 - submenu_h), frame_h - submenu_h - 10)
        submenu_rect = (submenu_x, submenu_y, submenu_x + submenu_w, submenu_y + submenu_h)

        root_hitboxes = [
            _MenuHitBox("root", root_value, (anchor_x, anchor_y + (index * root_row_h), root_rect[2], anchor_y + ((index + 1) * root_row_h)))
            for index, root_value in enumerate(self._root_order())
        ]

        submenu_hitboxes: List[_MenuHitBox] = []
        current_y = submenu_y + title_h
        if self._active_root == self.ROOT_VIDEO_SOURCE:
            indexed_sources = list(enumerate(video_sources))
            for origin in ("configured", "local"):
                section_sources = [(idx, src) for idx, src in indexed_sources if src.origin == origin]
                if not section_sources:
                    continue
                current_y += header_h
                for source_index, _source in section_sources:
                    submenu_hitboxes.append(
                        _MenuHitBox("video_item", str(source_index), (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
                    )
                    current_y += row_h
        elif self._active_root == self.ROOT_GRID_SELECT:
            for mode_name in grid_modes:
                submenu_hitboxes.append(
                    _MenuHitBox("grid_item", str(mode_name), (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
                )
                current_y += row_h
        elif self._active_root == self.ROOT_OVERLAYS:
            submenu_hitboxes.append(
                _MenuHitBox("overlay_toggle", "artificial_horizon", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("overlay_toggle", "star_field", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("overlay_toggle", "adsb", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("overlay_toggle", "adsb_cues", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            for article_name in ("M1", "M2", "M3", "M4"):
                submenu_hitboxes.append(
                    _MenuHitBox("overlay_toggle", article_name, (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
                )
                current_y += row_h
        elif self._active_root == self.ROOT_TRACING:
            submenu_hitboxes.append(
                _MenuHitBox("trace_slew_point_start", "slew_point", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("trace_remote_start", "remote", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("trace_local_start", "local", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("trace_drop", "drop", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
        else:
            submenu_hitboxes.append(
                _MenuHitBox("quit_cancel", "cancel", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )
            current_y += row_h
            submenu_hitboxes.append(
                _MenuHitBox("quit_confirm", "quit", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
            )

        return root_rect, submenu_rect, root_hitboxes, submenu_hitboxes

    def _clamp_anchor(self, frame_w: int, frame_h: int) -> Tuple[int, int]:
        root_w = int(self.ROOT_WIDTH)
        root_h = int(self.ROOT_ROW_HEIGHT * self.ROOT_ROW_COUNT)
        x = min(max(10, self._anchor[0]), max(10, frame_w - root_w - 10))
        y = min(max(10, self._anchor[1]), max(10, frame_h - root_h - 10))
        self._anchor = (x, y)
        return self._anchor

    @staticmethod
    def _point_in_rect(x: int, y: int, rect: Tuple[int, int, int, int]) -> bool:
        x1, y1, x2, y2 = rect
        return x1 <= x <= x2 and y1 <= y <= y2
