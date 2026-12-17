from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Sequence, Tuple

import cv2

from modules.video_sources import VideoSource


@dataclass(frozen=True)
class _MenuHitBox:
    kind: str
    value: str
    rect: Tuple[int, int, int, int]


class ContextMenuManager:
    ROOT_VIDEO_SOURCE = "video_source"
    ROOT_GRID_SELECT = "grid_select"
    ROOT_TRACING = "tracing"
    ROOT_QUIT = "quit"
    MENU_BUTTON_SIZE = 44

    def __init__(self):
        self._visible = False
        self._anchor = (40, 40)
        self._active_root = self.ROOT_VIDEO_SOURCE
        self._selected_video_index = -1
        self._selected_grid_mode = ""
        self._root_hitboxes: List[_MenuHitBox] = []
        self._submenu_hitboxes: List[_MenuHitBox] = []

    def show_menu(
        self,
        selected_video_index: int,
        selected_grid_mode: str,
        anchor: Tuple[int, int],
    ) -> None:
        self._visible = True
        self._selected_video_index = int(selected_video_index)
        self._selected_grid_mode = str(selected_grid_mode)
        self._anchor = (max(0, int(anchor[0])), max(0, int(anchor[1])))
        self._active_root = self.ROOT_VIDEO_SOURCE

    def hide(self) -> None:
        self._visible = False
        self._root_hitboxes = []
        self._submenu_hitboxes = []

    def menu_button_rect(self) -> Tuple[int, int, int, int]:
        size = int(self.MENU_BUTTON_SIZE)
        return (10, 10, 10 + size, 10 + size)

    def toggle_menu(
        self,
        selected_video_index: int,
        selected_grid_mode: str,
        anchor: Tuple[int, int],
    ) -> None:
        if self._visible:
            self.hide()
            return
        self.show_menu(selected_video_index, selected_grid_mode, anchor)

    def handle_mouse(
        self,
        event: int,
        x: int,
        y: int,
        video_sources: Sequence[VideoSource],
        selected_video_index: int,
        grid_modes: Sequence[str],
        selected_grid_mode: str,
        on_select_video: Callable[[int], None],
        on_select_grid: Callable[[str], None],
        on_trace_start: Callable[[Tuple[int, int]], None],
        on_trace_drop: Callable[[], None],
        on_confirm_quit: Callable[[], None],
    ) -> bool:
        menu_button_rect = self.menu_button_rect()
        if event == cv2.EVENT_LBUTTONUP and self._point_in_rect(x, y, menu_button_rect):
            self.toggle_menu(selected_video_index, selected_grid_mode, (menu_button_rect[0], menu_button_rect[3] + 8))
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
                elif hitbox.kind == "trace_start":
                    anchor = self._anchor
                    self.hide()
                    on_trace_start(anchor)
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
        if show_button:
            button_x1, button_y1, button_x2, button_y2 = self.menu_button_rect()
            overlay = frame.copy()
            cv2.rectangle(overlay, (button_x1, button_y1), (button_x2, button_y2), (18, 18, 18), -1)
            cv2.addWeighted(overlay, 0.82, frame, 0.18, 0, frame)
            cv2.rectangle(frame, (button_x1, button_y1), (button_x2, button_y2), (180, 180, 180), 1)
            cv2.putText(frame, "MENU", (button_x1 + 4, button_y1 + 27), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 255, 255), 1, cv2.LINE_AA)

        if not self._visible:
            return

        frame_h, frame_w = frame.shape[:2]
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

        overlay = frame.copy()
        cv2.rectangle(overlay, (root_x1, root_y1), (root_x2, root_y2), (18, 18, 18), -1)
        cv2.rectangle(overlay, (submenu_x1, submenu_y1), (submenu_x2, submenu_y2), (18, 18, 18), -1)
        cv2.addWeighted(overlay, 0.88, frame, 0.12, 0, frame)

        cv2.rectangle(frame, (root_x1, root_y1), (root_x2, root_y2), (180, 180, 180), 1)
        cv2.rectangle(frame, (submenu_x1, submenu_y1), (submenu_x2, submenu_y2), (180, 180, 180), 1)

        for hitbox in root_hitboxes:
            x1, y1, x2, y2 = hitbox.rect
            if hitbox.value == self._active_root:
                cv2.rectangle(frame, (x1, y1), (x2, y2), (40, 90, 160), -1)
            if hitbox.value == self.ROOT_VIDEO_SOURCE:
                label = "Video Source"
            elif hitbox.value == self.ROOT_GRID_SELECT:
                label = "Grid Select"
            elif hitbox.value == self.ROOT_TRACING:
                label = "Tracking"
            else:
                label = "Quit"
            cv2.putText(frame, label, (x1 + 10, y1 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA)

        if self._active_root == self.ROOT_VIDEO_SOURCE:
            title = "Video Source"
        elif self._active_root == self.ROOT_GRID_SELECT:
            title = "Grid Select"
        elif self._active_root == self.ROOT_TRACING:
            title = "Tracking"
        else:
            title = "Confirm Quit"
        cv2.putText(frame, title, (submenu_x1 + 10, submenu_y1 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA)

        for hitbox in submenu_hitboxes:
            x1, y1, x2, y2 = hitbox.rect
            is_selected = (
                hitbox.kind == "video_item" and int(hitbox.value) == self._selected_video_index
            ) or (
                hitbox.kind == "grid_item" and hitbox.value == self._selected_grid_mode
            )
            if is_selected:
                cv2.rectangle(frame, (x1, y1), (x2, y2), (40, 90, 160), -1)

            label = hitbox.value
            if hitbox.kind == "video_item":
                label = video_sources[int(hitbox.value)].label
            elif hitbox.kind == "trace_start":
                label = "Initiate Manual Track"
            elif hitbox.kind == "trace_drop":
                label = "Drop Manual Track"
            elif hitbox.kind == "quit_confirm":
                label = "Quit Application"
            elif hitbox.kind == "quit_cancel":
                label = "Cancel"
            cv2.putText(frame, label, (x1 + 8, y1 + 21), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)

    def _build_layout(
        self,
        anchor_x: int,
        anchor_y: int,
        frame_w: int,
        frame_h: int,
        video_sources: Sequence[VideoSource],
        grid_modes: Sequence[str],
    ) -> Tuple[Tuple[int, int, int, int], Tuple[int, int, int, int], List[_MenuHitBox], List[_MenuHitBox]]:
        root_w = 180
        root_row_h = 36
        submenu_w = min(520, max(260, frame_w // 3))
        title_h = 30
        header_h = 24
        row_h = 32

        root_h = root_row_h * 4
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
        elif self._active_root == self.ROOT_TRACING:
            submenu_h = title_h + 2 * row_h
        else:
            submenu_h = title_h + 2 * row_h

        submenu_x = min(frame_w - submenu_w - 10, anchor_x + root_w + 8)
        submenu_y = min(frame_h - submenu_h - 10, anchor_y)
        submenu_rect = (submenu_x, submenu_y, submenu_x + submenu_w, submenu_y + submenu_h)

        root_hitboxes = [
            _MenuHitBox("root", self.ROOT_VIDEO_SOURCE, (anchor_x, anchor_y, root_rect[2], anchor_y + root_row_h)),
            _MenuHitBox("root", self.ROOT_GRID_SELECT, (anchor_x, anchor_y + root_row_h, root_rect[2], anchor_y + (2 * root_row_h))),
            _MenuHitBox("root", self.ROOT_TRACING, (anchor_x, anchor_y + (2 * root_row_h), root_rect[2], anchor_y + (3 * root_row_h))),
            _MenuHitBox("root", self.ROOT_QUIT, (anchor_x, anchor_y + (3 * root_row_h), root_rect[2], anchor_y + root_h)),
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
        elif self._active_root == self.ROOT_TRACING:
            submenu_hitboxes.append(
                _MenuHitBox("trace_start", "start", (submenu_x + 6, current_y, submenu_x + submenu_w - 6, current_y + row_h))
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
        x = min(max(10, self._anchor[0]), max(10, frame_w - 250))
        y = min(max(10, self._anchor[1]), max(10, frame_h - 120))
        self._anchor = (x, y)
        return self._anchor

    @staticmethod
    def _point_in_rect(x: int, y: int, rect: Tuple[int, int, int, int]) -> bool:
        x1, y1, x2, y2 = rect
        return x1 <= x <= x2 and y1 <= y <= y2
