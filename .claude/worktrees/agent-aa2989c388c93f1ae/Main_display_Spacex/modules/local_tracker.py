from __future__ import annotations

import time
import threading
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2


def _monotonic_now_us() -> int:
    return time.monotonic_ns() // 1000


def _create_csrt_tracker():
    if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
        return cv2.legacy.TrackerCSRT_create()
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()
    raise RuntimeError(
        "CSRT tracker is not available in this OpenCV build. Install an OpenCV contrib build."
    )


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


@dataclass
class LocalTrackerHistoryPoint:
    timestamp_ms: float
    x: float
    y: float


@dataclass
class LocalTrackerState:
    active: bool = False
    algorithm: str = "csrt"
    camera_key: str = "unknown"
    track_cam_id: int = 0
    raw_bbox: Tuple[int, int, int, int] = (0, 0, 0, 0)
    bbox: Tuple[int, int, int, int] = (0, 0, 0, 0)
    failed_frames: int = 0
    started_ms: float = 0.0
    updated_ms: float = 0.0
    owl_timestamp_us: int = 0
    camera_timestamp_us: int = 0
    history: List[LocalTrackerHistoryPoint] = field(default_factory=list)
    stop_reason: str = ""
    processing_scale: float = 1.0
    frame_counter: int = 0


def _clamp_scale(value: float) -> float:
    try:
        scale = float(value)
    except Exception:
        return 1.0
    return max(0.2, min(1.0, scale))


def _resize_frame(frame, scale: float):
    scale = _clamp_scale(scale)
    if abs(scale - 1.0) < 1e-6:
        return frame
    frame_h, frame_w = frame.shape[:2]
    target_w = max(1, int(round(frame_w * scale)))
    target_h = max(1, int(round(frame_h * scale)))
    if target_w == frame_w and target_h == frame_h:
        return frame
    return cv2.resize(frame, (target_w, target_h), interpolation=cv2.INTER_AREA)


def _scale_bbox_to_processing_space(bbox: Tuple[int, int, int, int], scale: float) -> Tuple[int, int, int, int]:
    x, y, w, h = bbox
    scale = _clamp_scale(scale)
    return (
        int(round(x * scale)),
        int(round(y * scale)),
        max(1, int(round(w * scale))),
        max(1, int(round(h * scale))),
    )


def _scale_bbox_to_source_space(bbox: Tuple[float, float, float, float], scale: float, frame_shape) -> Tuple[int, int, int, int]:
    x, y, w, h = bbox
    scale = _clamp_scale(scale)
    inv_scale = 1.0 / max(1e-6, scale)
    src_x = int(round(float(x) * inv_scale))
    src_y = int(round(float(y) * inv_scale))
    src_w = max(1, int(round(float(w) * inv_scale)))
    src_h = max(1, int(round(float(h) * inv_scale)))
    frame_h, frame_w = frame_shape[:2]
    src_x = min(max(0, src_x), max(0, frame_w - 1))
    src_y = min(max(0, src_y), max(0, frame_h - 1))
    src_w = min(src_w, max(1, frame_w - src_x))
    src_h = min(src_h, max(1, frame_h - src_y))
    return src_x, src_y, src_w, src_h


def _bbox_center(bbox: Tuple[int, int, int, int]) -> Tuple[float, float]:
    x, y, w, h = bbox
    return float(x) + (float(w) / 2.0), float(y) + (float(h) / 2.0)


def _bbox_jump_distance_px(lhs: Tuple[int, int, int, int], rhs: Tuple[int, int, int, int]) -> float:
    lhs_x, lhs_y = _bbox_center(lhs)
    rhs_x, rhs_y = _bbox_center(rhs)
    return ((lhs_x - rhs_x) ** 2 + (lhs_y - rhs_y) ** 2) ** 0.5


class LocalTrackerController:
    def __init__(self, settings: LocalTrackerSettings):
        self._settings = settings
        self._tracker = None
        self._last_measurement_ms = 0.0
        self._state = LocalTrackerState(active=False, algorithm=str(settings.algorithm or "csrt").strip().lower())

    @property
    def state(self) -> LocalTrackerState:
        return self._state

    def is_active(self) -> bool:
        return bool(self._state.active and self._tracker is not None)

    def _append_history(
        self,
        *,
        now_ms: float,
        bbox: Tuple[int, int, int, int],
        owl_timestamp_us: Optional[int] = None,
        camera_timestamp_us: Optional[int] = None,
    ) -> None:
        x, y, w, h = bbox
        self._state.updated_ms = now_ms
        self._state.owl_timestamp_us = int(_monotonic_now_us() if owl_timestamp_us is None else owl_timestamp_us)
        if camera_timestamp_us is not None:
            self._state.camera_timestamp_us = int(camera_timestamp_us)
        self._state.history.append(
            LocalTrackerHistoryPoint(
                timestamp_ms=now_ms,
                x=float(x + (w / 2.0)),
                y=float(y + (h / 2.0)),
            )
        )
        cutoff_ms = now_ms - max(0.0, float(self._settings.trail_persistence_sec)) * 1000.0
        self._state.history = [point for point in self._state.history if float(point.timestamp_ms) >= cutoff_ms]
        max_points = max(8, int(getattr(self._settings, "trail_max_points", 64)))
        if len(self._state.history) > max_points:
            self._state.history = self._state.history[-max_points:]

    def _jump_limit_px(self, bbox: Tuple[int, int, int, int]) -> float:
        _x, _y, w, h = bbox
        diagonal_px = ((float(w) ** 2) + (float(h) ** 2)) ** 0.5
        jump_reject_min_px = max(0.0, float(getattr(self._settings, "jump_reject_min_px", 60.0)))
        jump_reject_factor = max(0.0, float(getattr(self._settings, "jump_reject_factor", 2.5)))
        return max(jump_reject_min_px, diagonal_px * jump_reject_factor)

    def start(
        self,
        frame,
        bbox: Tuple[int, int, int, int],
        *,
        camera_key: str,
        track_cam_id: int,
        now_ms: Optional[float] = None,
        owl_timestamp_us: Optional[int] = None,
        camera_timestamp_us: Optional[int] = None,
    ) -> Tuple[bool, str]:
        if not bool(self._settings.enabled):
            return False, "Local tracker disabled"

        algorithm = str(self._settings.algorithm or "csrt").strip().lower()
        if algorithm != "csrt":
            return False, f"Unsupported local tracker algorithm: {algorithm}"

        x, y, w, h = [int(v) for v in bbox]
        if w <= 0 or h <= 0:
            return False, "Invalid selection"

        frame_h, frame_w = frame.shape[:2]
        x = min(max(0, x), max(0, frame_w - 1))
        y = min(max(0, y), max(0, frame_h - 1))
        w = min(w, max(1, frame_w - x))
        h = min(h, max(1, frame_h - y))
        bbox = (x, y, w, h)

        try:
            tracker = _create_csrt_tracker()
            processing_scale = _clamp_scale(getattr(self._settings, "processing_scale", 1.0))
            tracking_frame = _resize_frame(frame, processing_scale)
            tracking_bbox = _scale_bbox_to_processing_space(bbox, processing_scale)
            ok = bool(tracker.init(tracking_frame, tracking_bbox))
        except Exception as exc:
            self.stop(reason=str(exc))
            return False, f"Local tracker init error: {exc}"

        if not ok:
            self.stop(reason="Tracker init failed")
            return False, "Local tracker init failed"

        started_ms = float(now_ms if now_ms is not None else time.time() * 1000.0)
        source_timestamp_us = int(_monotonic_now_us() if owl_timestamp_us is None else owl_timestamp_us)
        center_x = float(x + (w / 2.0))
        center_y = float(y + (h / 2.0))
        self._last_measurement_ms = started_ms
        self._tracker = tracker
        self._state = LocalTrackerState(
            active=True,
            algorithm=algorithm,
            camera_key=str(camera_key or "unknown"),
            track_cam_id=int(track_cam_id),
            raw_bbox=bbox,
            bbox=bbox,
            failed_frames=0,
            started_ms=started_ms,
            updated_ms=started_ms,
            owl_timestamp_us=source_timestamp_us,
            camera_timestamp_us=int(source_timestamp_us if camera_timestamp_us is None else camera_timestamp_us),
            history=[LocalTrackerHistoryPoint(timestamp_ms=started_ms, x=center_x, y=center_y)],
            stop_reason="",
            processing_scale=processing_scale,
            frame_counter=0,
        )
        return True, "Local tracker started"

    def stop(self, *, reason: str = "") -> None:
        self._tracker = None
        self._last_measurement_ms = 0.0
        self._state.active = False
        self._state.failed_frames = 0
        self._state.stop_reason = str(reason or "")

    def update(
        self,
        frame,
        *,
        now_ms: Optional[float] = None,
        owl_timestamp_us: Optional[int] = None,
        camera_timestamp_us: Optional[int] = None,
    ) -> Tuple[bool, str]:
        if not self.is_active():
            return False, "inactive"

        now_ms = float(now_ms if now_ms is not None else time.time() * 1000.0)
        self._state.frame_counter += 1
        update_interval_frames = max(1, int(getattr(self._settings, "update_interval_frames", 1)))
        source_timestamp_us = int(_monotonic_now_us() if owl_timestamp_us is None else owl_timestamp_us)
        if update_interval_frames > 1 and (self._state.frame_counter % update_interval_frames) != 0:
            self._append_history(
                now_ms=now_ms,
                bbox=self._state.bbox,
                owl_timestamp_us=source_timestamp_us,
                camera_timestamp_us=camera_timestamp_us,
            )
            return True, "skipped"

        try:
            processing_scale = _clamp_scale(self._state.processing_scale)
            tracking_frame = _resize_frame(frame, processing_scale)
            ok, bbox = self._tracker.update(tracking_frame)
        except Exception as exc:
            self._state.failed_frames += 1
            if self._state.failed_frames > int(self._settings.max_failed_frames):
                self.stop(reason=f"Local tracker failed: {exc}")
            return False, str(exc)

        if not ok:
            self._state.failed_frames += 1
            if self._state.failed_frames > int(self._settings.max_failed_frames):
                self.stop(reason="Local tracker lost target")
            return False, "update_failed"

        x, y, w, h = _scale_bbox_to_source_space(bbox, processing_scale, frame.shape)
        candidate_bbox = (x, y, w, h)
        jump_distance_px = _bbox_jump_distance_px(self._state.raw_bbox, candidate_bbox)
        if jump_distance_px > self._jump_limit_px(self._state.raw_bbox):
            self._state.failed_frames += 1
            if self._state.failed_frames > int(self._settings.max_failed_frames):
                self.stop(reason="Local tracker jumped")
                return False, "jump_rejected_lost"
            self._append_history(
                now_ms=now_ms,
                bbox=self._state.bbox,
                owl_timestamp_us=source_timestamp_us,
                camera_timestamp_us=camera_timestamp_us,
            )
            return False, "jump_rejected"

        self._last_measurement_ms = now_ms
        self._state.raw_bbox = candidate_bbox
        self._state.bbox = self._state.raw_bbox
        self._state.failed_frames = 0
        self._append_history(
            now_ms=now_ms,
            bbox=self._state.bbox,
            owl_timestamp_us=source_timestamp_us,
            camera_timestamp_us=camera_timestamp_us,
        )
        return True, "ok"

    def get_bbox(self) -> Optional[Tuple[int, int, int, int]]:
        if not self.is_active():
            return None
        x, y, w, h = self._state.bbox
        if w <= 0 or h <= 0:
            return None
        return int(x), int(y), int(w), int(h)

    def get_history_points(self) -> List[Tuple[float, float]]:
        return [(float(point.x), float(point.y)) for point in self._state.history]


def _clone_history(points: List[LocalTrackerHistoryPoint]) -> List[LocalTrackerHistoryPoint]:
    return [
        LocalTrackerHistoryPoint(
            timestamp_ms=float(point.timestamp_ms),
            x=float(point.x),
            y=float(point.y),
        )
        for point in points
    ]


def _clone_state(state: LocalTrackerState) -> LocalTrackerState:
    return LocalTrackerState(
        active=bool(state.active),
        algorithm=str(state.algorithm),
        camera_key=str(state.camera_key),
        track_cam_id=int(state.track_cam_id),
        raw_bbox=tuple(int(v) for v in state.raw_bbox),
        bbox=tuple(int(v) for v in state.bbox),
        failed_frames=int(state.failed_frames),
        started_ms=float(state.started_ms),
        updated_ms=float(state.updated_ms),
        owl_timestamp_us=int(state.owl_timestamp_us),
        camera_timestamp_us=int(state.camera_timestamp_us),
        history=_clone_history(list(state.history)),
        stop_reason=str(state.stop_reason),
        processing_scale=float(state.processing_scale),
        frame_counter=int(state.frame_counter),
    )


class AsyncLocalTrackerController:
    def __init__(self, settings: LocalTrackerSettings):
        self._controller = LocalTrackerController(settings)
        self._lock = threading.Lock()
        self._pending_lock = threading.Lock()
        self._pending_frame = None
        self._pending_frame_shape = None
        self._pending_now_ms = 0.0
        self._pending_owl_timestamp_us = 0
        self._pending_camera_timestamp_us = 0
        self._pending_seq = 0
        self._processing_seq = 0
        self._stop_event = threading.Event()
        self._pending_event = threading.Event()
        self._thread = threading.Thread(target=self._worker_loop, daemon=True)
        self._thread.start()

    @property
    def state(self) -> LocalTrackerState:
        with self._lock:
            return _clone_state(self._controller.state)

    def is_active(self) -> bool:
        with self._lock:
            return self._controller.is_active()

    def start(
        self,
        frame,
        bbox: Tuple[int, int, int, int],
        *,
        camera_key: str,
        track_cam_id: int,
        now_ms: Optional[float] = None,
        camera_timestamp_us: Optional[int] = None,
    ) -> Tuple[bool, str]:
        with self._pending_lock:
            self._pending_frame = None
            self._pending_frame_shape = None
            self._pending_now_ms = 0.0
            self._pending_owl_timestamp_us = 0
            self._pending_camera_timestamp_us = 0
            self._pending_seq = 0
            self._processing_seq = 0
            self._pending_event.clear()
        with self._lock:
            return self._controller.start(
                frame,
                bbox,
                camera_key=camera_key,
                track_cam_id=track_cam_id,
                now_ms=now_ms,
                owl_timestamp_us=_monotonic_now_us(),
                camera_timestamp_us=camera_timestamp_us,
            )

    def stop(self, *, reason: str = "") -> None:
        with self._pending_lock:
            self._pending_frame = None
            self._pending_frame_shape = None
            self._pending_now_ms = 0.0
            self._pending_owl_timestamp_us = 0
            self._pending_camera_timestamp_us = 0
            self._pending_seq = 0
            self._processing_seq = 0
            self._pending_event.clear()
        with self._lock:
            self._controller.stop(reason=reason)

    def submit_frame(
        self,
        frame,
        *,
        now_ms: Optional[float] = None,
        owl_timestamp_us: Optional[int] = None,
        camera_timestamp_us: Optional[int] = None,
    ) -> None:
        with self._lock:
            if not self._controller.is_active():
                return
            processing_scale = _clamp_scale(self._controller.state.processing_scale)
        source_frame_shape = tuple(int(v) for v in frame.shape[:2])
        tracking_frame = _resize_frame(frame, processing_scale)
        copied_frame = tracking_frame.copy()
        submit_ms = float(now_ms if now_ms is not None else time.time() * 1000.0)
        source_timestamp_us = int(_monotonic_now_us() if owl_timestamp_us is None else owl_timestamp_us)
        with self._pending_lock:
            self._pending_frame = copied_frame
            self._pending_frame_shape = source_frame_shape
            self._pending_now_ms = submit_ms
            self._pending_owl_timestamp_us = source_timestamp_us
            self._pending_camera_timestamp_us = int(camera_timestamp_us or 0)
            self._pending_seq += 1
            self._pending_event.set()

    def get_bbox(self) -> Optional[Tuple[int, int, int, int]]:
        with self._lock:
            return self._controller.get_bbox()

    def get_history_points(self) -> List[Tuple[float, float]]:
        with self._lock:
            return list(self._controller.get_history_points())

    def shutdown(self) -> None:
        self._stop_event.set()
        self._pending_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        with self._lock:
            self._controller.stop(reason=self._controller.state.stop_reason)

    def _take_pending(self):
        with self._pending_lock:
            if self._pending_frame is None or self._pending_seq == self._processing_seq:
                self._pending_event.clear()
                return None, None, 0.0, 0, 0, 0
            frame = self._pending_frame
            frame_shape = self._pending_frame_shape
            now_ms = self._pending_now_ms
            seq = self._pending_seq
            self._processing_seq = seq
            self._pending_frame = None
            self._pending_frame_shape = None
            self._pending_now_ms = 0.0
            self._pending_event.clear()
            owl_timestamp_us = self._pending_owl_timestamp_us
            self._pending_owl_timestamp_us = 0
            camera_timestamp_us = self._pending_camera_timestamp_us
            self._pending_camera_timestamp_us = 0
            return frame, frame_shape, now_ms, owl_timestamp_us, camera_timestamp_us, seq

    def _update_preprocessed(
        self,
        frame,
        frame_shape,
        *,
        now_ms: float,
        owl_timestamp_us: int,
        camera_timestamp_us: int,
    ) -> None:
        if not self._controller.is_active():
            return

        controller = self._controller
        controller._state.frame_counter += 1
        update_interval_frames = max(1, int(getattr(controller._settings, "update_interval_frames", 1)))
        if update_interval_frames > 1 and (controller._state.frame_counter % update_interval_frames) != 0:
            controller._append_history(
                now_ms=now_ms,
                bbox=controller._state.bbox,
                owl_timestamp_us=owl_timestamp_us,
                camera_timestamp_us=camera_timestamp_us,
            )
            return

        try:
            ok, bbox = controller._tracker.update(frame)
        except Exception as exc:
            controller._state.failed_frames += 1
            if controller._state.failed_frames > int(controller._settings.max_failed_frames):
                controller.stop(reason=f"Local tracker failed: {exc}")
            return

        if not ok:
            controller._state.failed_frames += 1
            if controller._state.failed_frames > int(controller._settings.max_failed_frames):
                controller.stop(reason="Local tracker lost target")
            return

        x, y, w, h = _scale_bbox_to_source_space(bbox, controller._state.processing_scale, frame_shape)
        candidate_bbox = (x, y, w, h)
        jump_distance_px = _bbox_jump_distance_px(controller._state.raw_bbox, candidate_bbox)
        if jump_distance_px > controller._jump_limit_px(controller._state.raw_bbox):
            controller._state.failed_frames += 1
            if controller._state.failed_frames > int(controller._settings.max_failed_frames):
                controller.stop(reason="Local tracker jumped")
                return
            controller._append_history(
                now_ms=now_ms,
                bbox=controller._state.bbox,
                owl_timestamp_us=owl_timestamp_us,
                camera_timestamp_us=camera_timestamp_us,
            )
            return

        controller._last_measurement_ms = now_ms
        controller._state.raw_bbox = candidate_bbox
        controller._state.bbox = controller._state.raw_bbox
        controller._state.failed_frames = 0
        controller._append_history(
            now_ms=now_ms,
            bbox=controller._state.bbox,
            owl_timestamp_us=owl_timestamp_us,
            camera_timestamp_us=camera_timestamp_us,
        )

    def _worker_loop(self) -> None:
        while not self._stop_event.is_set():
            self._pending_event.wait(timeout=0.05)
            if self._stop_event.is_set():
                break
            while not self._stop_event.is_set():
                frame, frame_shape, now_ms, owl_timestamp_us, camera_timestamp_us, _seq = self._take_pending()
                if frame is None:
                    break
                with self._lock:
                    if not self._controller.is_active():
                        continue
                    if frame_shape is None:
                        continue
                    self._update_preprocessed(
                        frame,
                        frame_shape,
                        now_ms=now_ms,
                        owl_timestamp_us=owl_timestamp_us,
                        camera_timestamp_us=camera_timestamp_us,
                    )
