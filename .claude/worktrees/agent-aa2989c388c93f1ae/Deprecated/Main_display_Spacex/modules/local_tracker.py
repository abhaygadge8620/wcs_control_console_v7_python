from __future__ import annotations

import time
import threading
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2

from modules.multicast_telemetry import TrackerTelemetrySnapshot
from modules.tracker_motion_estimator import TrackerMotionEstimator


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


class LocalTrackerController:
    def __init__(self, settings: LocalTrackerSettings):
        self._settings = settings
        self._tracker = None
        self._motion_estimator = TrackerMotionEstimator()
        self._last_measurement_ms = 0.0
        self._state = LocalTrackerState(active=False, algorithm=str(settings.algorithm or "csrt").strip().lower())

    @property
    def state(self) -> LocalTrackerState:
        return self._state

    def is_active(self) -> bool:
        return bool(self._state.active and self._tracker is not None)

    @staticmethod
    def _bbox_to_tracker_snapshot(
        bbox: Tuple[int, int, int, int],
        *,
        track_cam_id: int,
        updated_ms: float,
    ) -> TrackerTelemetrySnapshot:
        x, y, w, h = [int(v) for v in bbox]
        center_x = x + (w // 2)
        center_y = y + (h // 2)
        return TrackerTelemetrySnapshot(
            active=True,
            camera_id=int(track_cam_id),
            track_cam_id=int(track_cam_id),
            track_mode=1,
            tracker_ret_x=int(center_x),
            tracker_ret_y=int(center_y),
            tracker_bb_w=int(w),
            tracker_bb_h=int(h),
            updated_ms=float(updated_ms),
        )

    @staticmethod
    def _snapshot_to_bbox(
        snapshot: TrackerTelemetrySnapshot,
        *,
        frame_shape,
    ) -> Tuple[int, int, int, int]:
        frame_h, frame_w = frame_shape[:2]
        width = max(1, int(snapshot.tracker_bb_w))
        height = max(1, int(snapshot.tracker_bb_h))
        center_x = float(snapshot.tracker_ret_x)
        center_y = float(snapshot.tracker_ret_y)
        x = int(round(center_x - (width / 2.0)))
        y = int(round(center_y - (height / 2.0)))
        x = min(max(0, x), max(0, frame_w - 1))
        y = min(max(0, y), max(0, frame_h - 1))
        width = min(width, max(1, frame_w - x))
        height = min(height, max(1, frame_h - y))
        return x, y, width, height

    def _smooth_bbox(
        self,
        bbox: Tuple[int, int, int, int],
        *,
        now_ms: float,
        measurement_updated_ms: float,
        track_cam_id: int,
        frame_shape,
    ) -> Tuple[int, int, int, int]:
        snapshot = self._bbox_to_tracker_snapshot(
            bbox,
            track_cam_id=track_cam_id,
            updated_ms=measurement_updated_ms,
        )
        filtered = self._motion_estimator.update(snapshot, now_ms=now_ms)
        return self._snapshot_to_bbox(filtered, frame_shape=frame_shape)

    def _append_history(self, *, now_ms: float, bbox: Tuple[int, int, int, int]) -> None:
        x, y, w, h = bbox
        self._state.updated_ms = now_ms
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

    def start(
        self,
        frame,
        bbox: Tuple[int, int, int, int],
        *,
        camera_key: str,
        track_cam_id: int,
        now_ms: Optional[float] = None,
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
        center_x = float(x + (w / 2.0))
        center_y = float(y + (h / 2.0))
        self._motion_estimator.reset()
        self._last_measurement_ms = started_ms
        smoothed_bbox = self._smooth_bbox(
            bbox,
            now_ms=started_ms,
            measurement_updated_ms=started_ms,
            track_cam_id=int(track_cam_id),
            frame_shape=frame.shape,
        )
        self._tracker = tracker
        self._state = LocalTrackerState(
            active=True,
            algorithm=algorithm,
            camera_key=str(camera_key or "unknown"),
            track_cam_id=int(track_cam_id),
            raw_bbox=bbox,
            bbox=smoothed_bbox,
            failed_frames=0,
            started_ms=started_ms,
            updated_ms=started_ms,
            history=[LocalTrackerHistoryPoint(timestamp_ms=started_ms, x=center_x, y=center_y)],
            stop_reason="",
            processing_scale=processing_scale,
            frame_counter=0,
        )
        return True, "Local tracker started"

    def stop(self, *, reason: str = "") -> None:
        self._tracker = None
        self._motion_estimator.reset()
        self._last_measurement_ms = 0.0
        self._state.active = False
        self._state.failed_frames = 0
        self._state.stop_reason = str(reason or "")

    def update(self, frame, *, now_ms: Optional[float] = None) -> Tuple[bool, str]:
        if not self.is_active():
            return False, "inactive"

        now_ms = float(now_ms if now_ms is not None else time.time() * 1000.0)
        self._state.frame_counter += 1
        update_interval_frames = max(1, int(getattr(self._settings, "update_interval_frames", 1)))
        if update_interval_frames > 1 and (self._state.frame_counter % update_interval_frames) != 0:
            smoothed_bbox = self._smooth_bbox(
                self._state.raw_bbox,
                now_ms=now_ms,
                measurement_updated_ms=self._last_measurement_ms,
                track_cam_id=int(self._state.track_cam_id),
                frame_shape=frame.shape,
            )
            self._state.bbox = smoothed_bbox
            self._append_history(now_ms=now_ms, bbox=smoothed_bbox)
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
        self._last_measurement_ms = now_ms
        self._state.raw_bbox = (x, y, w, h)
        self._state.bbox = self._smooth_bbox(
            self._state.raw_bbox,
            now_ms=now_ms,
            measurement_updated_ms=self._last_measurement_ms,
            track_cam_id=int(self._state.track_cam_id),
            frame_shape=frame.shape,
        )
        self._state.failed_frames = 0
        self._append_history(now_ms=now_ms, bbox=self._state.bbox)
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
        self._pending_now_ms = 0.0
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
    ) -> Tuple[bool, str]:
        with self._pending_lock:
            self._pending_frame = None
            self._pending_now_ms = 0.0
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
            )

    def stop(self, *, reason: str = "") -> None:
        with self._pending_lock:
            self._pending_frame = None
            self._pending_now_ms = 0.0
            self._pending_seq = 0
            self._processing_seq = 0
            self._pending_event.clear()
        with self._lock:
            self._controller.stop(reason=reason)

    def submit_frame(self, frame, *, now_ms: Optional[float] = None) -> None:
        with self._lock:
            if not self._controller.is_active():
                return
        copied_frame = frame.copy()
        submit_ms = float(now_ms if now_ms is not None else time.time() * 1000.0)
        with self._pending_lock:
            self._pending_frame = copied_frame
            self._pending_now_ms = submit_ms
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
                return None, 0.0, 0
            frame = self._pending_frame
            now_ms = self._pending_now_ms
            seq = self._pending_seq
            self._processing_seq = seq
            self._pending_frame = None
            self._pending_now_ms = 0.0
            self._pending_event.clear()
            return frame, now_ms, seq

    def _worker_loop(self) -> None:
        while not self._stop_event.is_set():
            self._pending_event.wait(timeout=0.05)
            if self._stop_event.is_set():
                break
            while not self._stop_event.is_set():
                frame, now_ms, _seq = self._take_pending()
                if frame is None:
                    break
                with self._lock:
                    if not self._controller.is_active():
                        continue
                    self._controller.update(frame, now_ms=now_ms)
