from __future__ import annotations

import platform
import queue
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Sequence, Tuple

import cv2

from modules.config_loader import VideoSettings

try:
    from cv2_enumerate_cameras import enumerate_cameras
except Exception:
    enumerate_cameras = None


LOCAL_CAMERA_SCAN_LIMIT = 20
LOCAL_CAMERA_PROBE_TIMEOUT_SEC = 0.75


@dataclass(frozen=True)
class VideoSource:
    label: str
    target: Any
    origin: str


class LocalVideoSourceScanner:
    def __init__(
        self,
        max_devices: int = LOCAL_CAMERA_SCAN_LIMIT,
        preferred_index: int = -1,
        preferred_name: str = "",
    ):
        self._max_devices = max_devices
        self._preferred_index = int(preferred_index)
        self._preferred_name = str(preferred_name or "").strip()
        self._result_queue: queue.Queue[Tuple[VideoSource, ...]] = queue.Queue(maxsize=1)
        self._thread: threading.Thread | None = None
        self._delivered = False

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _worker(self) -> None:
        try:
            result = scan_local_camera_sources(
                self._max_devices,
                preferred_index=self._preferred_index,
                preferred_name=self._preferred_name,
            )
        except Exception:
            result = ()
        try:
            self._result_queue.put_nowait(result)
        except queue.Full:
            pass

    def poll(self) -> Tuple[VideoSource, ...] | None:
        if self._delivered:
            return None
        try:
            result = self._result_queue.get_nowait()
        except queue.Empty:
            return None
        self._delivered = True
        return result


def _normalize_config_target(source_path: str) -> Any:
    source_path = source_path.strip()
    if source_path.isdigit():
        return int(source_path)
    return source_path


def _configured_source_keys(target: Any) -> set[str]:
    keys = {f"target:{target}"}
    if isinstance(target, int):
        keys.add(f"device:{target}")
        keys.add(f"target:/dev/video{target}")
    elif isinstance(target, str) and target.startswith("/dev/video"):
        suffix = target[len("/dev/video"):]
        if suffix.isdigit():
            keys.add(f"device:{int(suffix)}")
    return keys


def load_configured_sources(video_cfg: VideoSettings) -> Tuple[VideoSource, ...]:
    return tuple(
        VideoSource(label=label, target=_normalize_config_target(path), origin="configured")
        for label, path in zip(video_cfg.source_labels, video_cfg.source_paths)
    )


def default_source_prefers_internal(video_cfg: VideoSettings) -> bool:
    return getattr(video_cfg, "default_source", "").strip().lower() == "internal"


def _camera_backend_candidates() -> Sequence[Tuple[int | None, str]]:
    system_name = platform.system().lower()
    if system_name == "windows":
        return (
            (getattr(cv2, "CAP_DSHOW", None), "DirectShow"),
            (None, "Default"),
        )
    if system_name == "linux":
        return (
            (getattr(cv2, "CAP_V4L2", None), "V4L2"),
            (None, "Default"),
        )
    return ((None, "Default"),)


def _enumerate_local_camera_targets(max_devices: int, preferred_index: int = -1) -> Tuple[Any, ...]:
    system_name = platform.system().lower()
    if system_name == "linux":
        device_paths = sorted(Path("/dev").glob("video*"))
        return tuple(str(path) for path in device_paths[: max(0, int(max_devices))])
    if int(preferred_index) >= 0:
        return (int(preferred_index),)
    return tuple(range(max(0, int(max_devices))))


def _enumerate_named_local_camera_targets(preferred_name: str) -> Tuple[Any, ...]:
    if not preferred_name or platform.system().lower() != "windows" or enumerate_cameras is None:
        return ()

    normalized_name = preferred_name.casefold()
    matched_targets: List[Any] = []
    seen_targets: set[tuple[Any, Any]] = set()
    try:
        cameras = list(enumerate_cameras())
    except Exception:
        return ()

    for camera in cameras:
        camera_name = str(getattr(camera, "name", "") or "").strip()
        if not camera_name or normalized_name not in camera_name.casefold():
            continue
        index = getattr(camera, "index", None)
        if index is None:
            continue
        backend = getattr(camera, "backend", None)
        key = (index, backend)
        if key in seen_targets:
            continue
        seen_targets.add(key)
        matched_targets.append((index, backend) if backend is not None else index)
    return tuple(matched_targets)


def _probe_source_target(
    source_target: Any,
    backend: int | None,
    backend_name: str,
    timeout_sec: float = LOCAL_CAMERA_PROBE_TIMEOUT_SEC,
) -> VideoSource | None:
    result_queue: queue.Queue[VideoSource | None] = queue.Queue(maxsize=1)

    def worker() -> None:
        cap = None
        previous_log_level = None
        try:
            if hasattr(cv2, "getLogLevel") and hasattr(cv2, "setLogLevel"):
                try:
                    previous_log_level = cv2.getLogLevel()
                    cv2.setLogLevel(getattr(cv2, "LOG_LEVEL_ERROR", 2))
                except Exception:
                    previous_log_level = None
            if backend is None:
                cap = cv2.VideoCapture(source_target)
            else:
                cap = cv2.VideoCapture(source_target, backend)
            if not cap or not cap.isOpened():
                result_queue.put_nowait(None)
                return

            ok, _ = cap.read()
            if not ok:
                result_queue.put_nowait(None)
                return

            width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            display_target = source_target[0] if isinstance(source_target, tuple) else source_target
            label = f"Camera {display_target} ({backend_name} {width}x{height})"
            target = (source_target, backend) if backend is not None else source_target
            result_queue.put_nowait(VideoSource(label=label, target=target, origin="local"))
        except Exception:
            result_queue.put_nowait(None)
        finally:
            if cap is not None:
                cap.release()
            if previous_log_level is not None and hasattr(cv2, "setLogLevel"):
                try:
                    cv2.setLogLevel(previous_log_level)
                except Exception:
                    pass

    probe_thread = threading.Thread(target=worker, daemon=True)
    probe_thread.start()

    try:
        return result_queue.get(timeout=max(0.1, float(timeout_sec)))
    except queue.Empty:
        print(f"[WARN] Timed out probing camera source {source_target} via {backend_name}; skipping.")
        return None


def scan_local_camera_sources(
    max_devices: int = LOCAL_CAMERA_SCAN_LIMIT,
    preferred_index: int = -1,
    preferred_name: str = "",
) -> Tuple[VideoSource, ...]:
    discovered: List[VideoSource] = []
    seen_targets: set[str] = set()

    source_targets = _enumerate_named_local_camera_targets(preferred_name)
    if not source_targets:
        source_targets = _enumerate_local_camera_targets(max_devices, preferred_index=preferred_index)

    for source_target in source_targets:
        if isinstance(source_target, tuple):
            probe_target = source_target[0]
            enumerated_backend = source_target[1] if len(source_target) > 1 else None
            candidate_backends: Sequence[Tuple[int | None, str]] = ((enumerated_backend, "Enumerated"),)
        else:
            probe_target = source_target
            candidate_backends = _camera_backend_candidates()
        for backend, backend_name in candidate_backends:
            local_source = _probe_source_target(probe_target, backend, backend_name)
            if local_source is not None:
                target_key = str(local_source.target[0] if isinstance(local_source.target, tuple) else local_source.target)
                if target_key not in seen_targets:
                    discovered.append(local_source)
                    seen_targets.add(target_key)
                break

    return tuple(discovered)


def merge_local_sources(
    configured_sources: Sequence[VideoSource],
    local_sources: Sequence[VideoSource],
) -> Tuple[VideoSource, ...]:
    configured_keys = set()
    for source in configured_sources:
        configured_keys.update(_configured_source_keys(source.target))

    merged_sources: List[VideoSource] = list(configured_sources)
    for local_source in local_sources:
        device_index = local_source.target[0] if isinstance(local_source.target, tuple) else local_source.target
        if f"device:{device_index}" in configured_keys:
            continue
        merged_sources.append(local_source)
    return tuple(merged_sources)


def _resolve_default_source_index(
    all_sources: Sequence[VideoSource],
    configured_sources: Sequence[VideoSource],
    video_cfg: VideoSettings,
) -> int:
    default_source = getattr(video_cfg, "default_source", "").strip()
    if default_source:
        if default_source.lower() == "internal":
            for index, source in enumerate(all_sources):
                if source.origin == "local":
                    return index
            return -1

        for index, source in enumerate(configured_sources):
            if source.label.casefold() == default_source.casefold():
                return index

        print(f"[WARN] Unknown video.default_source '{default_source}'. Falling back to default_source_index.")

    default_index = int(video_cfg.default_source_index)
    if default_index < 0 or default_index >= len(configured_sources):
        default_index = 0
    return default_index


def resolve_default_source_index(
    all_sources: Sequence[VideoSource],
    configured_sources: Sequence[VideoSource],
    video_cfg: VideoSettings,
) -> int:
    return _resolve_default_source_index(all_sources, configured_sources, video_cfg)


def build_video_source_list(video_cfg: VideoSettings) -> Tuple[Tuple[VideoSource, ...], int]:
    configured_sources = load_configured_sources(video_cfg)
    all_sources = merge_local_sources(configured_sources, scan_local_camera_sources())

    if not all_sources:
        raise RuntimeError("No video sources are available.")

    default_index = _resolve_default_source_index(all_sources, configured_sources, video_cfg)
    return tuple(all_sources), default_index
