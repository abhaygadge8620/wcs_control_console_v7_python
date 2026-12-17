import os
import re
import subprocess
import time
import threading
import zlib
import cv2


class FreshFrame:
    def __init__(
        self,
        cap,
        *,
        cap_lock,
        frame_timeout_sec: float,
        frozen_frame_timeout_sec: float = 0.0,
        grab_latest: bool = True,
        drain_grabs: int = 0,
    ):
        self._cap = cap
        self._cap_lock = cap_lock
        self._frame_timeout_sec = max(0.1, float(frame_timeout_sec))
        self._frozen_frame_timeout_sec = max(0.0, float(frozen_frame_timeout_sec))
        self._grab_latest = bool(grab_latest)
        self._drain_grabs = max(0, int(drain_grabs))
        self._frame_lock = threading.Lock()
        self._frame_condition = threading.Condition(self._frame_lock)
        self._frame_event = threading.Event()
        self._stop_event = threading.Event()
        self._latest_frame = None
        self._latest_frame_time = 0.0
        self._latest_frame_signature = None
        self._latest_frame_change_time = 0.0
        self._latest_generation = 0
        self._last_read_generation = 0
        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

    @staticmethod
    def _compute_frame_signature(frame):
        if frame is None:
            return None
        try:
            sampled = frame[::16, ::16]
        except Exception:
            sampled = frame
        if sampled is None:
            return None
        return zlib.crc32(sampled.tobytes())

    def _reader_loop(self):
        while not self._stop_event.is_set():
            with self._cap_lock:
                cap = self._cap
                if cap is None:
                    break
                if self._grab_latest:
                    if not cap.grab():
                        ret, frame = False, None
                    else:
                        drained = 0
                        while drained < self._drain_grabs and cap.grab():
                            drained += 1
                        ret, frame = cap.retrieve()
                else:
                    ret, frame = cap.read()
            if not ret:
                time.sleep(0.002)
                continue
            frame_now = time.monotonic()
            frame_signature = self._compute_frame_signature(frame)
            with self._frame_condition:
                self._latest_frame = frame
                self._latest_frame_time = frame_now
                self._latest_generation += 1
                if frame_signature != self._latest_frame_signature:
                    self._latest_frame_signature = frame_signature
                    self._latest_frame_change_time = frame_now
                self._frame_condition.notify_all()
            self._frame_event.set()

    def read(self, wait_for_new_frame: bool = False, include_metadata: bool = False):
        deadline = time.monotonic() + self._frame_timeout_sec
        with self._frame_condition:
            while (
                self._latest_frame is None
                or (wait_for_new_frame and self._latest_generation <= self._last_read_generation)
            ):
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise RuntimeError("Timed out waiting for frame from video source.")
                self._frame_condition.wait(timeout=remaining)
            frame_age_sec = time.monotonic() - float(self._latest_frame_time)
            if frame_age_sec > self._frame_timeout_sec:
                raise RuntimeError(
                    f"Video source stalled; last frame age {frame_age_sec:.1f}s exceeds timeout."
                )
            if self._frozen_frame_timeout_sec > 0.0 and self._latest_frame_change_time > 0.0:
                frozen_age_sec = time.monotonic() - float(self._latest_frame_change_time)
                if frozen_age_sec > self._frozen_frame_timeout_sec:
                    raise RuntimeError(
                        f"Video source frozen; frame content unchanged for {frozen_age_sec:.1f}s."
                    )
            current_generation = int(self._latest_generation)
            is_new_frame = current_generation > int(self._last_read_generation)
            self._last_read_generation = current_generation
            frame_copy = self._latest_frame.copy()
            if include_metadata:
                return frame_copy, current_generation, is_new_frame
            return frame_copy

    def detach_capture(self):
        with self._cap_lock:
            cap = self._cap
            self._cap = None
        return cap

    def stop(self):
        self._stop_event.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=max(1.5, self._frame_timeout_sec + 0.5))
            self._reader_thread = None
        with self._frame_lock:
            self._latest_frame = None
            self._latest_frame_time = 0.0
            self._latest_frame_signature = None
            self._latest_frame_change_time = 0.0
            self._latest_generation = 0
            self._last_read_generation = 0
        self._frame_event.clear()


class VideoManager:
    def __init__(
        self,
        source,
        name="Video Source",
        low_latency=False,
        rtsp_transport="udp",
        buffer_size=1,
        drain_grabs=2,
        threaded=False,
        grab_latest=True,
        open_timeout_sec=2.5,
        frame_timeout_sec=2.0,
        frozen_frame_timeout_sec=0.0,
        requested_width=0,
        requested_height=0,
        requested_fourcc="",
        wait_for_new_frame=False,
    ):
        self._drain_grabs = max(0, int(drain_grabs))
        self._threaded = bool(threaded)
        self._grab_latest = bool(grab_latest)
        self._open_timeout_sec = max(0.1, float(open_timeout_sec))
        self._frame_timeout_sec = max(0.1, float(frame_timeout_sec))
        self._frozen_frame_timeout_sec = max(0.0, float(frozen_frame_timeout_sec))
        self._requested_width = max(0, int(requested_width))
        self._requested_height = max(0, int(requested_height))
        self._requested_fourcc = str(requested_fourcc or "").strip().upper()[:4]
        self._wait_for_new_frame = bool(wait_for_new_frame)
        self._auto_selected_v4l2_mode = None
        self._cap_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._fresh_frame = None
        self._first_frame_shape_logged = False
        self._last_frame_generation = 0

        source_backend = None
        source_value = source
        if isinstance(source, (tuple, list)) and source:
            source_value = source[0]
            if len(source) > 1:
                source_backend = source[1]

        self._is_rtsp = isinstance(source_value, str) and source_value.lower().startswith("rtsp://")
        self._is_v4l2_device = isinstance(source_value, str) and source_value.startswith("/dev/video")
        self._source_value = source_value

        if self._is_rtsp and low_latency:
            timeout_us = max(100000, int(self._open_timeout_sec * 1_000_000))
            read_timeout_us = max(100000, int(self._frame_timeout_sec * 1_000_000))
            options = [
                f"rtsp_transport;{rtsp_transport}",
                "fflags;nobuffer",
                "flags;low_delay",
                "max_delay;0",
                "reorder_queue_size;0",
                "framedrop;1",
                "sync;0",
                "fpsprobesize;1",
                "analyzeduration;0",
                "probesize;32",
                f"timeout;{timeout_us}",
                f"stimeout;{timeout_us}",
                f"rw_timeout;{read_timeout_us}",
            ]
            os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "|".join(options))

        if isinstance(source, cv2.VideoCapture):
            self.cap = source
        else:
            if source_backend is not None:
                backend = source_backend
            elif self._is_rtsp:
                backend = cv2.CAP_FFMPEG
            elif self._is_v4l2_device:
                backend = cv2.CAP_V4L2
            else:
                backend = 0
            self.cap = self._open_capture(source_value, backend)
            if not self.cap.isOpened() and isinstance(source_value, str):
                fallback_backend = cv2.CAP_FFMPEG if self._is_rtsp else 0
                self.cap = self._open_capture(source_value, fallback_backend)
            elif not self.cap.isOpened() and isinstance(source_value, int):
                self.cap = self._open_capture(source_value, None)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open {name}.")

        try:
            with self._cap_lock:
                self._configure_capture()
                if buffer_size is not None:
                    self.cap.set(cv2.CAP_PROP_BUFFERSIZE, int(buffer_size))
        except Exception:
            pass

        with self._cap_lock:
            self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            self.fps = float(self.cap.get(cv2.CAP_PROP_FPS) or 0.0)
        requested_mode = self._format_requested_mode()
        if requested_mode:
            print(f"{name} requested capture mode: {requested_mode}")
        opened_mode = f"{self.width}x{self.height}"
        if self.fps > 0.0:
            opened_mode += f" @ {self.fps:.2f}fps"
        print(f"{name} opened with resolution: {opened_mode}")

        if self._threaded:
            self._fresh_frame = FreshFrame(
                self.cap,
                cap_lock=self._cap_lock,
                frame_timeout_sec=self._frame_timeout_sec,
                frozen_frame_timeout_sec=self._frozen_frame_timeout_sec,
                grab_latest=self._grab_latest,
                drain_grabs=self._drain_grabs,
            )

    def _open_capture(self, source_value, backend):
        cap = cv2.VideoCapture()
        open_timeout_ms = max(100, int(self._open_timeout_sec * 1000.0))
        frame_timeout_ms = max(100, int(self._frame_timeout_sec * 1000.0))

        try:
            if hasattr(cv2, "CAP_PROP_OPEN_TIMEOUT_MSEC"):
                cap.set(cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, open_timeout_ms)
            if hasattr(cv2, "CAP_PROP_READ_TIMEOUT_MSEC"):
                cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, frame_timeout_ms)
        except Exception:
            pass

        if backend is None:
            cap.open(source_value)
        else:
            cap.open(source_value, backend)
        return cap

    def _configure_capture(self):
        if self.cap is None or not self._is_v4l2_device:
            return

        requested_width = self._requested_width
        requested_height = self._requested_height
        requested_fourcc = self._requested_fourcc
        requested_fps = 0.0
        if requested_width <= 0 and requested_height <= 0:
            auto_mode = self._probe_max_v4l2_mode(self._source_value, preferred_fourcc=requested_fourcc)
            if auto_mode is not None:
                requested_width, requested_height, auto_fourcc, auto_fps = auto_mode
                requested_fps = auto_fps
                if not requested_fourcc:
                    requested_fourcc = auto_fourcc
                self._auto_selected_v4l2_mode = (requested_width, requested_height, requested_fourcc, requested_fps)

        if requested_fourcc:
            try:
                fourcc = cv2.VideoWriter_fourcc(*requested_fourcc)
                self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            except Exception:
                pass

        if requested_width > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, requested_width)
        if requested_height > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, requested_height)
        if requested_fps > 0.0:
            self.cap.set(cv2.CAP_PROP_FPS, requested_fps)

    @staticmethod
    def _probe_max_v4l2_mode(device_path, preferred_fourcc=""):
        if not isinstance(device_path, str) or not device_path.startswith("/dev/video"):
            return None
        try:
            result = subprocess.run(
                ["v4l2-ctl", "--device", device_path, "--list-formats-ext"],
                check=False,
                capture_output=True,
                text=True,
                timeout=1.5,
            )
        except (OSError, subprocess.SubprocessError):
            return None
        if result.returncode != 0:
            return None

        modes = []
        current_fourcc = ""
        current_size = None
        fourcc_pattern = re.compile(r"\[\d+\]:\s+'([^']{4})'")
        size_pattern = re.compile(r"Size:\s+Discrete\s+(\d+)x(\d+)")
        interval_pattern = re.compile(r"Interval:\s+Discrete\s+[0-9.]+s\s+\(([0-9.]+)\s+fps\)")
        for raw_line in result.stdout.splitlines():
            line = raw_line.strip()
            fourcc_match = fourcc_pattern.search(line)
            if fourcc_match:
                current_fourcc = fourcc_match.group(1).upper()
                current_size = None
                continue
            size_match = size_pattern.search(line)
            if size_match and current_fourcc:
                width = int(size_match.group(1))
                height = int(size_match.group(2))
                current_size = (width, height)
                modes.append((width, height, current_fourcc, 0.0))
                continue
            interval_match = interval_pattern.search(line)
            if interval_match and current_size is not None and modes:
                fps = float(interval_match.group(1))
                width, height = current_size
                modes.append((width, height, current_fourcc, fps))

        if preferred_fourcc:
            preferred_modes = [mode for mode in modes if mode[2] == preferred_fourcc]
            if preferred_modes:
                modes = preferred_modes
        if not modes:
            return None
        return max(modes, key=lambda mode: (mode[0] * mode[1], mode[3], mode[0], mode[1]))

    def _format_requested_mode(self):
        mode_parts = []
        if self._auto_selected_v4l2_mode is not None:
            width, height, fourcc, fps = self._auto_selected_v4l2_mode
            mode_parts.append(f"auto-max {width}x{height}")
            if fourcc:
                mode_parts.append(f"FOURCC={fourcc}")
            if fps > 0.0:
                mode_parts.append(f"FPS={fps:.2f}")
            return ", ".join(mode_parts)
        if self._requested_width > 0 and self._requested_height > 0:
            mode_parts.append(f"{self._requested_width}x{self._requested_height}")
        elif self._requested_width > 0:
            mode_parts.append(f"width={self._requested_width}")
        elif self._requested_height > 0:
            mode_parts.append(f"height={self._requested_height}")
        if self._requested_fourcc:
            mode_parts.append(f"FOURCC={self._requested_fourcc}")
        return ", ".join(mode_parts)

    def read_frame(self):
        if self._threaded and self._fresh_frame is not None:
            frame = self._fresh_frame.read(wait_for_new_frame=self._wait_for_new_frame)
            self._log_first_frame_shape(frame)
            return frame

        with self._cap_lock:
            cap = self.cap
            if cap is None:
                raise RuntimeError("Video source has been released.")
            if self._drain_grabs:
                for _ in range(self._drain_grabs):
                    if not cap.grab():
                        break
            ret, frame = cap.read()
        if not ret:
            raise RuntimeError("Failed to read frame from video source.")
        self._log_first_frame_shape(frame)
        return frame

    def read_frame_with_metadata(self):
        if self._threaded and self._fresh_frame is not None:
            frame, generation, is_new_frame = self._fresh_frame.read(
                wait_for_new_frame=self._wait_for_new_frame,
                include_metadata=True,
            )
            self._last_frame_generation = int(generation)
            self._log_first_frame_shape(frame)
            return frame, int(generation), bool(is_new_frame)

        frame = self.read_frame()
        self._last_frame_generation += 1
        return frame, int(self._last_frame_generation), True

    def _log_first_frame_shape(self, frame):
        if self._first_frame_shape_logged or frame is None:
            return
        try:
            frame_h, frame_w = frame.shape[:2]
        except Exception:
            return
        self._first_frame_shape_logged = True
        print(f"First actual frame shape: {int(frame_w)}x{int(frame_h)}")

    def release(self):
        self._stop_event.set()
        detached_cap = None
        if self._fresh_frame is not None:
            detached_cap = self._fresh_frame.detach_capture()
            if detached_cap is not None:
                try:
                    detached_cap.release()
                except Exception:
                    pass
            self._fresh_frame.stop()
            self._fresh_frame = None
        with self._cap_lock:
            cap = self.cap
            self.cap = None
            if cap is not None and cap is not detached_cap:
                cap.release()
        # Give FFmpeg/OpenCV a brief moment to unwind decoder state before a new RTSP open.
        if self._is_rtsp:
            time.sleep(0.05)

    def get_resolution(self):
        return (self.width, self.height)
