import os
import time
import threading
import zlib
import cv2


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
        self._latest_frame = None
        self._latest_frame_time = 0.0
        self._latest_frame_signature = None
        self._latest_frame_change_time = 0.0
        self._frame_lock = threading.Lock()
        self._cap_lock = threading.Lock()
        self._frame_event = threading.Event()
        self._stop_event = threading.Event()
        self._reader_thread = None

        source_backend = None
        source_value = source
        if isinstance(source, (tuple, list)) and source:
            source_value = source[0]
            if len(source) > 1:
                source_backend = source[1]

        self._is_rtsp = isinstance(source_value, str) and source_value.lower().startswith("rtsp://")
        self._is_v4l2_device = isinstance(source_value, str) and source_value.startswith("/dev/video")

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
        requested_mode = self._format_requested_mode()
        if requested_mode:
            print(f"{name} requested capture mode: {requested_mode}")
        print(f"{name} opened with resolution: {self.width}x{self.height}")

        if self._threaded:
            self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._reader_thread.start()

    def _reader_loop(self):
        while not self._stop_event.is_set():
            with self._cap_lock:
                cap = self.cap
                if cap is None:
                    break
                if self._grab_latest:
                    if not cap.grab():
                        ret, frame = False, None
                    else:
                        for _ in range(self._drain_grabs):
                            if not cap.grab():
                                break
                        ret, frame = cap.retrieve()
                else:
                    ret, frame = cap.read()
            if not ret:
                time.sleep(0.005)
                continue
            frame_signature = self._compute_frame_signature(frame)
            frame_now = time.monotonic()
            with self._frame_lock:
                self._latest_frame = frame
                self._latest_frame_time = frame_now
                if frame_signature != self._latest_frame_signature:
                    self._latest_frame_signature = frame_signature
                    self._latest_frame_change_time = frame_now
            self._frame_event.set()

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

        if self._requested_fourcc:
            try:
                fourcc = cv2.VideoWriter_fourcc(*self._requested_fourcc)
                self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            except Exception:
                pass

        if self._requested_width > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._requested_width)
        if self._requested_height > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._requested_height)

    def _format_requested_mode(self):
        mode_parts = []
        if self._requested_width > 0 and self._requested_height > 0:
            mode_parts.append(f"{self._requested_width}x{self._requested_height}")
        elif self._requested_width > 0:
            mode_parts.append(f"width={self._requested_width}")
        elif self._requested_height > 0:
            mode_parts.append(f"height={self._requested_height}")
        if self._requested_fourcc:
            mode_parts.append(f"FOURCC={self._requested_fourcc}")
        return ", ".join(mode_parts)

    def _compute_frame_signature(self, frame):
        if frame is None:
            return None
        try:
            sampled = frame[::16, ::16]
        except Exception:
            sampled = frame
        if sampled is None:
            return None
        return zlib.crc32(sampled.tobytes())

    def read_frame(self):
        if self._threaded:
            if not self._frame_event.wait(timeout=self._frame_timeout_sec):
                raise RuntimeError("Timed out waiting for frame from video source.")
            with self._frame_lock:
                if self._latest_frame is None:
                    raise RuntimeError("No frame available from video source.")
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
                return self._latest_frame.copy()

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
        return frame

    def release(self):
        self._stop_event.set()
        if self._reader_thread:
            self._reader_thread.join(timeout=1.5)
            self._reader_thread = None
        with self._frame_lock:
            self._latest_frame = None
            self._latest_frame_time = 0.0
            self._latest_frame_signature = None
            self._latest_frame_change_time = 0.0
        self._frame_event.clear()
        with self._cap_lock:
            cap = self.cap
            self.cap = None
            if cap is not None:
                cap.release()
        # Give FFmpeg/OpenCV a brief moment to unwind decoder state before a new RTSP open.
        if self._is_rtsp:
            time.sleep(0.05)

    def get_resolution(self):
        return (self.width, self.height)
