from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog

import cv2
import numpy as np
from mss import mss


MODELS_DIR = Path(__file__).resolve().parent / "models"


class ScreenCaptureSource:
    def __init__(self, monitor_index, fps=30.0):
        self.monitor_index = int(monitor_index)
        self.fps = fps
        self.sct = mss()
        self.monitors = self.sct.monitors
        if self.monitor_index < 1 or self.monitor_index >= len(self.monitors):
            self.sct.close()
            raise ValueError(
                f"Invalid monitor index {self.monitor_index}. "
                f"Available monitor indexes: 1 to {len(self.monitors) - 1}."
            )
        self.monitor = self.monitors[self.monitor_index]
        self._opened = True
        self._frame_width = int(self.monitor["width"])
        self._frame_height = int(self.monitor["height"])

    def isOpened(self):
        return self._opened

    def read(self):
        if not self._opened:
            return False, None

        frame = np.array(self.sct.grab(self.monitor), copy=False)
        frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        return True, frame

    def release(self):
        if self._opened:
            self.sct.close()
            self._opened = False

    def get(self, prop_id):
        if prop_id == cv2.CAP_PROP_FPS:
            return float(self.fps)
        if prop_id == cv2.CAP_PROP_FRAME_WIDTH:
            return float(self._frame_width)
        if prop_id == cv2.CAP_PROP_FRAME_HEIGHT:
            return float(self._frame_height)
        if prop_id == cv2.CAP_PROP_POS_MSEC:
            return time.time() * 1000.0
        return 0.0


def list_available_screens():
    with mss() as sct:
        screens = []
        for index, monitor in enumerate(sct.monitors[1:], start=1):
            screens.append(
                {
                    "index": index,
                    "width": int(monitor["width"]),
                    "height": int(monitor["height"]),
                    "left": int(monitor["left"]),
                    "top": int(monitor["top"]),
                }
            )
        return screens


def open_video_source(source):
    """
    Open a webcam index or a video file path and return a VideoCapture object.
    """
    if isinstance(source, int):
        cap = cv2.VideoCapture(source)
    elif isinstance(source, str) and source.startswith("screen:"):
        monitor_index = int(source.split(":", 1)[1])
        cap = ScreenCaptureSource(monitor_index)
    else:
        path = Path(source)
        if not path.exists():
            raise FileNotFoundError(f"Video file not found: {path}")
        cap = cv2.VideoCapture(str(path))

    if not cap.isOpened():
        raise RuntimeError(f"Could not open video source: {source}")

    return cap


def choose_video_source():
    """
    Show a simple dialog so the user can choose webcam, video file, or screen capture.
    """
    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)

    source_type = simpledialog.askstring(
        "Video Source",
        "Enter source type:\n\nwebcam\nfile\nscreen",
        parent=root,
    )
    if source_type is None:
        root.destroy()
        raise RuntimeError("No video source selected.")

    source_type = source_type.strip().lower()

    if source_type == "webcam":
        webcam_index = simpledialog.askinteger(
            "Webcam Source",
            "Enter webcam index:",
            initialvalue=0,
            minvalue=0,
            parent=root,
        )
        root.destroy()
        return 0 if webcam_index is None else webcam_index

    if source_type == "screen":
        screens = list_available_screens()
        if not screens:
            root.destroy()
            raise RuntimeError("No screens detected for capture.")

        screen_lines = [
            f"{screen['index']}: {screen['width']}x{screen['height']} at ({screen['left']}, {screen['top']})"
            for screen in screens
        ]
        prompt = "Enter screen index:\n\n" + "\n".join(screen_lines)
        monitor_index = simpledialog.askinteger(
            "Screen Source",
            prompt,
            initialvalue=1,
            minvalue=1,
            maxvalue=len(screens),
            parent=root,
        )
        root.destroy()
        if monitor_index is None:
            raise RuntimeError("No screen selected.")
        return f"screen:{monitor_index}"

    if source_type != "file":
        root.destroy()
        raise RuntimeError("Unsupported source type. Use webcam, file, or screen.")

    file_path = filedialog.askopenfilename(
        title="Select a video file",
        filetypes=[
            ("Video files", "*.mp4 *.avi *.mov *.mkv *.wmv"),
            ("All files", "*.*"),
        ],
        parent=root,
    )
    root.destroy()

    if not file_path:
        raise RuntimeError("No video source selected.")

    return file_path


def choose_detector_model():
    """
    Ask the user for a detector model and optional label file.
    """
    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)

    model_path = filedialog.askopenfilename(
        title="Select detector model",
        filetypes=[
            ("Model files", "*.onnx *.pb *.weights *.caffemodel"),
            ("All files", "*.*"),
        ],
        parent=root,
    )
    if not model_path:
        root.destroy()
        raise RuntimeError("No detector model selected.")

    config_path = filedialog.askopenfilename(
        title="Select detector config (optional)",
        filetypes=[
            ("Config files", "*.prototxt *.pbtxt *.cfg *.xml *.txt"),
            ("All files", "*.*"),
        ],
        parent=root,
    )

    class_names_path = filedialog.askopenfilename(
        title="Select class names file (optional)",
        filetypes=[
            ("Text files", "*.txt *.names"),
            ("All files", "*.*"),
        ],
        parent=root,
    )
    root.destroy()

    return {
        "model_path": model_path,
        "config_path": config_path or None,
        "class_names_path": class_names_path or None,
    }


def discover_detector_models():
    """
    Return detector model options from the local models folder.
    Includes OpenCV DNN-compatible ONNX models and Ultralytics .pt models.
    """
    if not MODELS_DIR.exists():
        return []

    shared_classes = MODELS_DIR / "classes.txt"
    options = []

    def model_sort_key(path):
        lower_name = path.stem.lower()
        suffix = path.suffix.lower()
        if "yoloe" in lower_name and suffix == ".pt":
            priority = 0
        elif "yolov8" in lower_name and suffix == ".pt":
            priority = 1
        elif "yolov8" in lower_name:
            priority = 2
        elif "yolov5" in lower_name:
            priority = 3
        elif "yolo11" in lower_name:
            priority = 4
        else:
            priority = 10
        return (priority, path.name.lower())

    model_candidates = list(MODELS_DIR.glob("*.pt")) + list(MODELS_DIR.glob("*.onnx"))
    for model_path in sorted(model_candidates, key=model_sort_key):
        lower_name = model_path.stem.lower()
        suffix = model_path.suffix.lower()
        if any(token in lower_name for token in ("-pose", "_pose", "-cls", "_cls", "-obb", "_obb")):
            continue
        if suffix == ".onnx" and any(token in lower_name for token in ("-seg", "_seg", "seg")):
            continue

        candidate_classes = MODELS_DIR / f"{model_path.stem}.txt"
        if candidate_classes.exists():
            class_names_path = candidate_classes
        elif shared_classes.exists():
            class_names_path = shared_classes
        else:
            class_names_path = None

        options.append(
            {
                "name": model_path.name,
                "model_path": str(model_path),
                "config_path": None,
                "class_names_path": None if class_names_path is None else str(class_names_path),
            }
        )

    return options
