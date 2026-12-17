"""
@file       main_window.py
@brief      Main operator window for the WCS control console.
@details    This module implements the primary PyQt6 user interface used to monitor
            telemetry, issue drive commands, manage joystick input, and host tracker-
            based mount slewing. It is the integration point where UI widgets,
            application state, safety gating, telemetry freshness, and operator
            feedback are combined into one operational screen.
@author
@date
@version
"""

from __future__ import annotations

from collections import deque
from copy import deepcopy
from datetime import datetime
import json
import logging
from pathlib import Path
import time
from typing import Any, Optional

from PyQt6.QtCore import QPoint, QRect, Qt, QTimer
from PyQt6.QtGui import QColor, QCloseEvent, QPainter, QPen, QPixmap, QWheelEvent
from PyQt6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QDockWidget,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QStackedWidget,
    QStatusBar,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from wcs_hmi.config import AppConfig
from wcs_hmi.controller.command_builder import (
    CommandBuilder,
    CommandRequest,
    MOTION_SOURCE_JOG,
    MOTION_SOURCE_JOYSTICK,
    MOTION_SOURCE_NORMAL,
    MOTION_SOURCE_STEP,
    MOTION_SOURCE_TRACKING,
)
from wcs_hmi.controller.joystick import JoystickCommand, JoystickController
from wcs_hmi.controller.panel_io import PanelElementState, PanelIoController, PanelSnapshot
from wcs_hmi.controller.safety_gate import SafetyGate
from wcs_hmi.tracker import TRACK_CAM_ID_TO_CAMERA, TrackerController
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample
from wcs_hmi.model.drive_state import DriveStateModel
from wcs_hmi.sim.sim_telemetry import SimTelemetrySource
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.multicast import MulticastTransport
from wcs_hmi.transport.tracker_telemetry import TrackerTelemetryReceiver
from wcs_hmi.transport.imu_multicast import ImuMulticastReceiver
from wcs_hmi.transport.wcs_status_multicast import WcsStatusMulticastPublisher
from wcs_hmi.ui.drive_panel import DrivePanel, UiCommand
from wcs_hmi.ui.drive_health_dialog import DriveHealthDialog
from wcs_hmi.ui.bite_panel import BitePanel
from wcs_hmi.ui.settings_dialog import SettingsDialog
from wcs_hmi.ui.styles import build_stylesheet
from wcs_hmi.ui.widgets import NetworkGraph, StatusBadge, StatusField
from wcs_hmi.units import deg_per_s2_to_mm_per_s2, deg_per_s_to_mm_per_s
from wcs_hmi.wcs_log.event_log import Event, EventLog
from wcs_hmi.controller.joystick_position import shape_after_deadband

log = logging.getLogger("wcs_hmi.ui")

_PANEL_ACTION_IDS: dict[str, int] = {"PARK": 5, "LOCK": 21, "UNLOCK": 94}
_PANEL_ACTION_NAME_ALIASES: dict[str, tuple[str, ...]] = {
    "PARK": ("PARK",),
    "LOCK": ("LOCK",),
    "UNLOCK": ("UNLOCK",),
}
_SOFT_PANEL_BUTTONS: dict[str, tuple[str, int, str]] = {
    "COMBAT": ("COMBAT", 7, "buttons"),
    "BCU": ("BCU", 8, "buttons"),
    "RESET": ("CCE_RESET", 4, "buttons"),
    "LEBO": ("FIRE", 15, "buttons"),
    "DAY": ("DAY", 11, "buttons"),
    "LOW-LIGHT": ("LOW_LIGHT", 12, "buttons"),
    "THERMAL": ("THERMAL", 13, "buttons"),
    "DROP": ("DROP", 14, "buttons"),
    "LRF": ("LRF", 75, "buttons"),
}

_TRACKER_DEBUG_FIELD_ORDER: tuple[tuple[str, str], ...] = (
    ("tracker_enabled", "Tracker Enabled"),
    ("target_valid", "Target Valid"),
    ("timestamp_gate", "Timestamp Gate"),
    ("tracker_fresh", "Tracker Fresh"),
    ("mount_fresh", "Mount Fresh"),
    ("confidence_gate", "Confidence >= Min"),
    ("usable_error_gate", "Usable Error Gate"),
    ("engage_deadband_gate", "Engage Deadband"),
    ("release_deadband_gate", "Release Deadband"),
    ("center_hold_gate", "Center Hold Gate"),
    ("following_error_gate", "Following Error Headroom"),
    ("snapback_gate", "Snapback Gate"),
    ("command_delta_gate", "Min Cmd Delta"),
    ("feedback_timeout_gate", "Feedback Timeout Gate"),
    ("require_feedback_gate", "Require Feedback Advance"),
    ("divergence_gate", "Divergence Gate"),
)

_TRACKER_COMMAND_DEBUG_FIELD_ORDER: tuple[tuple[str, str], ...] = (
    ("tx_state", "TX State"),
    ("tx_time", "Last TX Time"),
    ("tx_target_deg", "TX Target"),
    ("tx_velocity", "TX Velocity"),
    ("tx_accel", "TX Accel / Decel"),
    ("tx_motion_source", "Motion Source"),
    ("tx_command_id", "Command ID"),
    ("ack_state", "ACK State"),
    ("ack_time", "Last ACK Time"),
    ("ack_kind", "ACK Kind"),
    ("ack_seq", "ACK Seq"),
    ("ack_actual_deg", "ACK Actual"),
    ("ack_target_deg", "ACK Target"),
    ("ack_speed_deg_s", "ACK Speed"),
    ("ack_result", "ACK Result"),
)


class TrackerAxisGraphWidget(QWidget):
    """Lightweight dual-axis tracker plot with wheel zoom and drag pan."""

    _TRACE_COLORS = {
        "relative_angle_deg": QColor("#f59e0b"),
        "actual_angle_deg": QColor("#22c55e"),
        "commanded_angle_deg": QColor("#38bdf8"),
        "desired_angle_deg": QColor("#f472b6"),
    }
    _TRACE_LABELS = {
        "relative_angle_deg": "Relative Angle",
        "actual_angle_deg": "Feedback/Actual",
        "commanded_angle_deg": "Commanded",
        "desired_angle_deg": "Desired Calculated",
    }

    def __init__(self, axis_name: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._axis_name = str(axis_name or "").upper().strip() or "AXIS"
        self._samples: list[dict[str, float]] = []
        self._time_window_sec: float = 12.0
        self.setMinimumHeight(250)

    def set_samples(self, samples: list[dict[str, float]]) -> None:
        self._samples = list(samples)
        self.update()

    def reset_view(self) -> None:
        self._time_window_sec = 12.0
        self.update()

    def export_png(self, path: str) -> bool:
        if not path:
            return False
        pixmap = QPixmap(self.size())
        pixmap.fill(Qt.GlobalColor.transparent)
        self.render(pixmap)
        return pixmap.save(path, "PNG")

    def wheelEvent(self, event: QWheelEvent) -> None:  # type: ignore[override]
        if not self._samples:
            event.ignore()
            return
        delta = event.angleDelta().y()
        if delta == 0:
            event.ignore()
            return
        factor = 0.85 if delta > 0 else 1.18
        self._time_window_sec = max(2.0, min(120.0, self._time_window_sec * factor))
        self.update()
        event.accept()

    def paintEvent(self, event) -> None:  # type: ignore[override]
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.fillRect(self.rect(), QColor("#0b1220"))
        plot_rect = self._plot_rect()
        painter.fillRect(plot_rect, QColor("#101827"))
        painter.setPen(QPen(QColor("#334155"), 1))
        painter.drawRect(plot_rect)

        if not self._samples:
            painter.setPen(QColor("#cbd5e1"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"{self._axis_name}: no drive data yet")
            return

        visible = self._visible_samples()
        if len(visible) < 2:
            painter.setPen(QColor("#cbd5e1"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"{self._axis_name}: waiting for more samples")
            return

        latest = float(self._samples[-1]["timestamp_sec"])
        start_sec = float(visible[0]["timestamp_sec"])
        end_sec = float(visible[-1]["timestamp_sec"])
        if end_sec <= start_sec:
            end_sec = start_sec + 1e-3

        left_min, left_max = self._axis_range(visible, ("relative_angle_deg",), floor=0.5)
        right_min, right_max = self._axis_range(
            visible,
            ("actual_angle_deg", "commanded_angle_deg", "desired_angle_deg"),
            floor=0.5,
        )
        self._draw_grid(painter, plot_rect)
        self._draw_trace(painter, plot_rect, visible, "relative_angle_deg", start_sec, end_sec, left_min, left_max)
        self._draw_trace(painter, plot_rect, visible, "actual_angle_deg", start_sec, end_sec, right_min, right_max)
        self._draw_trace(painter, plot_rect, visible, "commanded_angle_deg", start_sec, end_sec, right_min, right_max)
        self._draw_trace(painter, plot_rect, visible, "desired_angle_deg", start_sec, end_sec, right_min, right_max)
        self._draw_labels(painter, plot_rect, latest, start_sec, end_sec, left_min, left_max, right_min, right_max)
        self._draw_legend(painter, plot_rect)

    def _plot_rect(self) -> QRect:
        return self.rect().adjusted(70, 30, -78, -38)

    def _visible_samples(self) -> list[dict[str, float]]:
        if not self._samples:
            return []
        latest = float(self._samples[-1]["timestamp_sec"])
        end_sec = latest
        start_sec = end_sec - self._time_window_sec
        visible = [sample for sample in self._samples if start_sec <= float(sample["timestamp_sec"]) <= end_sec]
        if len(visible) >= 2:
            return visible
        return self._samples[-min(2, len(self._samples)) :]

    def _axis_range(self, samples: list[dict[str, float]], keys: tuple[str, ...], *, floor: float) -> tuple[float, float]:
        values = [float(sample[key]) for sample in samples for key in keys if key in sample]
        if not values:
            return -1.0, 1.0
        min_val = min(values)
        max_val = max(values)
        spread = max(abs(max_val - min_val), float(floor))
        pad = max(0.1, 0.15 * spread)
        center = 0.5 * (min_val + max_val)
        half = 0.5 * spread + pad
        return center - half, center + half

    def _draw_grid(self, painter: QPainter, plot_rect: QRect) -> None:
        painter.save()
        painter.setPen(QPen(QColor("#1e293b"), 1))
        for idx in range(1, 5):
            x = plot_rect.left() + int((idx / 5.0) * plot_rect.width())
            painter.drawLine(x, plot_rect.top(), x, plot_rect.bottom())
        for idx in range(1, 4):
            y = plot_rect.top() + int((idx / 4.0) * plot_rect.height())
            painter.drawLine(plot_rect.left(), y, plot_rect.right(), y)
        painter.restore()

    def _draw_trace(
        self,
        painter: QPainter,
        plot_rect: QRect,
        samples: list[dict[str, float]],
        key: str,
        start_sec: float,
        end_sec: float,
        min_val: float,
        max_val: float,
    ) -> None:
        if len(samples) < 2:
            return
        path_points: list[QPoint] = []
        span_sec = max(1e-3, end_sec - start_sec)
        span_val = max(1e-6, max_val - min_val)
        for sample in samples:
            x_frac = (float(sample["timestamp_sec"]) - start_sec) / span_sec
            y_frac = (float(sample[key]) - min_val) / span_val
            x = plot_rect.left() + int(x_frac * plot_rect.width())
            y = plot_rect.bottom() - int(y_frac * plot_rect.height())
            path_points.append(QPoint(x, y))
        painter.save()
        painter.setPen(QPen(self._TRACE_COLORS[key], 2))
        for idx in range(1, len(path_points)):
            painter.drawLine(path_points[idx - 1], path_points[idx])
        painter.restore()

    def _draw_labels(
        self,
        painter: QPainter,
        plot_rect: QRect,
        latest_sec: float,
        start_sec: float,
        end_sec: float,
        left_min: float,
        left_max: float,
        right_min: float,
        right_max: float,
    ) -> None:
        painter.save()
        painter.setPen(QColor("#e2e8f0"))
        painter.drawText(12, 20, f"{self._axis_name} Drive Graph")
        painter.drawText(plot_rect.left(), 20, "Relative Angle (deg)")
        painter.drawText(plot_rect.right() - 110, 20, "Drive Angle (deg)")
        painter.drawText(10, plot_rect.top() + 6, f"{left_max:.2f}")
        painter.drawText(10, plot_rect.bottom(), f"{left_min:.2f}")
        painter.drawText(plot_rect.right() + 8, plot_rect.top() + 6, f"{right_max:.2f}")
        painter.drawText(plot_rect.right() + 8, plot_rect.bottom(), f"{right_min:.2f}")
        painter.drawText(plot_rect.center().x() - 28, plot_rect.bottom() + 32, "Time (s)")
        span_sec = max(1e-3, end_sec - start_sec)
        for idx in range(6):
            frac = idx / 5.0
            x = plot_rect.left() + int(frac * plot_rect.width())
            sec = start_sec + (frac * span_sec)
            rel = sec - latest_sec
            painter.drawText(x - 18, plot_rect.bottom() + 18, f"{rel:.1f}s")
        painter.restore()

    def _draw_legend(self, painter: QPainter, plot_rect: QRect) -> None:
        painter.save()
        x = plot_rect.left() + 8
        y = plot_rect.top() + 8
        for key in ("relative_angle_deg", "actual_angle_deg", "commanded_angle_deg", "desired_angle_deg"):
            painter.setPen(QPen(self._TRACE_COLORS[key], 2))
            painter.drawLine(x, y, x + 18, y)
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(x + 24, y + 5, self._TRACE_LABELS[key])
            y += 18
        painter.restore()


class TrackerMetricGraphWidget(QWidget):
    """Single-axis auto-scaled tracker metric plot with multiple traces."""

    def __init__(
        self,
        axis_name: str,
        title: str,
        unit_label: str,
        trace_keys: tuple[str, ...],
        trace_colors: dict[str, QColor],
        trace_labels: dict[str, str],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._axis_name = str(axis_name or "").upper().strip() or "AXIS"
        self._title = str(title or "").strip() or "Metric"
        self._unit_label = str(unit_label or "").strip() or "-"
        self._trace_keys = tuple(trace_keys)
        self._trace_colors = dict(trace_colors)
        self._trace_labels = dict(trace_labels)
        self._samples: list[dict[str, float]] = []
        self._time_window_sec: float = 12.0
        self.setMinimumHeight(180)

    def set_samples(self, samples: list[dict[str, float]]) -> None:
        self._samples = list(samples)
        self.update()

    def reset_view(self) -> None:
        self._time_window_sec = 12.0
        self.update()

    def wheelEvent(self, event: QWheelEvent) -> None:  # type: ignore[override]
        if not self._samples:
            event.ignore()
            return
        delta = event.angleDelta().y()
        if delta == 0:
            event.ignore()
            return
        factor = 0.85 if delta > 0 else 1.18
        self._time_window_sec = max(2.0, min(120.0, self._time_window_sec * factor))
        self.update()
        event.accept()

    def paintEvent(self, event) -> None:  # type: ignore[override]
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.fillRect(self.rect(), QColor("#0b1220"))
        plot_rect = self._plot_rect()
        painter.fillRect(plot_rect, QColor("#101827"))
        painter.setPen(QPen(QColor("#334155"), 1))
        painter.drawRect(plot_rect)

        if not self._samples:
            painter.setPen(QColor("#cbd5e1"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"{self._axis_name}: no metric data yet")
            return

        visible = self._visible_samples()
        if len(visible) < 2:
            painter.setPen(QColor("#cbd5e1"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"{self._axis_name}: waiting for more samples")
            return

        latest = float(self._samples[-1]["timestamp_sec"])
        start_sec = float(visible[0]["timestamp_sec"])
        end_sec = float(visible[-1]["timestamp_sec"])
        if end_sec <= start_sec:
            end_sec = start_sec + 1e-3

        y_min, y_max = self._axis_range(visible, self._trace_keys, floor=0.5)
        self._draw_grid(painter, plot_rect)
        for key in self._trace_keys:
            self._draw_trace(painter, plot_rect, visible, key, start_sec, end_sec, y_min, y_max)
        self._draw_labels(painter, plot_rect, latest, start_sec, end_sec, y_min, y_max)
        self._draw_legend(painter, plot_rect)

    def _plot_rect(self) -> QRect:
        return self.rect().adjusted(62, 28, -12, -34)

    def _visible_samples(self) -> list[dict[str, float]]:
        if not self._samples:
            return []
        latest = float(self._samples[-1]["timestamp_sec"])
        start_sec = latest - self._time_window_sec
        visible = [sample for sample in self._samples if start_sec <= float(sample["timestamp_sec"]) <= latest]
        if len(visible) >= 2:
            return visible
        return self._samples[-min(2, len(self._samples)) :]

    def _axis_range(self, samples: list[dict[str, float]], keys: tuple[str, ...], *, floor: float) -> tuple[float, float]:
        values = [float(sample[key]) for sample in samples for key in keys if key in sample]
        if not values:
            return -1.0, 1.0
        min_val = min(values)
        max_val = max(values)
        spread = max(abs(max_val - min_val), float(floor))
        pad = max(0.1, 0.15 * spread)
        center = 0.5 * (min_val + max_val)
        half = 0.5 * spread + pad
        return center - half, center + half

    def _draw_grid(self, painter: QPainter, plot_rect: QRect) -> None:
        painter.save()
        painter.setPen(QPen(QColor("#1e293b"), 1))
        for idx in range(1, 5):
            x = plot_rect.left() + int((idx / 5.0) * plot_rect.width())
            painter.drawLine(x, plot_rect.top(), x, plot_rect.bottom())
        for idx in range(1, 4):
            y = plot_rect.top() + int((idx / 4.0) * plot_rect.height())
            painter.drawLine(plot_rect.left(), y, plot_rect.right(), y)
        painter.restore()

    def _draw_trace(
        self,
        painter: QPainter,
        plot_rect: QRect,
        samples: list[dict[str, float]],
        key: str,
        start_sec: float,
        end_sec: float,
        min_val: float,
        max_val: float,
    ) -> None:
        path_points: list[QPoint] = []
        span_sec = max(1e-3, end_sec - start_sec)
        span_val = max(1e-6, max_val - min_val)
        for sample in samples:
            if key not in sample:
                continue
            x_frac = (float(sample["timestamp_sec"]) - start_sec) / span_sec
            y_frac = (float(sample[key]) - min_val) / span_val
            x = plot_rect.left() + int(x_frac * plot_rect.width())
            y = plot_rect.bottom() - int(y_frac * plot_rect.height())
            path_points.append(QPoint(x, y))
        if len(path_points) < 2:
            return
        painter.save()
        painter.setPen(QPen(self._trace_colors[key], 2))
        for idx in range(1, len(path_points)):
            painter.drawLine(path_points[idx - 1], path_points[idx])
        painter.restore()

    def _draw_labels(
        self,
        painter: QPainter,
        plot_rect: QRect,
        latest_sec: float,
        start_sec: float,
        end_sec: float,
        min_val: float,
        max_val: float,
    ) -> None:
        painter.save()
        painter.setPen(QColor("#e2e8f0"))
        painter.drawText(12, 18, f"{self._axis_name} {self._title}")
        painter.drawText(plot_rect.left(), 18, f"Value ({self._unit_label})")
        painter.drawText(8, plot_rect.top() + 6, f"{max_val:.2f}")
        painter.drawText(8, plot_rect.bottom(), f"{min_val:.2f}")
        painter.drawText(plot_rect.center().x() - 28, plot_rect.bottom() + 30, "Time (s)")
        span_sec = max(1e-3, end_sec - start_sec)
        for idx in range(6):
            frac = idx / 5.0
            x = plot_rect.left() + int(frac * plot_rect.width())
            sec = start_sec + (frac * span_sec)
            rel = sec - latest_sec
            painter.drawText(x - 18, plot_rect.bottom() + 18, f"{rel:.1f}s")
        painter.restore()

    def _draw_legend(self, painter: QPainter, plot_rect: QRect) -> None:
        painter.save()
        x = plot_rect.left() + 8
        y = plot_rect.top() + 8
        for key in self._trace_keys:
            painter.setPen(QPen(self._trace_colors[key], 2))
            painter.drawLine(x, y, x + 18, y)
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(x + 24, y + 5, self._trace_labels[key])
            y += 18
        painter.restore()


class MainWindow(QMainWindow):
    """
    @class      MainWindow
    @brief      Top-level HMI window for controlling and monitoring the mount.
    @details    The main window coordinates page navigation, status presentation,
                joystick command handling, tracker-driven slew requests, and command
                transmission to the lower-level transport layer. It acts as the UI
                orchestrator for the rest of the application.
    @warning    This class has many responsibilities because it integrates most live
                runtime services. Changes should be made carefully to avoid breaking
                signal flow between controllers and UI panels.
    """
    FIXED_WIDTH = 1280
    FIXED_HEIGHT = 800
    STATUS_FIELD_WIDTH = 245
    PAGE_ORDER = ("CAM", "IMU", "ESI", "DRV", "CTL", "DEBUG")

    def __init__(
        self,
        cfg: AppConfig,
        config_path: Path,
        structs: TelemetryStructs,
        model: DriveStateModel,
        safety_gate: SafetyGate,
        command_builder: CommandBuilder,
        transport: MulticastTransport,
        sim_source: SimTelemetrySource,
        joystick: JoystickController,
        panel_io: PanelIoController,
        tracker_transport: Optional[TrackerTelemetryReceiver],
        camera_transport: Optional[TrackerTelemetryReceiver],
        imu_transport: Optional[ImuMulticastReceiver],
        status_publisher: Optional[WcsStatusMulticastPublisher],
        status_timer: Optional[QTimer],
        event_log: EventLog,
    ) -> None:
        super().__init__()
        self.cfg = cfg
        self._config_path = Path(config_path)
        self._config_last_mtime_ns = self._config_file_mtime_ns()
        self.structs = structs
        self.model = model
        self.safety_gate = safety_gate
        self.command_builder = command_builder
        self.transport = transport
        self.sim_source = sim_source
        self.joystick = joystick
        self.panel_io = panel_io
        self.tracker_transport = tracker_transport
        self.camera_transport = camera_transport
        self.imu_transport = imu_transport
        self.status_publisher = status_publisher
        self.status_timer = status_timer
        self.event_log = event_log

        self.setWindowTitle("WCS Control Console V3")
        self.setWindowFlags(Qt.WindowType.Window | Qt.WindowType.FramelessWindowHint)
        self.setStyleSheet(build_stylesheet(cfg))
        self.setFixedSize(self.FIXED_WIDTH, self.FIXED_HEIGHT)

        self._status = QStatusBar()
        self._status.setObjectName("main_status_bar")
        self.setStatusBar(self._status)
        self._build_status_widgets()

        self._settings = SettingsDialog(cfg, structs, joystick)
        self._settings.settings_applied.connect(self._on_settings_applied)
        self._tracker = TrackerController(cfg)
        self._tracking = TrackingController(cfg)
        self._tracker_feedback_slew_min_interval_ms: int = 20
        self._last_tracker_feedback_slew_ms: int = 0
        self._last_tracker_tx_ms: int = 0
        self._last_tracker_sample_key: Optional[tuple[Any, ...]] = None
        self._tracker_feedback_wait: dict[str, bool] = {"PAN": False, "TILT": False}
        self._tracker_feedback_command_ms: dict[str, Optional[int]] = {"PAN": None, "TILT": None}
        self._tracker_feedback_command_deg: dict[str, Optional[float]] = {"PAN": None, "TILT": None}
        self._tracker_feedback_last_command_ms: dict[str, Optional[int]] = {"PAN": None, "TILT": None}
        self._last_js_sent: dict[str, tuple[str, int]] = {}  # axis -> (last_kind, ms)
        self._event_entries: deque[Event] = deque(maxlen=39)
        self._last_graph_ms: int = 0
        self._prev_graph_stats = None
        self._tracker_last_motion_body: dict[str, Optional[dict[str, Any]]] = {"PAN": None, "TILT": None}
        self._tracker_motion_active: bool = False
        self._jog_dir: dict[str, int] = {"PAN": 0, "TILT": 0}  # -1,0,+1
        self._last_auto_hold_ms: dict[str, int] = {"PAN": 0, "TILT": 0}
        self._jog_limit_margin_deg: float = 0.2
        # Joystick position-control state:
        # - Stick deflection maps directly to an absolute target within drive limits.
        # - A short batch window lets paired pan/tilt updates leave as one combined command.
        # - On stick release, WCS stops issuing position-jog commands. The drive
        #   holds the last target, while WCS updates local bookkeeping to avoid
        #   a target jump on the next stick movement.
        self._js_target_deg: dict[str, Optional[float]] = {"PAN": None, "TILT": None}
        self._js_last_update_s: dict[str, Optional[float]] = {"PAN": None, "TILT": None}  # monotonic seconds
        self._js_last_nonzero: dict[str, bool] = {"PAN": False, "TILT": False}
        self._js_motion_active: dict[str, bool] = {"PAN": False, "TILT": False}
        self._js_last_motion_body: dict[str, Optional[dict[str, Any]]] = {"PAN": None, "TILT": None}
        self._js_need_resync_from_tel: dict[str, bool] = {"PAN": True, "TILT": True}
        self._js_last_sent_target_deg: dict[str, Optional[float]] = {"PAN": None, "TILT": None}
        self._js_send_eps_deg: float = 0.02
        self._js_send_interval_ms: int = 20
        self._js_motion_min_mm_s: float = 1e-3
        self._js_motion_min_mm_s2: float = 1e-3
        self._js_motion_min_speed_frac: float = 0.02
        self._js_axis_raw: dict[str, float] = {"PAN": 0.0, "TILT": 0.0}
        self._js_axis_filtered: dict[str, float] = {"PAN": 0.0, "TILT": 0.0}
        self._js_pending_pos_plans: dict[str, dict] = {}
        self._js_pending_pos_deadline_ms: int = 0
        self._js_combined_window_ms: int = 5
        self._panel_prev_values: dict[int, int] = {}
        self._panel_error_latch: dict[str, Optional[str]] = {"LOCK": None, "UNLOCK": None}
        self._panel_lock_state: Optional[bool] = None
        self._panel_park_active: bool = False
        self._panel_motion_state: dict[str, bool] = {"PAN": False, "TILT": False}
        self._panel_motion_seen_ms: dict[str, int] = {"PAN": 0, "TILT": 0}
        self._panel_motion_last_actual: dict[str, Optional[float]] = {"PAN": None, "TILT": None}
        self._panel_motion_cmd_seen_ms: dict[str, int] = {"PAN": 0, "TILT": 0, "BOTH": 0}
        self._panel_park_cmd_seen_ms: int = 0
        self._panel_led_values: dict[int, int] = {}
        self._last_lock_alert_ms: dict[str, int] = {"PAN": 0, "TILT": 0, "BOTH": 0}
        self._pending_lock_feedback: dict[str, dict[str, Any]] = {}
        self._lock_state_event_seen: dict[str, str] = {"PAN": "", "TILT": ""}

        self._panel_pan = DrivePanel("PAN", cfg, cfg.drive_pan)
        self._panel_tilt = DrivePanel("TILT", cfg, cfg.drive_tilt)
        self._panel_pan.command_requested.connect(self._on_ui_command)
        self._panel_tilt.command_requested.connect(self._on_ui_command)
        self._bite_panel = BitePanel(structs)
        self._page_fields: dict[str, dict[str, QLabel]] = {}
        self._page_notes: dict[str, QLabel] = {}
        self._page_buttons: dict[str, QPushButton] = {}
        self._page_indices: dict[str, int] = {}

        # Status indicators are shown in the status bar; detailed diagnostics come from other panels.

        self._btn_estop = QPushButton("⛔ ESTOP")
        self._btn_estop.setObjectName("danger")
        self._btn_estop.clicked.connect(self._on_estop_pressed)
        self._btn_tracker_debug = QPushButton("Tracker Debug")
        self._btn_tracker_debug.clicked.connect(self._show_tracker_follow_debug_window)
        self._btn_settings = QPushButton("Settings")
        self._btn_settings.clicked.connect(self._settings.show)
        self._drive_health_dialog = DriveHealthDialog(self)
        self._page_stack = QStackedWidget()
        self._deferred_refresh_timer = QTimer(self)
        self._deferred_refresh_timer.setSingleShot(True)
        self._deferred_refresh_timer.setInterval(75)
        self._deferred_refresh_timer.timeout.connect(self._refresh)
        self._panel_sync_timer = QTimer(self)
        self._panel_sync_timer.setInterval(100)
        self._panel_sync_timer.timeout.connect(self._sync_panel_state)

        topbar = QHBoxLayout()
        self._page_selector = self._build_page_selector()
        topbar.addWidget(self._page_selector, 1)
        self._status_strip = self._status_strip_widget()
        topbar.addWidget(self._status_strip, 0, Qt.AlignmentFlag.AlignRight)
        self._sys_bite = self._sys_bite_widget()
        topbar.addWidget(self._sys_bite, 0, Qt.AlignmentFlag.AlignRight)
        topbar.addWidget(self._btn_tracker_debug)
        topbar.addWidget(self._btn_settings)
        topbar.addWidget(self._btn_estop)

        center = QWidget()
        layout = QGridLayout()
        self._main_layout = layout
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setHorizontalSpacing(10)
        layout.setVerticalSpacing(10)
        layout.setColumnStretch(0, 1)
        layout.addLayout(topbar, 0, 0, 1, 2)
        layout.addWidget(self._build_page_stack(), 1, 0, 1, 2)
        layout.setRowStretch(1, 1)
        center.setLayout(layout)
        self.setCentralWidget(center)

        for ev in self.event_log.events():
            self._on_event_added(ev)

        self.model.changed.connect(self._schedule_refresh)
        self.model.axis_feedback_changed.connect(self._on_axis_feedback_changed)
        self.event_log.event_added.connect(self._on_event_added)
        self.joystick.axis_sampled.connect(self._on_joystick_axis_sampled)
        self.joystick.axis_moved.connect(self._on_joystick_axis)
        self.joystick.connected_changed.connect(self._on_joystick_conn)
        self.joystick.button_pressed.connect(self._on_joystick_button_pressed)
        self.panel_io.connection_changed.connect(self._on_panel_conn)
        self.panel_io.state_changed.connect(self._sync_panel_state)

        self._last_lcs_connected: bool = False
        self._status_tracker_mode: str = "OFF"
        self._status_slew_source: str = "NONE"
        self._last_tracker_update_log: Optional[tuple[Any, ...]] = None
        self._last_tx_kind: Optional[str] = None
        self._last_tx_axis: Optional[str] = None
        self._last_tx_ms: int = 0
        self._pending_track_debug: dict[str, dict[str, Any]] = {}
        self._tracker_command_debug: dict[str, dict[str, str]] = {
            "PAN": self._empty_tracker_command_debug_state(),
            "TILT": self._empty_tracker_command_debug_state(),
        }
        self._tracker_command_debug_panels: dict[str, list[dict[str, QLabel]]] = {"PAN": [], "TILT": []}
        self._active_page_name: str = "CTL"
        self._last_tracking_sample: Optional[TrackingInputSample] = None
        self._last_tracking_result = None
        self._last_tracking_update_ms: Optional[int] = None
        self._tracker_follow_idle_reason: str = "No live tracking update yet."
        self._tracker_feedback_interval_ms: dict[str, deque[int]] = {"PAN": deque(maxlen=20), "TILT": deque(maxlen=20)}
        self._tracker_feedback_prev_ms: dict[str, Optional[int]] = {"PAN": None, "TILT": None}
        self._tracker_follow_history: dict[str, deque[dict[str, float]]] = {
            "PAN": deque(maxlen=1200),
            "TILT": deque(maxlen=1200),
        }
        self._panel_sync_timer.start()

        self._build_tracker_follow_debug_dock()
        self._refresh()
        self._set_active_page("CTL")

    def _schedule_refresh(self) -> None:
        if self._deferred_refresh_timer.isActive():
            return
        self._deferred_refresh_timer.start()

    def show_locked(self) -> None:
        screen = self.screen() or QApplication.primaryScreen()
        if screen is not None:
            geo = screen.geometry()
            if geo.width() == self.FIXED_WIDTH and geo.height() == self.FIXED_HEIGHT:
                self.showFullScreen()
                return
            x = geo.x() + max(0, (geo.width() - self.FIXED_WIDTH) // 2)
            y = geo.y() + max(0, (geo.height() - self.FIXED_HEIGHT) // 2)
            self.move(x, y)
        self.show()

    def closeEvent(self, event: QCloseEvent) -> None:  # type: ignore[override]
        self._close_aux_windows()
        super().closeEvent(event)

    def _close_aux_windows(self) -> None:
        for dlg in (
            self._settings,
            self._drive_health_dialog,
            getattr(self._panel_pan, "_advanced_dialog", None),
            getattr(self._panel_tilt, "_advanced_dialog", None),
        ):
            if dlg is None:
                continue
            try:
                dlg.close()
            except Exception:
                continue

    def _tag_tx(self, payload: dict, kind: str, axis: str) -> None:
        meta = payload.get("meta")
        if not isinstance(meta, dict):
            meta = {}
            payload["meta"] = meta
        kind_norm = str(kind or "").upper().strip()
        axis_norm = str(axis or "").upper().strip()
        meta.setdefault("pri_kind", kind_norm)
        meta.setdefault("axis", axis_norm)
        if kind_norm != "POS_JOG":
            self._set_joystick_preview_target(axis_norm, None)
        self._last_tx_kind = kind_norm or None
        self._last_tx_axis = axis_norm or None
        self._last_tx_ms = int(time.time() * 1000)
        slew_source = self._slew_source_from_kind(kind_norm)
        if slew_source is not None:
            self._status_slew_source = slew_source

    def _note_panel_motion_command(self, payload: dict) -> None:
        meta = payload.get("meta")
        if not isinstance(meta, dict):
            return
        kind = str(meta.get("pri_kind") or "").upper().strip()
        axis = str(meta.get("axis") or "").upper().strip()
        now_ms = int(time.time() * 1000)
        motion_kinds = {
            "MOVE",
            "HOME",
            "PARK",
            "TRACK",
            "POS_JOG",
            "STEP",
            "STEP_PLUS",
            "STEP_MINUS",
            "JOG",
            "JOG_PLUS",
            "JOG_MINUS",
        }
        if kind not in motion_kinds:
            return
        if axis not in ("PAN", "TILT", "BOTH"):
            return
        self._panel_motion_cmd_seen_ms[axis] = now_ms
        if kind == "PARK":
            self._panel_park_cmd_seen_ms = now_ms

    def _recent_panel_motion_command(self, axis: str, window_ms: int = 1200) -> bool:
        axis_name = str(axis or "").upper().strip()
        now_ms = int(time.time() * 1000)
        if axis_name in ("PAN", "TILT"):
            axis_seen = int(self._panel_motion_cmd_seen_ms.get(axis_name, 0) or 0)
            both_seen = int(self._panel_motion_cmd_seen_ms.get("BOTH", 0) or 0)
            return ((now_ms - axis_seen) < int(window_ms)) or ((now_ms - both_seen) < int(window_ms))
        return (now_ms - int(self._panel_motion_cmd_seen_ms.get(axis_name, 0) or 0)) < int(window_ms)

    def _lcs_connected(self) -> bool:
        state = (self.model.link_state or "").upper().strip()
        return state not in ("", "LOST")

    def _build_status_widgets(self) -> None:
        self._status.setSizeGripEnabled(False)
        self._status.setContentsMargins(6, 6, 6, 6)
        self._status_system = StatusField("System", width=self.STATUS_FIELD_WIDTH)
        self._status_safety = StatusField("Safety", width=self.STATUS_FIELD_WIDTH)
        self._status_command = StatusField("Command", width=self.STATUS_FIELD_WIDTH)
        self._status_panel_text = StatusField("Panel", width=self.STATUS_FIELD_WIDTH)
        self._status.addWidget(self._status_system)
        self._status.addWidget(self._status_safety)
        self._status.addWidget(self._status_command)
        self._status.addWidget(self._status_panel_text)
        self._badge_link = StatusBadge("L", diameter=26)
        self._badge_link.setToolTip("LCS Link: -")
        self._badge_tracker = StatusBadge("Tr", diameter=26)
        self._badge_tracker.set_state("#b00020", tooltip="Tracker Telemetry: placeholder")
        self._badge_js = StatusBadge("JS", diameter=26)
        self._badge_js.setToolTip("Joystick: -")
        self._badge_panel = StatusBadge("PB", diameter=26)
        self._badge_panel.setToolTip("Panel I/O: -")
        self._clock_label = QLabel("")
        self._clock_label.setObjectName("clock")
        self._set_system_status("STARTUP", good=None)
        self._set_safety_status("SAFE STARTUP", good=None)
        self._set_command_status("IDLE", good=None)
        self._set_panel_status("WAITING", good=None)
        self._status.addPermanentWidget(self._clock_label)
        self._update_clock_label()
        self._last_net_ui_ms = 0
        self._prev_rx_stats = None

    def _set_status_field(self, field: StatusField, text: str, *, good: bool | None, tooltip: str | None = None) -> None:
        tone = "neutral" if good is None else ("good" if good else "error")
        field.set_status(text, tone=tone, tooltip=tooltip)

    def _set_system_status(self, text: str, *, good: bool | None, tooltip: str | None = None) -> None:
        self._set_status_field(self._status_system, text, good=good, tooltip=tooltip)

    def _set_safety_status(self, text: str, *, good: bool | None, tooltip: str | None = None) -> None:
        self._set_status_field(self._status_safety, text, good=good, tooltip=tooltip)

    def _set_command_status(self, text: str, *, good: bool | None, tooltip: str | None = None) -> None:
        self._set_status_field(self._status_command, text, good=good, tooltip=tooltip)

    def _set_panel_status(self, text: str, *, good: bool | None, tooltip: str | None = None) -> None:
        self._set_status_field(self._status_panel_text, text, good=good, tooltip=tooltip)

    def _event_box(self) -> QGroupBox:
        box = QGroupBox("Event Log")

        filter_row = QHBoxLayout()
        filter_row.setContentsMargins(0, 0, 0, 0)
        filter_row.setSpacing(10)
        filter_row.addWidget(QLabel("Levels"))
        self._debug_filter_error = QCheckBox("ERROR")
        self._debug_filter_warn = QCheckBox("WARN")
        self._debug_filter_info = QCheckBox("INFO")
        for checkbox in (self._debug_filter_error, self._debug_filter_warn, self._debug_filter_info):
            checkbox.setChecked(True)
            checkbox.toggled.connect(self._refresh_event_view)
            filter_row.addWidget(checkbox)
        filter_row.addStretch(1)

        self._events = QPlainTextEdit()
        self._events.setReadOnly(True)
        self._events.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self._events.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse | Qt.TextInteractionFlag.TextSelectableByKeyboard
        )

        right = QWidget()
        rlay = QVBoxLayout()
        rlay.setContentsMargins(0, 0, 0, 0)
        rlay.setSpacing(6)
        lab = QLabel("Network")
        lab.setObjectName("mono")
        self._net_graph = NetworkGraph(max_seconds=30.0)
        rlay.addWidget(lab, 0)
        rlay.addWidget(self._net_graph, 1)
        right.setLayout(rlay)

        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._events)
        split.addWidget(right)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)

        lay = QVBoxLayout()
        lay.addLayout(filter_row)
        lay.addWidget(split)
        box.setLayout(lay)
        return box

    def _refresh_event_view(self) -> None:
        allowed_levels = set()
        if getattr(self, "_debug_filter_error", None) is not None and self._debug_filter_error.isChecked():
            allowed_levels.add("ERROR")
        if getattr(self, "_debug_filter_warn", None) is not None and self._debug_filter_warn.isChecked():
            allowed_levels.add("WARN")
        if getattr(self, "_debug_filter_info", None) is not None and self._debug_filter_info.isChecked():
            allowed_levels.add("INFO")

        lines = []
        for ev in self._event_entries:
            level = str(getattr(ev, "level", "") or "").upper()
            if level not in allowed_levels:
                continue
            lines.append(f"{ev.ts:%H:%M:%S} {ev.level}: {ev.message}")
        self._events.setPlainText("\n".join(lines))

    def _build_page_selector(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)

        self._page_button_group = QButtonGroup(self)
        self._page_button_group.setExclusive(True)
        for name in self.PAGE_ORDER:
            btn = QPushButton(name)
            btn.setCheckable(True)
            btn.setMinimumHeight(68)
            btn.setMinimumWidth(96)
            btn.clicked.connect(lambda _checked=False, page=name: self._set_active_page(page))
            self._page_button_group.addButton(btn)
            self._page_buttons[name] = btn
            lay.addWidget(btn)

        w.setLayout(lay)
        return w

    def _build_page_stack(self) -> QStackedWidget:
        self._page_indices = {}
        for name, page in (
            ("CAM", self._build_cam_page()),
            ("IMU", self._build_imu_page()),
            ("ESI", self._build_esi_page()),
            ("DRV", self._build_drv_page()),
            ("CTL", self._build_ctl_page()),
            ("DEBUG", self._build_debug_page()),
        ):
            self._page_indices[name] = self._page_stack.addWidget(page)
        return self._page_stack

    def _build_debug_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        note = QLabel(
            "Tracker Follow Debug is docked below this page. Drag its title bar to detach it for live observation."
        )
        note.setWordWrap(True)
        lay.addWidget(note)
        lay.addWidget(self._event_box())
        page.setLayout(lay)
        return page

    def _build_tracker_follow_debug_dock(self) -> None:
        self._tracker_follow_summary = QLabel("No live tracking sample yet.")
        self._tracker_follow_summary.setWordWrap(True)
        self._tracker_follow_reason = QLineEdit()
        self._tracker_follow_reason.setReadOnly(True)
        self._tracker_follow_reason.setMinimumWidth(420)
        self._tracker_follow_reason.setStyleSheet(
            "background: #1f2937; color: #f8fafc; border: 1px solid #475569; border-radius: 6px; padding: 4px 8px;"
        )
        self._tracker_follow_advisory = QLabel(
            "Bench diagnosis only: temporarily disable require_feedback_advance if you need to prove feedback gating is the source of pulsed motion."
        )
        self._tracker_follow_advisory.setWordWrap(True)

        axis_split = QSplitter(Qt.Orientation.Horizontal)
        pan_box = QGroupBox("PAN Follow Debug")
        pan_layout = QVBoxLayout()
        self._tracker_follow_pan_fields = self._build_tracker_follow_axis_grid("PAN")
        pan_layout.addWidget(self._tracker_follow_pan_fields["container"])
        pan_box.setLayout(pan_layout)
        tilt_box = QGroupBox("TILT Follow Debug")
        tilt_layout = QVBoxLayout()
        self._tracker_follow_tilt_fields = self._build_tracker_follow_axis_grid("TILT")
        tilt_layout.addWidget(self._tracker_follow_tilt_fields["container"])
        tilt_box.setLayout(tilt_layout)
        axis_split.addWidget(pan_box)
        axis_split.addWidget(tilt_box)
        axis_split.setStretchFactor(0, 1)
        axis_split.setStretchFactor(1, 1)

        gates_page = QWidget()
        gates_layout = QVBoxLayout()
        gates_layout.setContentsMargins(6, 6, 6, 6)
        gates_layout.setSpacing(8)
        gates_layout.addWidget(axis_split, 1)
        gates_page.setLayout(gates_layout)

        self._tracker_pan_graph = TrackerAxisGraphWidget("PAN")
        self._tracker_tilt_graph = TrackerAxisGraphWidget("TILT")
        export_button = QPushButton("Export PNG")
        export_button.clicked.connect(self._export_tracker_graphs_png)
        reset_zoom_button = QPushButton("Reset Zoom")
        reset_zoom_button.clicked.connect(self._reset_tracker_graph_zoom)
        clear_data_button = QPushButton("Clear Data")
        clear_data_button.clicked.connect(self._clear_tracker_graph_data)
        graph_toolbar = QHBoxLayout()
        graph_toolbar.addWidget(QLabel("Auto-scaled live view. Wheel to zoom time window."))
        graph_toolbar.addStretch(1)
        graph_toolbar.addWidget(clear_data_button)
        graph_toolbar.addWidget(reset_zoom_button)
        graph_toolbar.addWidget(export_button)
        graphs_page = QWidget()
        graphs_layout = QVBoxLayout()
        graphs_layout.setContentsMargins(6, 6, 6, 6)
        graphs_layout.setSpacing(8)
        graphs_layout.addLayout(graph_toolbar)
        graphs_layout.addWidget(self._tracker_pan_graph, 1)
        graphs_layout.addWidget(self._tracker_tilt_graph, 1)
        graphs_page.setLayout(graphs_layout)

        dynamics_page = QWidget()
        dynamics_layout = QVBoxLayout()
        dynamics_layout.setContentsMargins(6, 6, 6, 6)
        dynamics_layout.setSpacing(8)
        dynamics_layout.addWidget(QLabel("Independent auto-scaled plots for actual vs commanded drive dynamics."))
        dynamics_split = QSplitter(Qt.Orientation.Horizontal)
        dynamics_split.addWidget(self._build_tracker_dynamics_axis_box("PAN"))
        dynamics_split.addWidget(self._build_tracker_dynamics_axis_box("TILT"))
        dynamics_split.setStretchFactor(0, 1)
        dynamics_split.setStretchFactor(1, 1)
        dynamics_layout.addWidget(dynamics_split, 1)
        dynamics_page.setLayout(dynamics_layout)

        command_debug_page = self._build_tracker_command_debug_tab()

        self._tracker_follow_tabs = QTabWidget()
        self._tracker_follow_tabs.addTab(gates_page, "Gate Status")
        self._tracker_follow_tabs.addTab(command_debug_page, "Command Debug")
        self._tracker_follow_tabs.addTab(graphs_page, "Drive Graphs")
        self._tracker_follow_tabs.addTab(dynamics_page, "Drive Dynamics")

        body = QWidget()
        body_layout = QVBoxLayout()
        body_layout.setContentsMargins(6, 6, 6, 6)
        body_layout.setSpacing(8)
        body_layout.addWidget(self._tracker_follow_summary)
        body_layout.addWidget(self._tracker_follow_reason)
        body_layout.addWidget(self._tracker_follow_tabs, 1)
        body_layout.addWidget(self._tracker_follow_advisory)
        body.setLayout(body_layout)

        self._tracker_follow_dock = QDockWidget("Tracker Follow Debug", self)
        self._tracker_follow_dock.setObjectName("tracker_follow_debug_dock")
        self._tracker_follow_dock.setAllowedAreas(
            Qt.DockWidgetArea.BottomDockWidgetArea | Qt.DockWidgetArea.LeftDockWidgetArea | Qt.DockWidgetArea.RightDockWidgetArea
        )
        self._tracker_follow_dock.setFeatures(
            QDockWidget.DockWidgetFeature.DockWidgetMovable
            | QDockWidget.DockWidgetFeature.DockWidgetFloatable
            | QDockWidget.DockWidgetFeature.DockWidgetClosable
        )
        self._tracker_follow_dock.setWidget(body)
        self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, self._tracker_follow_dock)
        self._tracker_follow_dock.setMinimumSize(1100, 520)
        self._tracker_follow_dock.hide()

    def _reset_tracker_graph_zoom(self) -> None:
        for widget in (
            getattr(self, "_tracker_pan_graph", None),
            getattr(self, "_tracker_tilt_graph", None),
            getattr(self, "_tracker_pan_velocity_graph", None),
            getattr(self, "_tracker_pan_accel_graph", None),
            getattr(self, "_tracker_pan_jerk_graph", None),
            getattr(self, "_tracker_tilt_velocity_graph", None),
            getattr(self, "_tracker_tilt_accel_graph", None),
            getattr(self, "_tracker_tilt_jerk_graph", None),
        ):
            if isinstance(widget, (TrackerAxisGraphWidget, TrackerMetricGraphWidget)):
                widget.reset_view()

    def _export_tracker_graphs_png(self) -> None:
        if not hasattr(self, "_tracker_follow_tabs"):
            return
        current_index = self._tracker_follow_tabs.currentIndex()
        current_label = self._tracker_follow_tabs.tabText(current_index).strip().lower().replace(" ", "_")
        target = self._tracker_follow_tabs.currentWidget()
        if target is None:
            return
        default_name = f"tracker_{current_label}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png"
        path, _selected = QFileDialog.getSaveFileName(self, "Export Tracker Charts", default_name, "PNG Files (*.png)")
        if not path:
            return
        pixmap = target.grab()
        if pixmap.save(path, "PNG"):
            self._set_command_status(f"Tracker chart exported to {path}", good=True, tooltip=path)
        else:
            self._set_command_status("Tracker chart export failed", good=False, tooltip=path)

    def _clear_tracker_graph_data(self) -> None:
        self._tracker_follow_history = {
            "PAN": deque(maxlen=1200),
            "TILT": deque(maxlen=1200),
        }
        self._refresh_tracker_follow_graphs()
        self._set_command_status("Tracker graph history cleared", good=True, tooltip="Tracker graph history cleared")

    def _build_tracker_dynamics_axis_box(self, axis: str) -> QWidget:
        axis_name = str(axis or "").upper().strip()
        traces = ("actual", "commanded")
        colors = {"actual": QColor("#22c55e"), "commanded": QColor("#38bdf8")}
        labels = {"actual": "Actual", "commanded": "Commanded"}

        velocity_graph = TrackerMetricGraphWidget(
            axis_name,
            "Velocity",
            "deg/s",
            tuple(f"{key}_velocity_deg_s" for key in traces),
            {f"{key}_velocity_deg_s": colors[key] for key in traces},
            {f"{key}_velocity_deg_s": labels[key] for key in traces},
        )
        accel_graph = TrackerMetricGraphWidget(
            axis_name,
            "Acceleration",
            "deg/s^2",
            tuple(f"{key}_accel_deg_s2" for key in traces),
            {f"{key}_accel_deg_s2": colors[key] for key in traces},
            {f"{key}_accel_deg_s2": labels[key] for key in traces},
        )
        jerk_graph = TrackerMetricGraphWidget(
            axis_name,
            "Jerk",
            "deg/s^3",
            ("actual_jerk_deg_s3",),
            {"actual_jerk_deg_s3": colors["actual"]},
            {"actual_jerk_deg_s3": labels["actual"]},
        )

        if axis_name == "PAN":
            self._tracker_pan_velocity_graph = velocity_graph
            self._tracker_pan_accel_graph = accel_graph
            self._tracker_pan_jerk_graph = jerk_graph
        else:
            self._tracker_tilt_velocity_graph = velocity_graph
            self._tracker_tilt_accel_graph = accel_graph
            self._tracker_tilt_jerk_graph = jerk_graph

        box = QGroupBox(f"{axis_name} Drive Dynamics")
        layout = QVBoxLayout()
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)
        layout.addWidget(velocity_graph)
        layout.addWidget(accel_graph)
        layout.addWidget(jerk_graph)
        box.setLayout(layout)
        return box

    def _build_tracker_follow_axis_grid(self, axis: str) -> dict[str, Any]:
        container = QWidget()
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        fields: dict[str, QLineEdit] = {}
        for row, (key, label_text) in enumerate(_TRACKER_DEBUG_FIELD_ORDER):
            label = QLabel(label_text)
            value = QLineEdit("-")
            value.setReadOnly(True)
            value.setMinimumWidth(250)
            value.setStyleSheet(
                "background: #1f2937; color: #f8fafc; border: 1px solid #475569; border-radius: 6px; padding: 3px 6px;"
            )
            grid.addWidget(label, row, 0)
            grid.addWidget(value, row, 1)
            fields[key] = value
        container.setLayout(grid)
        fields["container"] = container
        return fields

    @staticmethod
    def _empty_tracker_command_debug_state() -> dict[str, str]:
        return {key: "-" for key, _label in _TRACKER_COMMAND_DEBUG_FIELD_ORDER}

    def _build_tracker_command_debug_grid(self, axis: str) -> dict[str, Any]:
        container = QWidget()
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        fields: dict[str, QLabel] = {}
        for row, (key, label_text) in enumerate(_TRACKER_COMMAND_DEBUG_FIELD_ORDER):
            label = QLabel(label_text)
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            value.setWordWrap(True)
            value.setMinimumWidth(260)
            grid.addWidget(label, row, 0)
            grid.addWidget(value, row, 1)
            fields[key] = value
        container.setLayout(grid)
        fields["container"] = container
        return fields

    def _build_tracker_command_debug_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout()
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)
        note = QLabel("Latest tracker command and drive acknowledgement state, split by axis.")
        note.setWordWrap(True)
        layout.addWidget(note)

        split = QSplitter(Qt.Orientation.Horizontal)
        pan_box = QGroupBox("PAN Command Debug")
        pan_layout = QVBoxLayout()
        pan_fields = self._build_tracker_command_debug_grid("PAN")
        self._tracker_command_debug_panels["PAN"].append(pan_fields)
        pan_layout.addWidget(pan_fields["container"])
        pan_box.setLayout(pan_layout)

        tilt_box = QGroupBox("TILT Command Debug")
        tilt_layout = QVBoxLayout()
        tilt_fields = self._build_tracker_command_debug_grid("TILT")
        self._tracker_command_debug_panels["TILT"].append(tilt_fields)
        tilt_layout.addWidget(tilt_fields["container"])
        tilt_box.setLayout(tilt_layout)

        split.addWidget(pan_box)
        split.addWidget(tilt_box)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 1)
        layout.addWidget(split, 1)
        page.setLayout(layout)
        return page

    def _refresh_tracker_command_debug_panel(self) -> None:
        for axis_name in ("PAN", "TILT"):
            state = self._tracker_command_debug.get(axis_name, {})
            for fields in self._tracker_command_debug_panels.get(axis_name, []):
                for key, _label in _TRACKER_COMMAND_DEBUG_FIELD_ORDER:
                    widget = fields.get(key)
                    if isinstance(widget, QLabel):
                        widget.setText(str(state.get(key, "-")))

    def _set_tracker_debug_field(self, fields: dict[str, Any], key: str, text: str, *, gating: bool | None) -> None:
        widget = fields.get(key)
        if not isinstance(widget, QLineEdit):
            return
        widget.setText(str(text))
        if gating is None:
            widget.setStyleSheet(
                "background: #1f2937; color: #f8fafc; border: 1px solid #475569; border-radius: 6px; padding: 3px 6px;"
            )
        elif gating:
            widget.setStyleSheet(
                "background: #4c1520; color: #ffb4be; border: 1px solid #ef4444; border-radius: 6px; padding: 3px 6px;"
            )
        else:
            widget.setStyleSheet(
                "background: #0b3b22; color: #b8f5c8; border: 1px solid #22c55e; border-radius: 6px; padding: 3px 6px;"
            )

    def _build_ctl_page(self) -> QWidget:
        page = QWidget()
        lay = QGridLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setHorizontalSpacing(10)
        lay.setVerticalSpacing(10)
        lay.setColumnStretch(0, 1)
        lay.setColumnStretch(1, 1)
        lay.addWidget(self._panel_pan, 0, 0)
        lay.addWidget(self._panel_tilt, 0, 1)
        page.setLayout(lay)
        return page

    def _build_drv_page(self) -> QWidget:
        page = QWidget()
        root = QGridLayout()
        root.setContentsMargins(0, 0, 0, 0)
        root.setHorizontalSpacing(10)
        root.setVerticalSpacing(10)

        summary = self._build_summary_page(
            "DRV",
            "Drive health and fault status for both axes.",
            (
                ("pan_telemetry", "PAN Telemetry"),
                ("pan_drive", "PAN Drive"),
                ("pan_enabled", "PAN Enabled"),
                ("pan_system_ok", "PAN System OK"),
                ("pan_actual", "PAN Actual"),
                ("pan_current", "PAN Motor Current"),
                ("tilt_telemetry", "TILT Telemetry"),
                ("tilt_drive", "TILT Drive"),
                ("tilt_enabled", "TILT Enabled"),
                ("tilt_system_ok", "TILT System OK"),
                ("tilt_actual", "TILT Actual"),
                ("tilt_current", "TILT Motor Current"),
            ),
        )

        root.addWidget(summary, 0, 0)
        root.addWidget(self._bite_panel, 0, 1)
        root.setColumnStretch(0, 3)
        root.setColumnStretch(1, 4)
        page.setLayout(root)
        return page

    def _build_cam_page(self) -> QWidget:
        page = QWidget()
        root = QGridLayout()
        root.setContentsMargins(0, 0, 0, 0)
        root.setHorizontalSpacing(10)
        root.setVerticalSpacing(10)

        cam_common, common_fields = self._build_field_box(
            "Camera Channels",
            (
                ("day_ret", "Day Reticle"),
                ("day_fov", "Day FOV"),
                ("low_light_ret", "Low Light Reticle"),
                ("low_light_fov", "Low Light FOV"),
                ("thermal_ret", "Thermal Reticle"),
                ("thermal_fov", "Thermal FOV"),
                ("thermal_nuc", "Thermal NUC"),
                ("lrf_range", "LRF Range"),
            ),
        )
        cam_tracker, tracker_fields = self._build_field_box(
            "Tracker",
            (
                ("seq", "Seq"),
                ("camera_id", "Camera ID"),
                ("track_cam_id", "Track Cam ID"),
                ("tracker_enable_mode", "Enable Mode"),
                ("track_mode", "Track Mode"),
                ("track_type", "Track Type"),
                ("detection_mode", "Detection Mode"),
                ("tracker_ret", "Tracker Reticle"),
                ("tracker_bb", "Bounding Box"),
                ("tracker_pan_err", "Pan Error"),
                ("tracker_tilt_err", "Tilt Error"),
                ("tracker_version", "Version"),
            ),
        )
        cam_system, system_fields = self._build_field_box(
            "System State",
            (
                ("tracker_slew_status", "Tracker Slew Status"),
                ("tracker_link", "Tracker Link"),
                ("sys_temp", "System Temp"),
                ("gps", "GPS"),
                ("altitude", "Altitude"),
                ("power_day", "Day Power"),
                ("power_plcb", "PLCB Power"),
                ("power_thermal", "Thermal Power"),
                ("power_lrf", "LRF Power"),
                ("power_overall", "Overall Power"),
            ),
        )
        cam_safety, safety_fields = self._build_field_box(
            "Safety Gate",
            (
                ("safety_overall", "Overall"),
                ("safety_pan", "PAN"),
                ("safety_tilt", "TILT"),
            ),
        )
        cam_soft_controls = self._build_soft_button_box(
            "Camera Soft Buttons",
            ("DAY", "LOW-LIGHT", "THERMAL", "DROP", "LRF"),
            columns=3,
        )
        root.addWidget(cam_common, 0, 0)
        root.addWidget(cam_tracker, 0, 1)
        root.addWidget(cam_system, 1, 0, 1, 2)
        root.addWidget(cam_safety, 2, 0)
        root.addWidget(cam_soft_controls, 2, 1)
        root.setColumnStretch(0, 1)
        root.setColumnStretch(1, 1)
        root.setRowStretch(3, 1)

        page.setLayout(root)
        fields = {}
        fields.update(common_fields)
        fields.update(tracker_fields)
        fields.update(system_fields)
        fields.update(safety_fields)
        self._page_fields["CAM"] = fields
        return page

    def _build_imu_page(self) -> QWidget:
        page = QWidget()
        root = QGridLayout()
        root.setContentsMargins(0, 0, 0, 0)
        root.setHorizontalSpacing(10)
        root.setVerticalSpacing(10)

        nav_box, nav_fields = self._build_field_box(
            "Navigation",
            (
                ("imu_link", "IMU Link"),
                ("imu_time", "Timestamp"),
                ("imu_roll", "Roll"),
                ("imu_pitch", "Pitch"),
                ("imu_heading", "Heading"),
                ("imu_vned", "VNED"),
                ("imu_wgs84", "WGS84"),
                ("imu_ins", "INS Status"),
                ("imu_hw", "HW Status"),
            ),
        )
        sens_box, sens_fields = self._build_field_box(
            "Sensors",
            (
                ("imu_temp", "Device Temp"),
                ("imu_ang_rate", "Angular Rate"),
                ("imu_accel", "Acceleration"),
                ("imu_mag", "Magnetic Field"),
                ("imu_euler_rate", "Euler Rate"),
                ("imu_baro_p", "Pressure"),
                ("imu_baro_t", "Baro Temp"),
                ("imu_baro_alt", "Baro Alt"),
            ),
        )
        gps_box, gps_fields = self._build_field_box(
            "GPS And Device",
            (
                ("imu_gps_time", "GPS Timestamp"),
                ("imu_gps_wgs84", "GPS WGS84"),
                ("imu_gps_dop", "GPS DOP"),
                ("imu_gps_status", "GPS Status"),
                ("imu_pure_angles", "PURE_INS Angles"),
                ("imu_pure_vel", "PURE_INS Velocity"),
                ("imu_pure_pos", "PURE_INS Position"),
                ("imu_quat", "Quaternion"),
                ("imu_ecef", "ECEF"),
                ("imu_dev_model", "Model"),
                ("imu_dev_serial", "Serial"),
                ("imu_dev_versions", "HW / FW"),
            ),
        )

        root.addWidget(nav_box, 0, 0)
        root.addWidget(sens_box, 0, 1)
        root.addWidget(gps_box, 1, 0, 1, 2)
        root.setColumnStretch(0, 1)
        root.setColumnStretch(1, 1)
        root.setRowStretch(2, 1)

        page.setLayout(root)
        fields = {}
        fields.update(nav_fields)
        fields.update(sens_fields)
        fields.update(gps_fields)
        self._page_fields["IMU"] = fields
        return page

    def _build_esi_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(
            self._build_soft_button_box(
                "CCE",
                ("COMBAT", "BCU", "RESET", "LEBO"),
                columns=2,
            )
        )
        lay.addStretch(1)
        page.setLayout(lay)
        return page

    def _build_blank_page(self, page_name: str) -> QWidget:
        box = QGroupBox(page_name)
        grid = QGridLayout()
        msg = QLabel("")
        msg.setMinimumHeight(420)
        grid.addWidget(msg, 0, 0)
        box.setLayout(grid)

        page = QWidget()
        lay = QVBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(box)
        page.setLayout(lay)
        return page

    def _build_soft_button_box(self, title: str, button_labels: tuple[str, ...], *, columns: int = 2) -> QGroupBox:
        box = QGroupBox(title)
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)
        for idx, label in enumerate(button_labels):
            button = QPushButton(str(label))
            button.setMinimumHeight(44)
            button.setAutoDefault(False)
            button.pressed.connect(lambda key=label: self._set_soft_panel_button_state(key, True))
            button.released.connect(lambda key=label: self._set_soft_panel_button_state(key, False))
            row = idx // max(1, int(columns))
            col = idx % max(1, int(columns))
            grid.addWidget(button, row, col)
        box.setLayout(grid)
        return box

    def _set_soft_panel_button_state(self, button_label: str, pressed: bool) -> None:
        button_def = _SOFT_PANEL_BUTTONS.get(str(button_label or "").upper().strip())
        if button_def is None:
            return
        input_name, panel_id, section = button_def
        self.panel_io.publish_input_state(panel_id, input_name, 1 if pressed else 0, section=section)

    def _build_field_box(self, title: str, rows: tuple[tuple[str, str], ...]) -> tuple[QGroupBox, dict[str, QLabel]]:
        box = QGroupBox(title)
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(10)
        fields: dict[str, QLabel] = {}
        for idx, (key, label_text) in enumerate(rows):
            row = idx // 2
            col = (idx % 2) * 2
            label = QLabel(label_text)
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            value.setWordWrap(True)
            grid.addWidget(label, row, col)
            grid.addWidget(value, row, col + 1)
            fields[key] = value
        box.setLayout(grid)
        return box, fields

    def _build_summary_page(self, page_name: str, note: str, rows: tuple[tuple[str, str], ...]) -> QWidget:
        box = QGroupBox(f"{page_name} STATUS")
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(10)
        fields: dict[str, QLabel] = {}
        for idx, (key, title) in enumerate(rows):
            row = idx // 2
            col = (idx % 2) * 2
            label = QLabel(title)
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            value.setWordWrap(True)
            grid.addWidget(label, row, col)
            grid.addWidget(value, row, col + 1)
            fields[key] = value
        note_label = QLabel(note)
        note_label.setWordWrap(True)
        grid.addWidget(note_label, (len(rows) + 1) // 2, 0, 1, 4)
        box.setLayout(grid)
        page = QWidget()
        lay = QVBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(box)
        lay.addStretch(1)
        page.setLayout(lay)
        self._page_fields[page_name] = fields
        self._page_notes[page_name] = note_label
        return page

    def _set_active_page(self, page: str) -> None:
        page_name = str(page or "").upper().strip()
        index = self._page_indices.get(page_name)
        if index is None:
            return
        self._active_page_name = page_name
        self._page_stack.setCurrentIndex(index)
        for name, btn in self._page_buttons.items():
            btn.setChecked(name == page_name)
        self._sync_tracker_follow_debug_dock()

    def _sys_bite_widget(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        self._badge_pan_bite = StatusBadge("P", diameter=22)
        self._badge_tilt_bite = StatusBadge("T", diameter=22)
        lay.addWidget(self._badge_pan_bite)
        lay.addWidget(self._badge_tilt_bite)
        w.setLayout(lay)
        return w

    def _status_strip_widget(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        lay.addWidget(self._badge_link)
        lay.addWidget(self._badge_tracker)
        lay.addWidget(self._badge_js)
        lay.addWidget(self._badge_panel)
        w.setLayout(lay)
        return w

    def _joystick_deadband(self, axis: str) -> float:
        axis_cfg = self.cfg.joystick_pan if str(axis).upper().strip() == "PAN" else self.cfg.joystick_tilt
        return max(0.0, min(0.95, float(getattr(axis_cfg, "deadband", 0.0))))

    def _update_joystick_feedback_widgets(self, axis: str) -> None:
        axis_name = str(axis).upper().strip()
        panel = self._panel_pan if axis_name == "PAN" else self._panel_tilt
        panel.set_joystick_state(
            self._js_axis_raw.get(axis_name, 0.0),
            self._js_axis_filtered.get(axis_name, 0.0),
            self._joystick_deadband(axis_name),
        )

    def _set_joystick_preview_target(self, axis: str, target_deg: Optional[float]) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name in ("PAN", "BOTH"):
            self._panel_pan.set_preview_target_deg(target_deg)
        if axis_name in ("TILT", "BOTH"):
            self._panel_tilt.set_preview_target_deg(target_deg)

    def on_heartbeat(self) -> None:
        self._maybe_reload_tuning_config()
        self._update_clock_label()
        self._update_net_graph()

    def _config_file_mtime_ns(self) -> int:
        try:
            return int(self._config_path.stat().st_mtime_ns)
        except OSError:
            return 0

    @staticmethod
    def _transport_reload_signature(cfg: AppConfig) -> tuple:
        transport = cfg.transport
        command_tcp = cfg.command_tcp
        return (
            str(transport.group_addr),
            int(transport.port),
            str(transport.iface),
            bool(transport.loopback),
            int(transport.staleness_ms),
            int(transport.recvbuf_bytes),
            bool(transport.drop_stale),
            bool(transport.drop_out_of_order),
            bool(command_tcp.enabled),
            str(command_tcp.lcu_ip),
            int(command_tcp.lcu_port),
            str(command_tcp.bind_ip),
            int(command_tcp.connect_timeout_ms),
            int(command_tcp.reconnect_delay_ms),
        )

    @staticmethod
    def _joystick_reload_signature(cfg: AppConfig) -> tuple:
        joystick = cfg.joystick
        pan = cfg.joystick_pan
        tilt = cfg.joystick_tilt
        button_map = tuple(sorted((int(k), str(v)) for k, v in cfg.joystick_buttons.items()))
        return (
            bool(joystick.enabled),
            int(joystick.poll_hz),
            int(joystick.device_index),
            str(joystick.joystick_type),
            str(joystick.multicast_group_addr),
            int(joystick.multicast_port),
            str(joystick.multicast_iface),
            bool(joystick.multicast_loopback),
            int(joystick.multicast_staleness_ms),
            int(pan.axis_index),
            bool(pan.invert),
            float(pan.deadband),
            float(pan.velocity),
            float(pan.accel),
            float(pan.decel),
            int(tilt.axis_index),
            bool(tilt.invert),
            float(tilt.deadband),
            float(tilt.velocity),
            float(tilt.accel),
            float(tilt.decel),
            button_map,
        )

    @staticmethod
    def _panel_io_reload_signature(cfg: AppConfig) -> tuple:
        panel = cfg.panel_io
        return (
            bool(panel.enabled),
            str(panel.group_addr),
            int(panel.port),
            str(panel.iface),
            bool(panel.loopback),
            int(panel.staleness_ms),
        )

    @staticmethod
    def _tracker_rx_reload_signature(section: object, transport: object) -> tuple:
        return (
            bool(getattr(section, "enabled", False)),
            str(getattr(section, "group_addr", "")),
            int(getattr(section, "port", 0)),
            str(getattr(section, "iface", "")),
            bool(getattr(section, "loopback", False)),
            int(getattr(section, "staleness_ms", 0)),
            str(getattr(section, "root_topic", "")),
            str(getattr(transport, "iface", "")),
        )

    @staticmethod
    def _wcs_status_reload_signature(cfg: AppConfig) -> tuple:
        status = cfg.wcs_status_multicast
        return (
            bool(status.enabled),
            str(status.group_addr),
            int(status.port),
            str(status.iface),
            bool(status.loopback),
            int(status.ttl),
            int(status.cadence_ms),
            int(status.topic_id),
            str(status.source),
            str(status.instance),
        )

    def _maybe_reload_tuning_config(self) -> None:
        current_mtime_ns = self._config_file_mtime_ns()
        if current_mtime_ns <= 0 or current_mtime_ns == self._config_last_mtime_ns:
            return
        try:
            reloaded = AppConfig.load(str(self._config_path))
            prev_transport = self._transport_reload_signature(self.cfg)
            prev_joystick = self._joystick_reload_signature(self.cfg)
            prev_panel_io = self._panel_io_reload_signature(self.cfg)
            prev_tracker = self._tracker_rx_reload_signature(self.cfg.tracker_telemetry, self.cfg.transport)
            prev_camera = self._tracker_rx_reload_signature(self.cfg.camera_telemetry, self.cfg.transport)
            prev_imu = self._tracker_rx_reload_signature(self.cfg.imu_telemetry, self.cfg.transport)
            prev_status = self._wcs_status_reload_signature(self.cfg)
            prev_sim = bool(self.cfg.app.simulated_telemetry)

            # Preserve object identity for existing references without exposing
            # a transient empty config to worker threads.
            self.cfg.__dict__.update(deepcopy(reloaded.__dict__))

            if self.tracker_transport is not None:
                self.tracker_transport.reload_config(self.cfg.tracker_telemetry, self.cfg.transport)
            if self.camera_transport is not None:
                self.camera_transport.reload_config(self.cfg.camera_telemetry, self.cfg.transport)
            if self.imu_transport is not None:
                self.imu_transport.reload_config(self.cfg.imu_telemetry, self.cfg.transport)
            self.panel_io.reload_config(self.cfg.panel_io)

            self._config_last_mtime_ns = current_mtime_ns
            self._on_settings_applied(
                {
                    "config_file_reload": True,
                    "transport_restart_required": prev_transport != self._transport_reload_signature(self.cfg),
                    "joystick_restart_required": prev_joystick != self._joystick_reload_signature(self.cfg),
                    "panel_io_restart_required": prev_panel_io != self._panel_io_reload_signature(self.cfg),
                    "tracker_transport_restart_required": prev_tracker
                    != self._tracker_rx_reload_signature(self.cfg.tracker_telemetry, self.cfg.transport),
                    "camera_transport_restart_required": prev_camera
                    != self._tracker_rx_reload_signature(self.cfg.camera_telemetry, self.cfg.transport),
                    "imu_transport_restart_required": prev_imu
                    != self._tracker_rx_reload_signature(self.cfg.imu_telemetry, self.cfg.transport),
                    "wcs_status_restart_required": prev_status != self._wcs_status_reload_signature(self.cfg),
                    "sim_changed": prev_sim != bool(self.cfg.app.simulated_telemetry),
                }
            )
            detail = f"Reloaded tuning from {self._config_path.name}"
            self._set_command_status("CONFIG RELOADED", good=True, tooltip=detail)
            log.info("%s", detail)
        except Exception:
            log.exception("Config hot reload failed: %s", self._config_path)

    def on_control_tick(self) -> None:
        self.model.tick()
        # Keep joystick integrator targets aligned with telemetry when link returns.
        self._maybe_resync_js_target_from_telemetry("PAN", self.model.pan)
        self._maybe_resync_js_target_from_telemetry("TILT", self.model.tilt)
        self._enforce_jog_limits()
        self._flush_pending_joystick_position()
        self._run_tracker_slew()

    def _on_joystick_button_pressed(self, idx: int) -> None:
        if int(idx) != int(self._tracker.TRACKER_TOGGLE_BUTTON_ID):
            return
        log.info("Tracker toggle button pressed: idx=%s", idx)
        self._tracker.set_toggle_button_state(True)
        if not self._tracker.enabled:
            self._tracking.reset()
            self._reset_tracker_feedback_wait()
            self._status_tracker_mode = "OFF"
            self._status_slew_source = "NONE"
            self._hold_tracker_position("TRACKER SLEW DISABLED")
            log.info("Tracker slew disabled")
        else:
            self._tracking.reset()
            self._reset_tracker_feedback_wait()
            self._last_tracker_sample_key = None
            self._status_tracker_mode = "WAITING"
            self._status_slew_source = "TRACKER"
            self._set_command_status("TRACKER SLEW ON", good=True)
            log.info("Tracker slew enabled")

    def _run_tracker_slew(self) -> None:
        if not self._tracker.enabled:
            self._tracker_follow_idle_reason = "Tracker is disabled."
            self._status_tracker_mode = "OFF"
            self._status_slew_source = "NONE"
            self._reset_tracker_motion_source()
            return
        if self._manual_tracker_override_active():
            self._tracker_follow_idle_reason = "Manual override is active."
            self._pause_tracker_for_manual_override("MANUAL OVERRIDE")
            return
        if not self._motion_feedback_fresh(self.model.pan) or not self._motion_feedback_fresh(self.model.tilt):
            self._tracker_follow_idle_reason = "Mount feedback is stale before tracking update."
            self._tracker.reset_motion_state("FEEDBACK STALE")
            self._tracking.reset()
            self._reset_tracker_feedback_wait()
            self._reset_tracker_motion_source()
            return
        if self._require_tracker_feedback_advance() and not self._tracker_feedback_ready_for_next_command():
            self._tracker_follow_idle_reason = "Waiting for feedback advance before next tracker command."
            self._tracker.reset_motion_state("TRACKER WAIT")
            self._status_tracker_mode = "WAITING"
            self._status_slew_source = "TRACKER"
            return
        now_ms = int(time.time() * 1000)
        sample = self._build_tracking_input_sample(now_ms)
        if sample is None:
            self._tracker_follow_idle_reason = "No valid tracking input sample could be built."
            self._tracker.reset_motion_state("TRACK LOST")
            self._status_tracker_mode = "HOLDING"
            self._status_slew_source = "HOLD"
            self._reset_tracker_feedback_wait()
            self._reset_tracker_motion_source()
            self._hold_tracker_position("TRACK LOST")
            return
        sample_key = self._tracker_sample_key(sample)
        if sample_key == self._last_tracker_sample_key:
            self._tracker_follow_idle_reason = "No new tracker sample since the last controller update."
            if bool(self.model.tracker.stale):
                self._tracker_follow_idle_reason = "Tracker telemetry is stale and no new sample arrived."
                self._tracker.reset_motion_state("TRACKER TELEMETRY STALE")
                self._status_tracker_mode = "WAITING"
                self._status_slew_source = "TRACKER"
            return
        self._tracker_follow_idle_reason = "Tracking controller update is running."
        self._last_tracker_sample_key = sample_key
        pan_mount = self._mount_feedback("PAN")
        tilt_mount = self._mount_feedback("TILT")
        result = self._tracking.update(
            now_sec=now_ms / 1000.0,
            sample=sample,
            pan_mount=pan_mount,
            tilt_mount=tilt_mount,
        )
        self._record_tracker_follow_debug(
            sample=sample,
            result=result,
            pan_mount=pan_mount,
            tilt_mount=tilt_mount,
            now_ms=now_ms,
        )
        self._tracker.reset_motion_state(result.reason)
        self._log_tracking_update_if_changed(result)
        if result.hold_only or not result.track_valid:
            self._status_tracker_mode = "HOLDING" if result.hold_only else "WAITING"
            self._status_slew_source = "HOLD" if result.hold_only else "TRACKER"
            if result.hold_only:
                self._reset_tracker_feedback_wait()
            self._reset_tracker_motion_source()
            self._hold_tracker_position(result.reason)
            return
        if not self._tracker_tx_due(now_ms):
            self._status_tracker_mode = "TRACKING"
            self._status_slew_source = "TRACKER"
            return
        tracker_send_ok = self._send_tracker_targets(result)
        if not tracker_send_ok:
            self._tracker_follow_idle_reason = self._tracker_tx_blocked_reason()
            self._status_tracker_mode = "BLOCKED"
            self._status_slew_source = "HOLD"
            self._reset_tracker_motion_source()
            self._hold_tracker_position(self._tracker_tx_blocked_reason())
            return
        self._tracker_follow_idle_reason = "Tracker commands are being transmitted."
        self._status_tracker_mode = "TRACKING"
        self._status_slew_source = "TRACKER"

    def _build_tracking_input_sample(self, now_ms: int) -> Optional[TrackingInputSample]:
        tracker = self.model.tracker
        pan_error = getattr(tracker, "tracker_pan_offset_deg", None)
        tilt_error = getattr(tracker, "tracker_tilt_offset_deg", None)
        if pan_error is None or tilt_error is None:
            return None
        tracker_timestamp_ms = getattr(tracker, "tracker_timestamp_ms", None)
        last_rx_time_ms = getattr(tracker, "last_rx_time_ms", None)
        stale_tracker_window_ms = int(max(1.0, float(self.cfg.tracking_input.stale_tracker_timeout_sec)) * 1000.0)
        timestamp_ms = tracker_timestamp_ms
        if timestamp_ms is not None:
            tracker_age_from_timestamp_ms = int(now_ms) - int(timestamp_ms)
            if tracker_age_from_timestamp_ms < -1000 or tracker_age_from_timestamp_ms > max(stale_tracker_window_ms, 250):
                timestamp_ms = last_rx_time_ms
        else:
            timestamp_ms = last_rx_time_ms
        if timestamp_ms is None and bool(self.cfg.tracking_input.require_tracker_timestamp):
            return None
        sample_time_sec = float((timestamp_ms or now_ms)) / 1000.0
        pan_sign = float(getattr(self.cfg.tracking_input, "pan_error_sign", 1.0) or 1.0)
        tilt_sign = float(getattr(self.cfg.tracking_input, "tilt_error_sign", 1.0) or 1.0)
        return TrackingInputSample(
            timestamp_sec=sample_time_sec,
            pan_camera_error_deg=float(pan_error) * pan_sign,
            tilt_camera_error_deg=float(tilt_error) * tilt_sign,
            target_valid=bool(getattr(tracker, "tracker_valid", True)),
            tracker_confidence=getattr(tracker, "tracker_confidence", None),
            pixel_error_x=getattr(tracker, "pixel_error_x", None),
            pixel_error_y=getattr(tracker, "pixel_error_y", None),
            camera_id=getattr(tracker, "tracker_camera_id", None) or getattr(tracker, "camera_id", None),
            tracker_state=getattr(tracker, "tracker_state", None) or getattr(tracker, "tracker_status", None),
            raw={
                "seq": getattr(tracker, "seq", None),
                "frame_id": getattr(tracker, "tracker_frame_id", None),
                "tracker_age_ms": getattr(tracker, "tracker_age_ms", None),
                "tracker_last_rx_time_ms": last_rx_time_ms,
                "pan_camera_error_raw_deg": float(pan_error),
                "tilt_camera_error_raw_deg": float(tilt_error),
                "pan_error_sign": pan_sign,
                "tilt_error_sign": tilt_sign,
                "manual_override": bool(getattr(self, "_joystick_position_active", False)),
            },
        )

    def _tracker_sample_key(self, sample: TrackingInputSample) -> tuple[Any, ...]:
        raw = sample.raw or {}
        return (
            raw.get("seq"),
            raw.get("frame_id"),
            raw.get("tracker_last_rx_time_ms"),
            round(float(sample.timestamp_sec), 6),
            round(float(sample.pan_camera_error_deg), 6),
            round(float(sample.tilt_camera_error_deg), 6),
        )

    def _mount_feedback(self, axis: str) -> MountAxisFeedback:
        axis_state = self.model.pan if str(axis).upper() == "PAN" else self.model.tilt
        # Tracking must close on actual mount feedback. Prefer direct LCU angle
        # feedback when available instead of any generic display/state field.
        angle_source = axis_state.angle_feedback_deg if axis_state.angle_feedback_deg is not None else axis_state.actual_deg
        angle = float(angle_source if angle_source is not None else 0.0)
        rate = float(axis_state.feedback_velocity_deg_s if axis_state.feedback_velocity_deg_s is not None else 0.0)
        timestamp_ms = axis_state.feedback_sample_time_ms or axis_state.comms.last_rx_time_ms or int(time.time() * 1000)
        return MountAxisFeedback(
            angle_deg=angle,
            rate_deg_s=rate,
            timestamp_sec=float(timestamp_ms) / 1000.0,
            stale=not self._motion_feedback_fresh(axis_state),
        )

    def _log_tracking_update_if_changed(self, result) -> None:
        snapshot = (
            bool(result.track_valid),
            bool(result.hold_only),
            str(result.reason or ""),
            round(float(result.pan.trajectory.command_position_deg), 6),
            round(float(result.tilt.trajectory.command_position_deg), 6),
        )
        if snapshot == self._last_tracker_update_log:
            return
        self._last_tracker_update_log = snapshot
        log.info(
            "Tracker update: enabled=%s track_valid=%s hold=%s reason=%s pan_cmd=%.6f tilt_cmd=%.6f",
            self._tracker.enabled,
            result.track_valid,
            result.hold_only,
            result.reason,
            float(result.pan.trajectory.command_position_deg),
            float(result.tilt.trajectory.command_position_deg),
        )

    def _hold_tracker_position(self, reason: str) -> None:
        """Mark tracker hold locally without transmitting a hold command.

        Position drives hold the last commanded target when WCS stops issuing new
        tracker targets. Sending repeated hold commands adds Modbus load without
        improving behavior, so this method only updates display state and status.
        """
        for axis_name, axis_state in (("PAN", self.model.pan), ("TILT", self.model.tilt)):
            hold = axis_state.actual_deg
            if hold is None:
                hold = axis_state.commanded_deg
            if hold is None:
                continue
            drive = self._drive_cfg(axis_name)
            hold = max(float(drive.min_deg), min(float(drive.max_deg), float(hold)))
            axis_state.commanded_deg = float(hold)
            axis_state.commanded_set_ms = int(time.time() * 1000)
        if reason:
            reason_text = str(reason or "").strip()
            tooltip = (
                f"TRACK HOLD: WCS stopped tracker slew commands; drive holds the last commanded target. "
                f"Reason: {reason_text}"
            )
            self._set_command_status("TRACK HOLD", good=True, tooltip=tooltip)

    def _send_tracker_targets(self, result) -> bool:
        pan_plan = self._prepare_tracker_target("PAN", result.pan)
        tilt_plan = self._prepare_tracker_target("TILT", result.tilt)
        plans = [pan_plan, tilt_plan]
        ready_by_axis = {"PAN": None, "TILT": None}
        synchronized_dispatch = bool(
            getattr(result, "synchronized_dispatch", False) or getattr(result, "requires_synchronised_dispatch", False)
        )
        pan_participates = bool(getattr(result, "pan_participates", True))
        tilt_participates = bool(getattr(result, "tilt_participates", True))
        deferred_reason = ""
        send_ok = True
        for plan in plans:
            if not plan:
                continue
            axis = str(plan["axis"])
            if not self._tracker_plan_due(axis, plan):
                continue
            ready_by_axis[axis] = plan
        if hasattr(result, "scheduler") and result.scheduler is not None:
            result.scheduler.feedback_gate_state_pan = "READY" if ready_by_axis["PAN"] is not None else "WAITING"
            result.scheduler.feedback_gate_state_tilt = "READY" if ready_by_axis["TILT"] is not None else "WAITING"
            result.scheduler.command_dispatched_pan = False
            result.scheduler.command_dispatched_tilt = False
            result.scheduler.command_dispatch_deferred_reason = ""
        if synchronized_dispatch:
            pan_ready = ready_by_axis["PAN"] is not None
            tilt_ready = ready_by_axis["TILT"] is not None
            if pan_participates and tilt_participates:
                if pan_ready and tilt_ready:
                    send_ok = self._send_tracker_targets_combined(ready_by_axis["PAN"], ready_by_axis["TILT"])
                    if hasattr(result, "scheduler") and result.scheduler is not None:
                        result.scheduler.command_dispatched_pan = bool(send_ok)
                        result.scheduler.command_dispatched_tilt = bool(send_ok)
                        result.scheduler.command_dispatch_deferred_reason = ""
                    log.info(
                        "tracking_dispatch synchronized_dispatch=%s feedback_gate_state_pan=%s feedback_gate_state_tilt=%s "
                        "command_dispatched_pan=%s command_dispatched_tilt=%s command_dispatch_deferred_reason=%s",
                        synchronized_dispatch,
                        "READY",
                        "READY",
                        bool(send_ok),
                        bool(send_ok),
                        "",
                    )
                    return send_ok
                deferred_reason = "synchronized dispatch waiting for both axes"
            elif pan_participates:
                if pan_ready:
                    send_ok = self._send_tracker_target_single(ready_by_axis["PAN"])
                    if hasattr(result, "scheduler") and result.scheduler is not None:
                        result.scheduler.command_dispatched_pan = bool(send_ok)
                        result.scheduler.command_dispatch_deferred_reason = ""
                    log.info(
                        "tracking_dispatch synchronized_dispatch=%s feedback_gate_state_pan=%s feedback_gate_state_tilt=%s "
                        "command_dispatched_pan=%s command_dispatched_tilt=%s command_dispatch_deferred_reason=%s",
                        synchronized_dispatch,
                        "READY",
                        result.scheduler.feedback_gate_state_tilt if hasattr(result, "scheduler") and result.scheduler is not None else "WAITING",
                        bool(send_ok),
                        False,
                        "",
                    )
                    return send_ok
                deferred_reason = "synchronized dispatch waiting for PAN axis"
            elif tilt_participates:
                if tilt_ready:
                    send_ok = self._send_tracker_target_single(ready_by_axis["TILT"])
                    if hasattr(result, "scheduler") and result.scheduler is not None:
                        result.scheduler.command_dispatched_tilt = bool(send_ok)
                        result.scheduler.command_dispatch_deferred_reason = ""
                    log.info(
                        "tracking_dispatch synchronized_dispatch=%s feedback_gate_state_pan=%s feedback_gate_state_tilt=%s "
                        "command_dispatched_pan=%s command_dispatched_tilt=%s command_dispatch_deferred_reason=%s",
                        synchronized_dispatch,
                        result.scheduler.feedback_gate_state_pan if hasattr(result, "scheduler") and result.scheduler is not None else "WAITING",
                        "READY",
                        False,
                        bool(send_ok),
                        "",
                    )
                    return send_ok
                deferred_reason = "synchronized dispatch waiting for TILT axis"
            else:
                deferred_reason = "no participating axis"
            if hasattr(result, "scheduler") and result.scheduler is not None:
                result.scheduler.command_dispatch_deferred_reason = deferred_reason
            log.info(
                "tracking_dispatch synchronized_dispatch=%s feedback_gate_state_pan=%s feedback_gate_state_tilt=%s "
                "command_dispatched_pan=%s command_dispatched_tilt=%s command_dispatch_deferred_reason=%s "
                "pan_plan=%s tilt_plan=%s pan_ready=%s tilt_ready=%s pan_participates=%s tilt_participates=%s",
                synchronized_dispatch,
                result.scheduler.feedback_gate_state_pan if hasattr(result, "scheduler") and result.scheduler is not None else "WAITING",
                result.scheduler.feedback_gate_state_tilt if hasattr(result, "scheduler") and result.scheduler is not None else "WAITING",
                False,
                False,
                deferred_reason,
                bool(pan_plan),
                bool(tilt_plan),
                pan_ready,
                tilt_ready,
                pan_participates,
                tilt_participates,
            )
            return True
        ready_plans = [plan for plan in (ready_by_axis["PAN"], ready_by_axis["TILT"]) if plan is not None]
        if not ready_plans:
            deferred_reason = "dispatch deferred: no axes ready"
            if hasattr(result, "scheduler") and result.scheduler is not None:
                result.scheduler.command_dispatch_deferred_reason = deferred_reason
            log.info(
                "tracking_dispatch synchronized_dispatch=%s feedback_gate_state_pan=%s feedback_gate_state_tilt=%s "
                "command_dispatched_pan=%s command_dispatched_tilt=%s command_dispatch_deferred_reason=%s "
                "pan_plan=%s tilt_plan=%s",
                synchronized_dispatch,
                result.scheduler.feedback_gate_state_pan if hasattr(result, "scheduler") and result.scheduler is not None else "WAITING",
                result.scheduler.feedback_gate_state_tilt if hasattr(result, "scheduler") and result.scheduler is not None else "WAITING",
                False,
                False,
                deferred_reason,
                bool(pan_plan),
                bool(tilt_plan),
            )
            return True
        for plan in ready_plans:
            axis = str(plan["axis"])
            axis_send_ok = self._send_tracker_target_single(plan)
            send_ok = axis_send_ok and send_ok
            if hasattr(result, "scheduler") and result.scheduler is not None:
                if axis == "PAN":
                    result.scheduler.command_dispatched_pan = bool(axis_send_ok)
                elif axis == "TILT":
                    result.scheduler.command_dispatched_tilt = bool(axis_send_ok)
                result.scheduler.command_dispatch_deferred_reason = ""
        if hasattr(result, "scheduler") and result.scheduler is not None:
            log.info(
                "tracking_dispatch synchronized_dispatch=%s feedback_gate_state_pan=%s feedback_gate_state_tilt=%s "
                "command_dispatched_pan=%s command_dispatched_tilt=%s command_dispatch_deferred_reason=%s",
                synchronized_dispatch,
                result.scheduler.feedback_gate_state_pan,
                result.scheduler.feedback_gate_state_tilt,
                result.scheduler.command_dispatched_pan,
                result.scheduler.command_dispatched_tilt,
                result.scheduler.command_dispatch_deferred_reason,
            )
        return send_ok

    def _prepare_tracker_target(self, axis: str, axis_result) -> Optional[dict]:
        axis = str(axis or "").upper().strip()
        if axis not in ("PAN", "TILT") or axis_result is None:
            return None
        config_error = self._axis_motion_config_error(axis)
        if config_error:
            self._set_safety_status(config_error, good=False, tooltip=config_error)
            log.info("Tracker %s plan blocked: config_error=%s", axis, config_error)
            return None
        axis_state = self.model.pan if axis == "PAN" else self.model.tilt
        gate = self.safety_gate.gate(axis_state, "MOVE")
        if not gate.allowed:
            self._set_safety_status(gate.reason, good=False, tooltip=gate.reason)
            log.info("Tracker %s plan blocked: safety_gate=%s", axis, gate.reason)
            return None
        drive_cfg = self._drive_cfg(axis)
        target_ui_deg = max(
            float(drive_cfg.min_deg),
            min(float(drive_cfg.max_deg), float(axis_result.trajectory.command_position_deg)),
        )
        runtime = getattr(axis_result, "scheduled", None)
        v_limit_deg_s = float(runtime.max_rate_deg_s) if runtime is not None else (
            float(self.cfg.tracking_trajectory.max_pan_rate_deg_s)
            if axis == "PAN"
            else float(self.cfg.tracking_trajectory.max_tilt_rate_deg_s)
        )
        a_limit_deg_s2 = float(runtime.max_accel_deg_s2) if runtime is not None else (
            float(self.cfg.tracking_trajectory.max_pan_accel_deg_s2)
            if axis == "PAN"
            else float(self.cfg.tracking_trajectory.max_tilt_accel_deg_s2)
        )
        v_deg_s = max(min(abs(float(axis_result.trajectory.command_velocity_deg_s)), v_limit_deg_s), 1e-3)
        # Do not derive MoveToPositionDeg accel/decel from the instantaneous
        # trajectory acceleration sample. The drive needs a stable motion
        # envelope for each profiled move command.
        a_deg_s2 = max(a_limit_deg_s2, 1e-3)
        d_deg_s2 = max(a_limit_deg_s2, 1e-3)
        try:
            motion_body = self.command_builder.cmd_move_to_position_deg(
                axis,
                self._ui_deg_to_lcs_deg(axis, float(target_ui_deg)),
                velocity=deg_per_s_to_mm_per_s(self._ui_deg_s_to_lcs_deg_s(axis, v_deg_s)),
                accel=deg_per_s2_to_mm_per_s2(a_deg_s2),
                decel=deg_per_s2_to_mm_per_s2(d_deg_s2),
                motion_source=MOTION_SOURCE_TRACKING,
            ).body
        except Exception:
            log.exception("Tracker %s plan build failed", axis)
            return None

        return {
            "axis": axis,
            "axis_state": axis_state,
            "target_ui_deg": float(target_ui_deg),
            "body": motion_body,
        }

    def _send_tracker_target_single(self, plan: dict) -> bool:
        axis = str(plan["axis"])
        axis_state = plan["axis_state"]
        try:
            req = CommandRequest(
                name="MoveToPositionDeg",
                axis=axis,
                body=dict(plan["body"]),
            )
            payload = self.command_builder.build(req)
        except Exception:
            return False
        self._tag_tx(payload, "TRACK", axis)
        if not self._send_command_guarded(payload, blocked_reason=f"{axis} TRACK blocked: push button panel not connected"):
            return False
        self._log_track_tx_debug(payload)
        now_ms = int(time.time() * 1000)
        self._tracker_motion_active = True
        self._tracker_last_motion_body[axis] = dict(plan["body"])
        axis_state.commanded_deg = float(plan["target_ui_deg"])
        axis_state.commanded_set_ms = now_ms
        self._note_tracker_command_sent(axis, axis_state)
        self._last_tracker_tx_ms = int(now_ms)
        return True

    def _send_tracker_targets_combined(self, pan_plan: dict, tilt_plan: dict) -> bool:
        now_ms = int(time.time() * 1000)
        for plan in (pan_plan, tilt_plan):
            axis = str(plan["axis"])
            try:
                req = CommandRequest(name="MoveToPositionDeg", axis=axis, body=dict(plan["body"]))
                payload = self.command_builder.build(req)
            except Exception:
                log.exception("Tracker %s command build failed", axis)
                return False
            self._tag_tx(payload, "TRACK", axis)
            if not self._send_command_guarded(payload, blocked_reason=f"{axis} TRACK blocked: push button panel not connected"):
                return False
            self._log_track_tx_debug(payload)
            axis_state = plan["axis_state"]
            self._tracker_last_motion_body[axis] = dict(plan["body"])
            axis_state.commanded_deg = float(plan["target_ui_deg"])
            axis_state.commanded_set_ms = now_ms
            self._note_tracker_command_sent(axis, axis_state)
        self._tracker_motion_active = True
        self._last_tracker_tx_ms = int(now_ms)
        return True

    def _tracker_plan_due(self, axis: str, plan: dict) -> bool:
        axis_name = str(axis or "").upper().strip()
        if not self._tracker_tx_due(int(time.time() * 1000)):
            return False
        if self._require_tracker_feedback_advance() and not self._tracker_feedback_ready_for_axis(axis_name):
            return False
        last_body = self._tracker_last_motion_body.get(axis_name)
        next_body = plan.get("body") if isinstance(plan, dict) else None
        if isinstance(last_body, dict) and isinstance(next_body, dict) and last_body == next_body:
            return False
        return True

    def _require_tracker_feedback_advance(self) -> bool:
        return bool(getattr(self.cfg.tracker_control, "require_feedback_advance", True))

    def _reset_tracker_feedback_wait(self) -> None:
        self._tracker_feedback_wait = {"PAN": False, "TILT": False}
        self._tracker_feedback_command_ms = {"PAN": None, "TILT": None}
        self._tracker_feedback_command_deg = {"PAN": None, "TILT": None}
        self._tracker_feedback_last_command_ms = {"PAN": None, "TILT": None}
        self._last_tracker_tx_ms = 0
        self._last_tracker_sample_key = None

    def _note_tracker_command_sent(self, axis: str, axis_state) -> None:
        axis_name = str(axis or "").upper().strip()
        feedback_ms = axis_state.feedback_sample_time_ms or axis_state.comms.last_rx_time_ms
        feedback_angle = axis_state.angle_feedback_deg if axis_state.angle_feedback_deg is not None else axis_state.actual_deg
        self._tracker_feedback_wait[axis_name] = True
        self._tracker_feedback_command_ms[axis_name] = int(feedback_ms) if feedback_ms is not None else None
        self._tracker_feedback_command_deg[axis_name] = (
            float(feedback_angle) if feedback_angle is not None else None
        )
        self._tracker_feedback_last_command_ms[axis_name] = int(time.time() * 1000)

    def _tracker_feedback_ready_for_next_command(self) -> bool:
        return self._tracker_feedback_ready_for_axis("PAN") and self._tracker_feedback_ready_for_axis("TILT")

    def _tracker_tx_due(self, now_ms: int) -> bool:
        period_ms = max(1, int(round(max(0.0, float(self.cfg.tracking_trajectory.command_period_sec)) * 1000.0)))
        return (int(now_ms) - int(self._last_tracker_tx_ms)) >= period_ms

    def _tracker_feedback_ready_for_axis(self, axis: str) -> bool:
        axis_name = str(axis or "").upper().strip()
        if not bool(self._tracker_feedback_wait.get(axis_name)):
            return True
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        current_ms = axis_state.feedback_sample_time_ms or axis_state.comms.last_rx_time_ms
        command_ms = self._tracker_feedback_command_ms.get(axis_name)
        current_deg = axis_state.angle_feedback_deg if axis_state.angle_feedback_deg is not None else axis_state.actual_deg
        command_deg = self._tracker_feedback_command_deg.get(axis_name)
        min_feedback_delta_deg = max(0.001, float(getattr(self.cfg.tracker_control, "min_feedback_delta_deg", 0.01)))
        feedback_advanced = False
        if current_ms is not None and command_ms is not None and int(current_ms) > int(command_ms):
            feedback_advanced = True
        elif current_deg is not None and command_deg is not None:
            feedback_advanced = abs(float(current_deg) - float(command_deg)) >= min_feedback_delta_deg
        if feedback_advanced:
            self._tracker_feedback_wait[axis_name] = False
            self._tracker_feedback_command_ms[axis_name] = int(current_ms) if current_ms is not None else None
            self._tracker_feedback_command_deg[axis_name] = float(current_deg) if current_deg is not None else None
            return True
        last_command_ms = self._tracker_feedback_last_command_ms.get(axis_name)
        feedback_timeout_ms = max(0, int(getattr(self.cfg.tracker_control, "feedback_timeout_ms", 750)))
        now_ms = int(time.time() * 1000)
        if last_command_ms is not None and (now_ms - int(last_command_ms)) > feedback_timeout_ms:
            self._tracker_feedback_wait[axis_name] = False
            self._tracker_feedback_command_ms[axis_name] = int(current_ms) if current_ms is not None else None
            self._tracker_feedback_command_deg[axis_name] = float(current_deg) if current_deg is not None else None
            return True
        return False

    def _record_tracker_follow_debug(
        self,
        *,
        sample: TrackingInputSample,
        result,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
        now_ms: int,
    ) -> None:
        self._last_tracking_sample = sample
        self._last_tracking_result = result
        self._last_tracking_update_ms = int(now_ms)
        ts_sec = float(sample.timestamp_sec) if sample.timestamp_sec is not None else (float(now_ms) / 1000.0)
        self._append_tracker_follow_sample(
            "PAN",
            ts_sec=ts_sec,
            camera_error_deg=float(sample.pan_camera_error_deg),
            mount=pan_mount,
            command_position_deg=float(result.pan.trajectory.command_position_deg),
            command_velocity_deg_s=float(result.pan.trajectory.command_velocity_deg_s),
            command_accel_deg_s2=float(result.pan.trajectory.command_accel_deg_s2),
            predicted_error_deg=float(result.pan.control.predicted_error_deg),
            desired_angle_deg=float(result.pan.predicted_angle_deg),
        )
        self._append_tracker_follow_sample(
            "TILT",
            ts_sec=ts_sec,
            camera_error_deg=float(sample.tilt_camera_error_deg),
            mount=tilt_mount,
            command_position_deg=float(result.tilt.trajectory.command_position_deg),
            command_velocity_deg_s=float(result.tilt.trajectory.command_velocity_deg_s),
            command_accel_deg_s2=float(result.tilt.trajectory.command_accel_deg_s2),
            predicted_error_deg=float(result.tilt.control.predicted_error_deg),
            desired_angle_deg=float(result.tilt.predicted_angle_deg),
        )

    def _append_tracker_follow_sample(
        self,
        axis: str,
        *,
        ts_sec: float,
        camera_error_deg: float,
        mount: MountAxisFeedback,
        command_position_deg: float,
        command_velocity_deg_s: float,
        command_accel_deg_s2: float,
        predicted_error_deg: float,
        desired_angle_deg: float,
    ) -> None:
        axis_name = str(axis or "").upper().strip()
        history = self._tracker_follow_history[axis_name]
        actual_velocity_deg_s = float(mount.rate_deg_s)
        derived_velocity_deg_s = float(mount.rate_deg_s)
        actual_accel_deg_s2 = 0.0
        actual_jerk_deg_s3 = 0.0
        if history:
            prev = history[-1]
            dt_sec = float(ts_sec) - float(prev["timestamp_sec"])
            if dt_sec > 1e-6:
                derived_velocity_deg_s = float((float(mount.angle_deg) - float(prev["actual_angle_deg"])) / dt_sec)
                actual_velocity_deg_s = derived_velocity_deg_s
                actual_accel_deg_s2 = float((derived_velocity_deg_s - float(prev["actual_velocity_deg_s"])) / dt_sec)
                actual_jerk_deg_s3 = float(
                    (actual_accel_deg_s2 - float(prev["actual_accel_deg_s2"])) / dt_sec
                )
        history.append(
            {
                "timestamp_sec": float(ts_sec),
                "camera_error_deg": float(camera_error_deg),
                "relative_angle_deg": float(camera_error_deg),
                "command_position_deg": float(command_position_deg),
                "commanded_angle_deg": float(command_position_deg),
                "actual_mount_angle_deg": float(mount.angle_deg),
                "actual_angle_deg": float(mount.angle_deg),
                "predicted_error_deg": float(predicted_error_deg),
                "desired_angle_deg": float(desired_angle_deg),
                "actual_velocity_deg_s": float(actual_velocity_deg_s),
                "commanded_velocity_deg_s": float(command_velocity_deg_s),
                "actual_accel_deg_s2": float(actual_accel_deg_s2),
                "commanded_accel_deg_s2": float(command_accel_deg_s2),
                "actual_jerk_deg_s3": float(actual_jerk_deg_s3),
            }
        )

    def _sync_tracker_follow_debug_dock(self) -> None:
        if not hasattr(self, "_tracker_follow_dock"):
            return
        if bool(self._tracker_follow_dock.isFloating()):
            return
        self._tracker_follow_dock.setVisible(self._active_page_name == "DEBUG")

    def _show_tracker_follow_debug_window(self) -> None:
        if not hasattr(self, "_tracker_follow_dock"):
            return
        self._tracker_follow_dock.show()
        self._tracker_follow_dock.setFloating(True)
        self._tracker_follow_dock.raise_()
        self._tracker_follow_dock.activateWindow()

    def _tracker_follow_primary_reason(self, sample: TrackingInputSample, result) -> str:
        if not bool(getattr(self._tracker, "enabled", False)):
            return "Tracker is disabled."
        if not bool(sample.target_valid):
            return "Target is invalid from tracker telemetry."
        if result.reason == "TRACK ERROR TOO LARGE":
            return "Blocked: camera error exceeds max_usable_camera_error_deg."
        if result.reason == "FEEDBACK STALE":
            return "Blocked: mount feedback is stale or missing."
        if result.reason == "TRACKING DIVERGING":
            return "Blocked: divergence protection tripped."
        if result.reason == "TRACK HOLD":
            return "Blocked: controller is in hold/predict mode."
        if result.reason == "TRACK LOST":
            return "Blocked: tracker input is stale or track is lost."
        if result.hold_only:
            return "Blocked: hold_only is active."
        if not result.track_valid:
            return f"Blocked: controller reason is {result.reason}."
        return "Tracking path is valid. If the mount still is not moving, inspect the red gate fields below."

    def _refresh_tracker_follow_debug_panel(self) -> None:
        if not hasattr(self, "_tracker_follow_summary"):
            return
        self._sync_tracker_follow_debug_dock()
        self._refresh_tracker_follow_graphs()
        sample = self._last_tracking_sample
        result = self._last_tracking_result
        if sample is None or result is None:
            tracker_state = "enabled" if bool(getattr(self._tracker, "enabled", False)) else "disabled"
            self._tracker_follow_summary.setText(f"Tracker follow debug is idle. Tracker is currently {tracker_state}.")
            self._tracker_follow_reason.setText(self._tracker_follow_idle_reason)
            self._update_tracker_follow_idle_grid("PAN", self._tracker_follow_pan_fields)
            self._update_tracker_follow_idle_grid("TILT", self._tracker_follow_tilt_fields)
            return

        age_ms = "-" if self._last_tracking_update_ms is None else str(max(0, int(time.time() * 1000) - int(self._last_tracking_update_ms)))
        sample_timestamp_present = sample.timestamp_sec is not None
        summary_bits = [
            f"tracker_enabled={bool(getattr(self._tracker, 'enabled', False))}",
            f"target_valid={bool(sample.target_valid)}",
            f"reason={result.reason}",
            f"track_valid={result.track_valid}",
            f"hold_only={result.hold_only}",
            f"require_tracker_timestamp={bool(self.cfg.tracking_input.require_tracker_timestamp)}",
            f"sample_timestamp_present={bool(sample_timestamp_present)}",
            f"require_mount_feedback={bool(self.cfg.tracking_input.require_mount_feedback)}",
            f"require_feedback_advance={bool(getattr(self.cfg.tracker_control, 'require_feedback_advance', True))}",
            f"age_ms={age_ms}",
        ]
        self._tracker_follow_summary.setText(
            "Live follow debug from the latest tracking-controller cycle. "
            + " ".join(summary_bits)
        )
        self._tracker_follow_reason.setText(self._tracker_follow_primary_reason(sample, result))
        self._update_tracker_follow_axis_grid("PAN", sample, result, self._tracker_follow_pan_fields)
        self._update_tracker_follow_axis_grid("TILT", sample, result, self._tracker_follow_tilt_fields)
        require_fb = bool(getattr(self.cfg.tracker_control, "require_feedback_advance", True))
        if require_fb:
            self._tracker_follow_advisory.setText(
                "require_feedback_advance is ON. Bench diagnosis only: temporarily disable it if you need to prove that feedback gating is causing pulsed motion."
            )
        else:
            self._tracker_follow_advisory.setText(
                "require_feedback_advance is OFF. This is acceptable only as a bench-top diagnostic condition, not as a production fix."
            )

    def _refresh_tracker_follow_graphs(self) -> None:
        pan_graph = getattr(self, "_tracker_pan_graph", None)
        tilt_graph = getattr(self, "_tracker_tilt_graph", None)
        pan_velocity_graph = getattr(self, "_tracker_pan_velocity_graph", None)
        pan_accel_graph = getattr(self, "_tracker_pan_accel_graph", None)
        pan_jerk_graph = getattr(self, "_tracker_pan_jerk_graph", None)
        tilt_velocity_graph = getattr(self, "_tracker_tilt_velocity_graph", None)
        tilt_accel_graph = getattr(self, "_tracker_tilt_accel_graph", None)
        tilt_jerk_graph = getattr(self, "_tracker_tilt_jerk_graph", None)
        pan_samples = list(self._tracker_follow_history.get("PAN", deque()))
        tilt_samples = list(self._tracker_follow_history.get("TILT", deque()))
        if isinstance(pan_graph, TrackerAxisGraphWidget):
            pan_graph.set_samples(pan_samples)
        if isinstance(tilt_graph, TrackerAxisGraphWidget):
            tilt_graph.set_samples(tilt_samples)
        if isinstance(pan_velocity_graph, TrackerMetricGraphWidget):
            pan_velocity_graph.set_samples(pan_samples)
        if isinstance(pan_accel_graph, TrackerMetricGraphWidget):
            pan_accel_graph.set_samples(pan_samples)
        if isinstance(pan_jerk_graph, TrackerMetricGraphWidget):
            pan_jerk_graph.set_samples(pan_samples)
        if isinstance(tilt_velocity_graph, TrackerMetricGraphWidget):
            tilt_velocity_graph.set_samples(tilt_samples)
        if isinstance(tilt_accel_graph, TrackerMetricGraphWidget):
            tilt_accel_graph.set_samples(tilt_samples)
        if isinstance(tilt_jerk_graph, TrackerMetricGraphWidget):
            tilt_jerk_graph.set_samples(tilt_samples)

    def _update_tracker_follow_idle_grid(self, axis: str, fields: dict[str, Any]) -> None:
        axis_name = str(axis or "").upper().strip()
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        tracker = self.model.tracker
        camera_error_deg = self._tracker_camera_error_deg(axis_name)
        confidence = getattr(tracker, "tracker_confidence", None)
        confidence_min = float(self.cfg.tracking_loss.confidence_min)
        usable_error_limit_deg = max(0.0, float(self.cfg.tracking_input.max_usable_camera_error_deg))
        engage_deadband_deg = float(
            self.cfg.tracker_control.deadband_pan_deg if axis_name == "PAN" else self.cfg.tracker_control.deadband_tilt_deg
        )
        release_deadband_deg = float(
            self.cfg.tracker_control.release_deadband_pan_deg if axis_name == "PAN" else self.cfg.tracker_control.release_deadband_tilt_deg
        )
        max_following_error_deg = float(self.cfg.tracking_trajectory.max_following_error_deg)
        min_command_delta_deg = float(self.cfg.tracker_control.min_command_delta_deg)
        require_tracker_timestamp = bool(self.cfg.tracking_input.require_tracker_timestamp)
        require_mount_feedback = bool(self.cfg.tracking_input.require_mount_feedback)
        require_feedback_advance = bool(getattr(self.cfg.tracker_control, "require_feedback_advance", True))
        target_valid = bool(getattr(tracker, "tracker_valid", True))
        tracker_timestamp_ms = getattr(tracker, "tracker_timestamp_ms", None)
        tracker_last_rx_ms = getattr(tracker, "last_rx_time_ms", None)
        sample_timestamp_present = (tracker_timestamp_ms is not None) or (tracker_last_rx_ms is not None)
        tracker_stale = bool(getattr(tracker, "stale", True))
        mount_stale = not self._motion_feedback_fresh(axis_state)
        camera_abs = abs(float(camera_error_deg)) if camera_error_deg is not None else None
        confidence_gating = confidence is None or float(confidence) < confidence_min
        usable_error_gating = False
        if camera_abs is None:
            usable_error_gating = True
        elif usable_error_limit_deg > 0.0 and camera_abs > usable_error_limit_deg:
            usable_error_gating = True
        engage_deadband_gating = True if camera_abs is None else (camera_abs <= engage_deadband_deg)
        release_deadband_gating = True if camera_abs is None else (camera_abs <= release_deadband_deg)
        wait_for_feedback = bool(self._tracker_feedback_wait.get(axis_name, False)) and require_feedback_advance
        feedback_intervals = self._tracker_feedback_interval_ms.get(axis_name, deque())
        actual_feedback_interval_ms = (
            (sum(int(v) for v in feedback_intervals) / len(feedback_intervals))
            if feedback_intervals
            else None
        )
        feedback_timeout_ms = int(self.cfg.tracker_control.feedback_timeout_ms)
        feedback_timeout_gating = True
        if actual_feedback_interval_ms is not None:
            feedback_timeout_gating = float(feedback_timeout_ms) < (3.0 * float(actual_feedback_interval_ms))

        self._set_tracker_debug_field(
            fields, "tracker_enabled", str(bool(getattr(self._tracker, "enabled", False))), gating=not bool(getattr(self._tracker, "enabled", False))
        )
        self._set_tracker_debug_field(fields, "target_valid", str(target_valid), gating=not target_valid)
        self._set_tracker_debug_field(
            fields,
            "timestamp_gate",
            f"required={require_tracker_timestamp} present={sample_timestamp_present}",
            gating=bool(require_tracker_timestamp and (not sample_timestamp_present)),
        )
        self._set_tracker_debug_field(fields, "tracker_fresh", f"stale={tracker_stale}", gating=tracker_stale)
        self._set_tracker_debug_field(
            fields,
            "mount_fresh",
            f"required={require_mount_feedback} stale={mount_stale}",
            gating=bool(require_mount_feedback and mount_stale),
        )
        if confidence is None:
            self._set_tracker_debug_field(fields, "confidence_gate", f"missing / min={confidence_min:.3f}", gating=True)
        else:
            self._set_tracker_debug_field(fields, "confidence_gate", f"{float(confidence):.3f} / min={confidence_min:.3f}", gating=confidence_gating)
        self._set_tracker_debug_field(
            fields,
            "usable_error_gate",
            (
                "no error sample"
                if camera_abs is None
                else f"|err|={camera_abs:.3f} / limit={usable_error_limit_deg:.3f}"
            ),
            gating=usable_error_gating,
        )
        self._set_tracker_debug_field(
            fields,
            "engage_deadband_gate",
            "no error sample" if camera_abs is None else f"|err|={camera_abs:.3f} / deadband={engage_deadband_deg:.3f}",
            gating=engage_deadband_gating,
        )
        self._set_tracker_debug_field(
            fields,
            "release_deadband_gate",
            "no error sample" if camera_abs is None else f"|err|={camera_abs:.3f} / release={release_deadband_deg:.3f}",
            gating=release_deadband_gating,
        )
        self._set_tracker_debug_field(fields, "center_hold_gate", self._tracker_follow_idle_reason, gating=True)
        self._set_tracker_debug_field(
            fields,
            "following_error_gate",
            f"max_follow={max_following_error_deg:.3f}",
            gating=not (max_following_error_deg >= 2.0),
        )
        self._set_tracker_debug_field(fields, "snapback_gate", "no controller update yet", gating=None)
        self._set_tracker_debug_field(fields, "command_delta_gate", f"min={min_command_delta_deg:.4f} waiting for controller output", gating=None)
        if actual_feedback_interval_ms is None:
            self._set_tracker_debug_field(fields, "feedback_timeout_gate", f"timeout={feedback_timeout_ms}ms interval=unknown", gating=True)
        else:
            self._set_tracker_debug_field(
                fields,
                "feedback_timeout_gate",
                f"timeout={feedback_timeout_ms}ms req>={3.0 * float(actual_feedback_interval_ms):.1f}ms",
                gating=feedback_timeout_gating,
            )
        self._set_tracker_debug_field(
            fields,
            "require_feedback_gate",
            "waiting for feedback" if wait_for_feedback else ("enabled" if require_feedback_advance else "bench-only diagnostic mode"),
            gating=wait_for_feedback or (not require_feedback_advance),
        )
        self._set_tracker_debug_field(fields, "divergence_gate", "no divergence signal before controller update", gating=None)

    def _update_tracker_follow_axis_grid(self, axis: str, sample: TrackingInputSample, result, fields: dict[str, Any]) -> None:
        axis_name = str(axis or "").upper().strip()
        axis_result = result.pan if axis_name == "PAN" else result.tilt
        camera_error_deg = float(sample.pan_camera_error_deg if axis_name == "PAN" else sample.tilt_camera_error_deg)
        confidence = sample.tracker_confidence
        confidence_min = float(self.cfg.tracking_loss.confidence_min)
        usable_error_limit_deg = max(0.0, float(self.cfg.tracking_input.max_usable_camera_error_deg))
        engage_deadband_deg = float(
            self.cfg.tracker_control.deadband_pan_deg
            if axis_name == "PAN"
            else self.cfg.tracker_control.deadband_tilt_deg
        )
        release_deadband_deg = float(
            self.cfg.tracker_control.release_deadband_pan_deg
            if axis_name == "PAN"
            else self.cfg.tracker_control.release_deadband_tilt_deg
        )
        max_following_error_deg = float(self.cfg.tracking_trajectory.max_following_error_deg)
        min_command_delta_deg = float(self.cfg.tracker_control.min_command_delta_deg)
        min_feedback_delta_deg = float(self.cfg.tracker_control.min_feedback_delta_deg)
        stale_tracker_timeout_sec = float(self.cfg.tracking_input.stale_tracker_timeout_sec)
        stale_feedback_timeout_sec = float(self.cfg.tracking_input.stale_feedback_timeout_sec)
        prediction_hold_time_sec = float(self.cfg.tracking_loss.prediction_hold_time_sec)
        divergence_error_deg = float(self.cfg.tracking_loss.divergence_error_deg)
        divergence_growth_deg = float(self.cfg.tracking_loss.divergence_growth_deg)
        divergence_cycles = int(self.cfg.tracking_loss.divergence_cycles)
        tracker_age_sec = max(0.0, float(time.time()) - float(sample.timestamp_sec))
        history = self._tracker_follow_history.get(axis_name, deque())
        current_command_position_deg = float(axis_result.trajectory.command_position_deg)
        previous_command_position_deg = current_command_position_deg
        if len(history) >= 2:
            previous_command_position_deg = float(history[-2]["command_position_deg"])
        generated_increment_deg = abs(current_command_position_deg - previous_command_position_deg)
        feedback_intervals = self._tracker_feedback_interval_ms.get(axis_name, deque())
        actual_feedback_interval_ms = (
            (sum(int(v) for v in feedback_intervals) / len(feedback_intervals))
            if feedback_intervals
            else None
        )
        feedback_timeout_ms = int(self.cfg.tracker_control.feedback_timeout_ms)
        snapback_detected = self._tracker_follow_snapback_detected(axis_name)
        require_tracker_timestamp = bool(self.cfg.tracking_input.require_tracker_timestamp)
        require_mount_feedback = bool(self.cfg.tracking_input.require_mount_feedback)
        require_feedback_advance = bool(getattr(self.cfg.tracker_control, "require_feedback_advance", True))
        sample_timestamp_present = sample.timestamp_sec is not None
        target_valid = bool(sample.target_valid)
        stale_tracker_input = bool(axis_result.stale_tracker_input)
        stale_mount_feedback = bool(axis_result.stale_mount_feedback)
        tracker_confidence_ok = None if confidence is None else (float(confidence) >= confidence_min)
        usable_error_ok = True if usable_error_limit_deg <= 0.0 else (abs(camera_error_deg) <= usable_error_limit_deg)
        release_gate_open = abs(camera_error_deg) > release_deadband_deg
        engage_gate_open = abs(camera_error_deg) > engage_deadband_deg
        self._set_tracker_debug_field(
            fields,
            "tracker_enabled",
            f"{bool(getattr(self._tracker, 'enabled', False))}",
            gating=not bool(getattr(self._tracker, "enabled", False)),
        )
        self._set_tracker_debug_field(fields, "target_valid", f"{target_valid}", gating=not target_valid)
        self._set_tracker_debug_field(
            fields,
            "timestamp_gate",
            f"required={require_tracker_timestamp} present={sample_timestamp_present}",
            gating=bool(require_tracker_timestamp and (not sample_timestamp_present)),
        )
        self._set_tracker_debug_field(
            fields,
            "tracker_fresh",
            f"age={tracker_age_sec:.3f}s limit={stale_tracker_timeout_sec:.3f}s",
            gating=stale_tracker_input,
        )
        self._set_tracker_debug_field(
            fields,
            "mount_fresh",
            f"required={require_mount_feedback} stale={stale_mount_feedback}",
            gating=bool(require_mount_feedback and stale_mount_feedback),
        )
        if confidence is None:
            self._set_tracker_debug_field(fields, "confidence_gate", f"missing / min={confidence_min:.3f}", gating=True)
        else:
            self._set_tracker_debug_field(
                fields,
                "confidence_gate",
                f"{float(confidence):.3f} / min={confidence_min:.3f}",
                gating=not bool(tracker_confidence_ok),
            )
        self._set_tracker_debug_field(
            fields,
            "usable_error_gate",
            f"|err|={abs(camera_error_deg):.3f} / limit={usable_error_limit_deg:.3f}",
            gating=not bool(usable_error_ok),
        )
        self._set_tracker_debug_field(
            fields,
            "engage_deadband_gate",
            f"|err|={abs(camera_error_deg):.3f} / deadband={engage_deadband_deg:.3f}",
            gating=not engage_gate_open,
        )
        self._set_tracker_debug_field(
            fields,
            "release_deadband_gate",
            f"|err|={abs(camera_error_deg):.3f} / release={release_deadband_deg:.3f}",
            gating=not release_gate_open,
        )
        self._set_tracker_debug_field(
            fields,
            "center_hold_gate",
            f"hold_only={bool(result.hold_only)} reason={result.reason}",
            gating=bool(result.hold_only),
        )
        self._set_tracker_debug_field(
            fields,
            "following_error_gate",
            f"max_follow={max_following_error_deg:.3f} follow_err={float(axis_result.following_error_deg):.3f}",
            gating=not (max_following_error_deg >= 2.0),
        )
        self._set_tracker_debug_field(
            fields,
            "snapback_gate",
            "re-anchor detected" if snapback_detected else "stable",
            gating=snapback_detected,
        )
        self._set_tracker_debug_field(
            fields,
            "command_delta_gate",
            f"inc={generated_increment_deg:.4f} min={min_command_delta_deg:.4f}",
            gating=not (generated_increment_deg > min_command_delta_deg),
        )
        if actual_feedback_interval_ms is None:
            self._set_tracker_debug_field(
                fields,
                "feedback_timeout_gate",
                f"timeout={feedback_timeout_ms}ms interval=unknown",
                gating=True,
            )
        else:
            required_timeout_ms = 3.0 * float(actual_feedback_interval_ms)
            self._set_tracker_debug_field(
                fields,
                "feedback_timeout_gate",
                f"timeout={feedback_timeout_ms}ms req>={required_timeout_ms:.1f}ms",
                gating=not (float(feedback_timeout_ms) >= required_timeout_ms),
            )
        self._set_tracker_debug_field(
            fields,
            "require_feedback_gate",
            "production-safe" if require_feedback_advance else "bench-only diagnostic mode",
            gating=not require_feedback_advance,
        )
        self._set_tracker_debug_field(
            fields,
            "divergence_gate",
            f"diverging={bool(axis_result.diverging)} thr=({divergence_error_deg:.3f},{divergence_growth_deg:.3f},{divergence_cycles})",
            gating=bool(axis_result.diverging),
        )

    def _tracker_follow_snapback_detected(self, axis: str) -> bool:
        axis_name = str(axis or "").upper().strip()
        history = self._tracker_follow_history.get(axis_name, deque())
        if len(history) < 3:
            return False
        release_deadband_deg = float(
            self.cfg.tracker_control.release_deadband_pan_deg
            if axis_name == "PAN"
            else self.cfg.tracker_control.release_deadband_tilt_deg
        )
        snap_count = 0
        for item in list(history)[-4:]:
            command_position_deg = float(item["command_position_deg"])
            actual_mount_angle_deg = float(item["actual_mount_angle_deg"])
            camera_error_deg = abs(float(item["camera_error_deg"]))
            predicted_error_deg = abs(float(item["predicted_error_deg"]))
            if (
                abs(command_position_deg - actual_mount_angle_deg) <= 0.03
                and camera_error_deg > release_deadband_deg
                and predicted_error_deg > release_deadband_deg
            ):
                snap_count += 1
        return snap_count >= 3

    def _update_clock_label(self) -> None:
        now = datetime.now()
        self._clock_label.setText(now.strftime("%d %B %Y %H:%M:%S.%f")[:-3])

    def _reset_joystick_runtime_state(self) -> None:
        self._js_last_update_s = {"PAN": None, "TILT": None}
        self._js_last_nonzero = {"PAN": False, "TILT": False}
        self._js_motion_active = {"PAN": False, "TILT": False}
        self._js_last_motion_body = {"PAN": None, "TILT": None}
        self._js_need_resync_from_tel = {"PAN": True, "TILT": True}
        self._js_last_sent_target_deg = {"PAN": None, "TILT": None}
        self._js_axis_raw = {"PAN": 0.0, "TILT": 0.0}
        self._js_axis_filtered = {"PAN": 0.0, "TILT": 0.0}
        self._js_pending_pos_plans = {}
        self._js_pending_pos_deadline_ms = 0
        self._last_js_sent = {}
        self._set_joystick_preview_target("BOTH", None)
        self._update_joystick_feedback_widgets("PAN")
        self._update_joystick_feedback_widgets("TILT")

    def _sync_panel_state(self) -> None:
        snap = self.panel_io.snapshot()
        self._update_panel_motion_state()
        self._clear_panel_errors_on_release(snap)
        self._process_panel_inputs(snap)
        self._sync_panel_leds(snap)

    def _update_panel_motion_state(self) -> None:
        now_ms = int(time.time() * 1000)
        for axis_name, axis_state in (("PAN", self.model.pan), ("TILT", self.model.tilt)):
            moving = False
            try:
                vel = (
                    axis_state.feedback_velocity_deg_s
                    if axis_state.feedback_velocity_deg_s is not None
                    else axis_state.velocity
                )
                if vel is not None and abs(float(vel)) > 0.05:
                    moving = True
            except Exception:
                moving = False

            actual = axis_state.actual_deg
            prev = self._panel_motion_last_actual.get(axis_name)
            if actual is not None and prev is not None:
                if abs(float(actual) - float(prev)) >= 0.05:
                    self._panel_motion_seen_ms[axis_name] = now_ms
            if actual is not None:
                self._panel_motion_last_actual[axis_name] = float(actual)

            if now_ms - int(self._panel_motion_seen_ms.get(axis_name, 0) or 0) < 500:
                moving = True
            self._panel_motion_state[axis_name] = moving

        if self._panel_park_active and self._both_axes_parked() and not self._any_axis_moving():
            self._panel_park_active = False

    def _process_panel_inputs(self, snap: PanelSnapshot) -> None:
        for action in ("PARK", "LOCK", "UNLOCK"):
            panel_state = self._panel_action_state(snap, action)
            panel_id = int(panel_state.id)
            value = int(panel_state.value or 0)
            prev = int(self._panel_prev_values.get(panel_id, 0) or 0)
            self._panel_prev_values[panel_id] = value
            if value and not prev:
                self._trigger_panel_action(action)

    def _trigger_panel_action(self, action: str) -> None:
        if action == "PARK":
            self._run_park_command(source="panel")
            return
        if action in ("LOCK", "UNLOCK"):
            if not self._both_axes_parked():
                self._latch_panel_lock_error(action)
                return
            if not self._lcs_connected():
                self._latch_panel_lock_error(action, extra="LCS LINK LOST")
                return
            self._run_lock_unlock_both(lock=(action == "LOCK"), source="panel")

    def _clear_panel_errors_on_release(self, snap: PanelSnapshot) -> None:
        for action in ("LOCK", "UNLOCK"):
            value = int(self._panel_action_state(snap, action).value or 0)
            if value == 0 and self._panel_error_latch.get(action):
                self._panel_error_latch[action] = None

    def _panel_action_state(self, snap: PanelSnapshot, action: str) -> PanelElementState:
        action_key = str(action or "").upper().strip()
        for name in _PANEL_ACTION_NAME_ALIASES.get(action_key, (action_key,)):
            state = snap.inputs_by_name.get(name)
            if state is not None:
                return state
        panel_id = int(_PANEL_ACTION_IDS.get(action_key, 0))
        if panel_id > 0:
            return snap.inputs_by_id.get(panel_id, _panel_default_state(panel_id, action_key))
        return _panel_default_state(0, action_key)

    def _sync_panel_leds(self, snap: PanelSnapshot) -> None:
        slow_on = self._blink_phase(period_ms=700)
        fast_on = self._blink_phase(period_ms=220)
        pan_moving = bool(self._panel_motion_state.get("PAN")) and self._recent_panel_motion_command("PAN")
        tilt_moving = bool(self._panel_motion_state.get("TILT")) and self._recent_panel_motion_command("TILT")
        both_parked = self._both_axes_parked()
        park_blink_allowed = (int(time.time() * 1000) - int(self._panel_park_cmd_seen_ms or 0)) < 5000

        leds = {
            34: ("TRN_LOCK", self._panel_led_for_lock_axis(lock_led=True, axis="PAN", blink_fast=fast_on)),
            35: ("TRN_UNLOCK", self._panel_led_for_lock_axis(lock_led=False, axis="PAN", blink_fast=fast_on)),
            36: ("TRN_MOVE", 1 if (pan_moving and slow_on) else 0),
            37: ("ELV_LOCK", self._panel_led_for_lock_axis(lock_led=True, axis="TILT", blink_fast=fast_on)),
            38: ("ELV_UNLOCK", self._panel_led_for_lock_axis(lock_led=False, axis="TILT", blink_fast=fast_on)),
            39: ("ELV_MOVE", 1 if (tilt_moving and slow_on) else 0),
            64: ("PARK_LED", 1 if (both_parked and not self._any_axis_moving()) else (1 if (self._panel_park_active and park_blink_allowed and slow_on) else 0)),
        }
        self._panel_led_values = {led_id: int(value) for led_id, (_name, value) in leds.items()}
        self.panel_io.sync_leds(leds, force_ids={34, 35, 37, 38})

    def _panel_led_for_lock_axis(self, lock_led: bool, axis: str, blink_fast: bool) -> int:
        axis_name = "LOCK" if lock_led else "UNLOCK"
        if self._panel_error_latch.get(axis_name):
            return 1 if blink_fast else 0
        axis_key = str(axis or "").upper().strip()
        if axis_key == "PAN":
            lock_state_text = str(self.model.pan.lock_state_text or "UNKNOWN").upper().strip()
        elif axis_key == "TILT":
            lock_state_text = str(self.model.tilt.lock_state_text or "UNKNOWN").upper().strip()
        else:
            return 0

        # Telemetry-driven LED policy:
        # - LOCKED: lock LED on, unlock LED off
        # - UNLOCKED: unlock LED on, lock LED off
        # - INTERMEDIATE: both LEDs blink
        if lock_state_text == "INTERMEDIATE":
            return 1 if blink_fast else 0
        if lock_led:
            return 1 if lock_state_text == "LOCKED" else 0
        return 1 if lock_state_text == "UNLOCKED" else 0

    def _blink_phase(self, period_ms: int) -> bool:
        now_ms = int(time.time() * 1000)
        return ((now_ms // max(1, int(period_ms // 2))) % 2) == 0

    def _any_axis_moving(self) -> bool:
        return bool(self._panel_motion_state.get("PAN")) or bool(self._panel_motion_state.get("TILT"))

    def _both_axes_parked(self) -> bool:
        return self._axis_near_zero(self.model.pan) and self._axis_near_zero(self.model.tilt)

    def _axis_near_zero(self, axis_state) -> bool:
        if axis_state.actual_deg is None:
            return False
        return abs(float(axis_state.actual_deg)) <= 0.5

    def _latch_panel_lock_error(self, action: str, extra: str = "") -> None:
        details = self._lock_unlock_error_detail(action, extra)
        self._panel_error_latch[action] = details
        self._set_safety_status(details, good=False, tooltip=details)
        self.event_log.error(details)

    def _lock_unlock_error_detail(self, action: str, extra: str = "") -> str:
        pan = "-" if self.model.pan.actual_deg is None else f"{float(self.model.pan.actual_deg):+.2f}deg"
        tilt = "-" if self.model.tilt.actual_deg is None else f"{float(self.model.tilt.actual_deg):+.2f}deg"
        suffix = f" {extra}".strip()
        return f"{action} blocked: both drives must be at 0.0 deg. PAN={pan} TILT={tilt}{(' | ' + suffix) if suffix else ''}"

    def _motion_blocked_by_lock(self, axis: str, command_kind: str, reason: str = "DRIVE LOCKED") -> None:
        axis_name = str(axis or "").upper().strip() or "BOTH"
        detail = f"{axis_name} {command_kind} blocked: {reason}"
        self._set_safety_status(detail, good=False, tooltip=detail)
        now_ms = int(time.time() * 1000)
        last_ms = int(self._last_lock_alert_ms.get(axis_name, 0) or 0)
        if (now_ms - last_ms) >= 750:
            self._last_lock_alert_ms[axis_name] = now_ms
            self.event_log.error(detail)

    def _set_pending_lock_feedback(self, axis: str, lock: bool, source: str) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        self._pending_lock_feedback[axis_name] = {
            "action": "LOCK" if lock else "UNLOCK",
            "expected_state": "LOCKED" if lock else "UNLOCKED",
            "sent_ms": int(time.time() * 1000),
            "source": str(source or "ui"),
        }

    def _refresh_lock_feedback(self, axis: str | None = None) -> None:
        axes = (str(axis).upper().strip(),) if axis else ("PAN", "TILT")
        now_ms = int(time.time() * 1000)
        for axis_name in axes:
            if axis_name not in ("PAN", "TILT"):
                continue
            state = self.model.pan if axis_name == "PAN" else self.model.tilt
            self._publish_lock_state_event(axis_name, state.lock_state_text)
            pending = self._pending_lock_feedback.get(axis_name)
            if not pending:
                continue
            rx_ms = state.comms.last_rx_time_ms
            sent_ms = int(pending.get("sent_ms", 0) or 0)
            if rx_ms is None or int(rx_ms) < sent_ms:
                continue
            actual_state = str(state.lock_state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
            expected_state = str(pending.get("expected_state") or "")
            action = str(pending.get("action") or "LOCK")
            source = str(pending.get("source") or "ui")
            if actual_state == expected_state:
                detail = f"{axis_name} {action} confirmed by telemetry ({source})"
                self._set_command_status(detail, good=True, tooltip=detail)
                self.event_log.info(detail)
                self._pending_lock_feedback.pop(axis_name, None)
                continue
            if (now_ms - sent_ms) < 2500:
                continue
            detail = f"LOCK SAFETY: {axis_name} {action} feedback mismatch; telemetry={actual_state}"
            self._set_command_status(f"{axis_name} {action} feedback mismatch", good=False, tooltip=detail)
            self._set_safety_status(detail, good=False, tooltip=detail)
            self.event_log.error(detail)
            self._pending_lock_feedback.pop(axis_name, None)

    def _publish_lock_state_event(self, axis: str, lock_state_text: str) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        state_text = str(lock_state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
        if self._lock_state_event_seen.get(axis_name) == state_text:
            return
        self._lock_state_event_seen[axis_name] = state_text
        if state_text == "LOCKED":
            self.event_log.error(f"LOCK SAFETY: {axis_name} mechanically LOCKED")
        elif state_text == "INTERMEDIATE":
            self.event_log.warn(f"LOCK SAFETY: {axis_name} lock INTERMEDIATE")

    def _enforce_jog_limits(self) -> None:
        now_ms = int(time.time() * 1000)
        for axis in ("PAN", "TILT"):
            direction = int(self._jog_dir.get(axis, 0) or 0)
            if direction == 0:
                continue

            st = self.model.pan if axis == "PAN" else self.model.tilt
            actual = st.actual_deg
            if actual is None:
                continue

            drive = self._drive_cfg(axis)
            mn = float(drive.min_deg)
            mx = float(drive.max_deg)
            margin = float(self._jog_limit_margin_deg)

            a = float(actual)

            # Direction-aware safety:
            # - If already out of bounds, allow jogging back *toward* the valid range.
            # - Hold position only if jogging would move further out, or if we reach the boundary while moving outward.
            hit = False

            if a < mn:
                # Below min: only negative jog is unsafe.
                hit = direction < 0
            elif a > mx:
                # Above max: only positive jog is unsafe.
                hit = direction > 0
            else:
                # In range: stop at the edges.
                if direction > 0 and a >= (mx - margin):
                    hit = True
                elif direction < 0 and a <= (mn + margin):
                    hit = True

            if not hit:
                continue

            last_ms = int(self._last_auto_hold_ms.get(axis, 0) or 0)
            if now_ms - last_ms < 500:
                continue
            self._last_auto_hold_ms[axis] = now_ms

            self._jog_dir[axis] = 0
            if bool(self._js_last_nonzero.get(axis, False)):
                # Joystick position mode does not send an extra hold/brake-style command at limits.
                # The drive controller is expected to maintain the last commanded position itself.
                hold_ui_deg = max(mn, min(mx, a))
                self._js_target_deg[axis] = hold_ui_deg
                self._js_last_sent_target_deg[axis] = hold_ui_deg
            else:
                # UI velocity jog buttons (JOG +/-) still use HALT at limits.
                self._send_halt(axis, reason="limit")

    def _send_halt(self, axis: str, reason: str = "") -> None:
        axis = axis.upper().strip()
        if axis not in ("PAN", "TILT"):
            return
        try:
            payload = self.command_builder.build(self.command_builder.cmd_halt(axis, motion_source=MOTION_SOURCE_NORMAL))
        except Exception:
            return
        self._tag_tx(payload, "HALT", axis)
        if not self._send_command_guarded(payload, blocked_reason=f"{axis} HALT blocked: push button panel not connected"):
            return
        detail = f"{axis} HALT ({reason})".strip()
        self._set_command_status(detail, good=True, tooltip=detail)

    def _repeat_motion_body_with_normal_source(
        self,
        axis_bodies: dict[str, Optional[dict[str, Any]]],
        *,
        kind: str,
        reason: str,
    ) -> bool:
        pan_body = axis_bodies.get("PAN")
        tilt_body = axis_bodies.get("TILT")

        def _plain_motion_fields(body: Optional[dict[str, Any]]) -> Optional[dict[str, Any]]:
            if not isinstance(body, dict):
                return None
            clean = dict(body)
            clean.pop("axis", None)
            clean.pop("motion_source", None)
            return clean if clean else None

        pan_motion = _plain_motion_fields(pan_body)
        tilt_motion = _plain_motion_fields(tilt_body)
        if pan_motion is None and tilt_motion is None:
            return False

        try:
            if pan_motion is not None and tilt_motion is not None:
                now_ms = int(time.time() * 1000)
                for axis_name, body in (("PAN", pan_motion), ("TILT", tilt_motion)):
                    req = CommandRequest(
                        name="MoveToPositionDeg",
                        axis=axis_name,
                        body={**dict(body), "motion_source": MOTION_SOURCE_NORMAL},
                    )
                    payload = self.command_builder.build(req)
                    self._tag_tx(payload, kind, axis_name)
                    if not self._send_command_guarded(payload, blocked_reason=f"{axis_name} {kind} blocked: push button panel not connected"):
                        return False
                    target = body.get("target_deg")
                    if target is None:
                        continue
                    axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
                    axis_state.commanded_deg = float(target)
                    axis_state.commanded_set_ms = now_ms
                return True

            axis_name = "PAN" if pan_motion is not None else "TILT"
            motion_body = dict(pan_motion if pan_motion is not None else tilt_motion)
            req = CommandRequest(
                name="MoveToPositionDeg",
                axis=axis_name,
                body={**motion_body, "motion_source": MOTION_SOURCE_NORMAL},
            )
            payload = self.command_builder.build(req)
            self._tag_tx(payload, kind, axis_name)
            if not self._send_command_guarded(payload, blocked_reason=f"{axis_name} {kind} blocked: push button panel not connected"):
                return False
            target = motion_body.get("target_deg")
            if target is not None:
                axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
                axis_state.commanded_deg = float(target)
                axis_state.commanded_set_ms = int(time.time() * 1000)
            return True
        except Exception:
            return False

    def _reset_tracker_motion_source(self) -> None:
        if not bool(getattr(self, "_tracker_motion_active", False)):
            return
        self._tracker_motion_active = False

    def _manual_tracker_override_active(self) -> bool:
        if any(bool(v) for v in getattr(self, "_js_last_nonzero", {}).values()):
            return True
        if bool(getattr(self, "_js_pending_pos_plans", {})):
            return True
        return any(bool(v) for v in getattr(self, "_js_motion_active", {}).values())

    def _pause_tracker_for_manual_override(self, reason: str) -> None:
        if not bool(getattr(self._tracker, "enabled", False)):
            return
        self._tracker.reset_motion_state(reason)
        self._tracking.reset()
        self._reset_tracker_feedback_wait()
        self._reset_tracker_motion_source()
        self._status_tracker_mode = "WAITING"
        self._status_slew_source = "MANUAL"

    def _reset_tracker_for_manual_command(self, reason: str) -> None:
        if not bool(getattr(self._tracker, "enabled", False)):
            return
        self._tracker.reset_motion_state(reason)
        self._tracking.reset()
        self._reset_tracker_feedback_wait()
        self._reset_tracker_motion_source()
        self._status_tracker_mode = "WAITING"

    def _reset_joystick_motion_source(self, axis: str) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        js_motion_active = getattr(self, "_js_motion_active", {})
        if not bool(js_motion_active.get(axis_name, False)):
            return
        self._repeat_motion_body_with_normal_source(
            {axis_name: (getattr(self, "_js_last_motion_body", {}) or {}).get(axis_name)},
            kind="POS_HOLD",
            reason="joystick end",
        )
        js_motion_active[axis_name] = False

    def _panel_command_ready(self) -> tuple[bool, str]:
        snap = self.panel_io.snapshot()
        desc = str(snap.description or "").strip() or "PANEL DISCONNECTED"
        return bool(snap.connected), desc

    def _tracker_tx_blocked_reason(self) -> str:
        _panel_ready, panel_desc = self._panel_command_ready()
        detail = f"TRACKER TX BLOCKED: push button panel not connected [{panel_desc}]"
        self._set_command_status(detail, good=False, tooltip=detail)
        return detail

    def _send_command_guarded(self, payload: dict, blocked_reason: str = "Command blocked: push button panel not connected") -> bool:
        panel_ready, panel_desc = self._panel_command_ready()
        if not panel_ready:
            detail = f"{blocked_reason} [{panel_desc}]"
            self._set_panel_status(detail, good=False, tooltip=detail)
            return False
        self.transport.send_command(payload)
        self._note_panel_motion_command(payload)
        return True

    def _maybe_resync_js_target_from_telemetry(self, axis: str, axis_state) -> None:
        axis = axis.upper().strip()
        if axis not in ("PAN", "TILT"):
            return
        if bool(axis_state.comms.stale):
            self._js_need_resync_from_tel[axis] = True
            return
        if not bool(self._js_need_resync_from_tel.get(axis, True)):
            return
        if axis_state.actual_deg is None:
            return
        mn, mx = self._joystick_position_limits(axis)
        synced = max(mn, min(mx, float(axis_state.actual_deg)))
        self._js_target_deg[axis] = synced
        self._js_last_sent_target_deg[axis] = synced
        self._set_joystick_preview_target(axis, synced)
        self._js_need_resync_from_tel[axis] = False

    def _send_pos_hold(self, axis: str, target_ui_deg: float, reason: str = "") -> None:
        axis = axis.upper().strip()
        if axis not in ("PAN", "TILT"):
            return
        config_error = self._axis_motion_config_error(axis)
        if config_error:
            self._set_safety_status(config_error, good=False, tooltip=config_error)
            return
        axis_state = self.model.pan if axis == "PAN" else self.model.tilt
        gate = self.safety_gate.gate(axis_state, "MOVE")
        if not gate.allowed:
            self._set_safety_status(gate.reason, good=False, tooltip=gate.reason)
            return
        target_ui_deg = float(target_ui_deg)
        current_cmd = getattr(axis_state, "commanded_deg", None)
        if current_cmd is not None and abs(float(current_cmd) - target_ui_deg) < 1e-3:
            if reason:
                detail = f"{axis} HOLD ({reason})".strip()
                self._set_command_status(detail, good=True, tooltip=detail)
            return
        try:
            drive = self._drive_cfg(axis)
            req = self.command_builder.cmd_home(
                axis,
                target_deg=self._ui_deg_to_lcs_deg(axis, target_ui_deg),
                velocity=deg_per_s_to_mm_per_s(float(drive.velocity)),
                accel=deg_per_s2_to_mm_per_s2(float(drive.accel)),
                decel=deg_per_s2_to_mm_per_s2(float(drive.decel)),
                motion_source=MOTION_SOURCE_NORMAL,
            )
            payload = self.command_builder.build(req)
        except Exception:
            return
        self._tag_tx(payload, "POS_HOLD", axis)
        if not self._send_command_guarded(payload, blocked_reason=f"{axis} HOLD blocked: push button panel not connected"):
            return
        if reason:
            detail = f"{axis} HOLD ({reason})".strip()
            self._set_command_status(detail, good=True, tooltip=detail)

    def _update_net_graph(self) -> None:
        now_ms = int(time.time() * 1000)
        if now_ms - int(self._last_graph_ms) < 200:
            return
        self._last_graph_ms = now_ms

        try:
            stats = self.transport.rx_stats()
        except Exception:
            return

        if stats.last_rx_time_ms is None or stats.rx_packets <= 0:
            return

        prev = self._prev_graph_stats
        self._prev_graph_stats = (now_ms, stats)
        if prev is None:
            return

        prev_ms, prev_stats = prev
        dt_ms = max(1, int(now_ms - int(prev_ms)))
        rx_delta = int(stats.rx_packets) - int(prev_stats.rx_packets)
        lost_delta = int(stats.seq_lost) - int(prev_stats.seq_lost)
        rx_rate = max(0.0, float(rx_delta) * 1000.0 / float(dt_ms))
        denom = rx_delta + lost_delta
        loss_pct = (float(lost_delta) * 100.0 / float(denom)) if denom > 0 and lost_delta >= 0 else 0.0
        lat_ms = float(int(stats.last_latency_ms)) if stats.last_latency_ms is not None else 0.0

        try:
            self._net_graph.add_sample(rx_per_s=rx_rate, loss_pct=loss_pct, latency_ms=lat_ms)
        except Exception:
            return

    def _refresh(self) -> None:
        self._flush_pending_track_debug_feedback()
        self._refresh_lock_feedback()
        self._panel_pan.update_from(self.model.pan)
        self._panel_tilt.update_from(self.model.tilt)
        tracker_live = not bool(self.model.tracker.stale)
        # The upstream tracker already provides relative camera LOS error in degrees.
        # The CTL panel TRK box should show that raw angular error directly, not a
        # reconstructed inertial LOS angle from mount feedback + tracker error.
        self._panel_pan.set_tracker_target_deg(self._tracker_camera_error_deg("PAN") if tracker_live else None)
        self._panel_tilt.set_tracker_target_deg(self._tracker_camera_error_deg("TILT") if tracker_live else None)
        self._bite_panel.update_from(self.model.pan, self.model.tilt)
        self._drive_health_dialog.update_from(self.model.pan, self.model.tilt)

        self._refresh_net_status()
        self._refresh_bite_badges()
        self._refresh_safety()
        self._refresh_system_pages()
        self._refresh_tracker_command_debug_panel()
        self._refresh_tracker_follow_debug_panel()

    def _tracker_camera_error_deg(self, axis: str) -> Optional[float]:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return None
        error_deg = getattr(
            self.model.tracker,
            "tracker_pan_offset_deg" if axis_name == "PAN" else "tracker_tilt_offset_deg",
            None,
        )
        if error_deg is None:
            return None
        return float(error_deg)

    def _on_axis_feedback_changed(self, axis: str) -> None:
        axis_name = str(axis or "").upper().strip()
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        feedback_ms = axis_state.feedback_sample_time_ms or axis_state.comms.last_rx_time_ms
        prev_feedback_ms = self._tracker_feedback_prev_ms.get(axis_name)
        if feedback_ms is not None and prev_feedback_ms is not None:
            delta_ms = int(feedback_ms) - int(prev_feedback_ms)
            if delta_ms > 0:
                self._tracker_feedback_interval_ms[axis_name].append(int(delta_ms))
        if feedback_ms is not None:
            self._tracker_feedback_prev_ms[axis_name] = int(feedback_ms)
        self._refresh_lock_feedback(axis_name)
        if axis_name == "PAN":
            self._panel_pan.update_live_feedback(self.model.pan)
        elif axis_name == "TILT":
            self._panel_tilt.update_live_feedback(self.model.tilt)
        self._maybe_run_tracker_feedback_microstep()

    def _maybe_run_tracker_feedback_microstep(self) -> None:
        return

    def refresh_view(self) -> None:
        """Refresh visible widgets from the latest model snapshot.

        This is intentionally separate from the slower heartbeat loop so high-rate
        telemetry can update the operator display without coupling repaint cadence
        to control/maintenance tasks.
        """
        self._refresh()

    def _refresh_system_pages(self) -> None:
        tracker = self.model.tracker
        camera = self.model.camera
        tracker_live = not bool(tracker.stale)
        camera_live = not bool(camera.stale)
        tracker_color = "#2ecc71" if tracker_live else "#f1c40f"
        tracker_tooltip = "\n".join(
            [
                f"Tracker Telemetry: {'LIVE' if tracker_live else 'STALE'}",
                f"Seq: {_fmt_int(tracker.seq)}",
                f"Camera ID: {_fmt_int(tracker.camera_id)}",
                f"Age: {_fmt_last_rx(tracker.last_rx_time_ms)}",
            ]
        )
        self._badge_tracker.set_state(tracker_color, tooltip=tracker_tooltip)

        cam = self._page_fields.get("CAM", {})
        cam.get("day_ret", QLabel()).setText(_fmt_pair(camera.day_ret_x, camera.day_ret_y))
        cam.get("day_fov", QLabel()).setText(_fmt_fov(camera.day_fov_code, camera.day_fov_deg))
        cam.get("low_light_ret", QLabel()).setText(_fmt_pair(camera.low_light_ret_x, camera.low_light_ret_y))
        cam.get("low_light_fov", QLabel()).setText(_fmt_fov(camera.low_light_fov_code, camera.low_light_fov_deg))
        cam.get("thermal_ret", QLabel()).setText(_fmt_pair(camera.thermal_ret_x, camera.thermal_ret_y))
        cam.get("thermal_fov", QLabel()).setText(_fmt_fov(camera.thermal_fov_code, camera.thermal_fov_deg))
        cam.get("thermal_nuc", QLabel()).setText(_fmt_int(camera.thermal_nuc_status))
        cam.get("lrf_range", QLabel()).setText(_fmt_float_value(camera.lrf_range, " m"))
        cam.get("seq", QLabel()).setText(_fmt_int(camera.seq))
        cam.get("camera_id", QLabel()).setText(_fmt_int(camera.camera_id))
        cam.get("track_cam_id", QLabel()).setText(_fmt_track_camera_name(camera.track_cam_id))
        cam.get("tracker_enable_mode", QLabel()).setText(_fmt_int(camera.tracker_enable_mode))
        cam.get("track_mode", QLabel()).setText(_fmt_int(camera.track_mode))
        cam.get("track_type", QLabel()).setText(_fmt_int(camera.track_type))
        cam.get("detection_mode", QLabel()).setText(_fmt_int(camera.detection_mode))
        cam.get("tracker_ret", QLabel()).setText(_fmt_pair(camera.tracker_ret_x, camera.tracker_ret_y))
        cam.get("tracker_bb", QLabel()).setText(_fmt_pair(camera.tracker_bb_w, camera.tracker_bb_h))
        cam.get("tracker_pan_err", QLabel()).setText(_fmt_float_value(camera.tracker_pan_err, " px"))
        cam.get("tracker_tilt_err", QLabel()).setText(_fmt_float_value(camera.tracker_tilt_err, " px"))
        cam.get("tracker_version", QLabel()).setText(_fmt_int(camera.version))
        cam.get("tracker_slew_status", QLabel()).setText(_fmt_text(self._tracker.last_reason))
        cam.get("tracker_link", QLabel()).setText("LIVE" if camera_live else "STALE")
        cam.get("sys_temp", QLabel()).setText(_fmt_sys_temp(camera.sys_temp))
        cam.get("gps", QLabel()).setText(_fmt_gps(camera))
        cam.get("altitude", QLabel()).setText(_fmt_float_value(camera.alt_m, " m"))
        cam.get("power_day", QLabel()).setText(_fmt_power_state(camera.pwr_day_on))
        cam.get("power_plcb", QLabel()).setText(_fmt_power_state(camera.pwr_plcb_on))
        cam.get("power_thermal", QLabel()).setText(_fmt_power_state(camera.pwr_thermal_on))
        cam.get("power_lrf", QLabel()).setText(_fmt_power_state(camera.pwr_lrf_on))
        cam.get("power_overall", QLabel()).setText(_fmt_int(camera.pwr_overall))

        imu = self.model.imu
        imu_fields = self._page_fields.get("IMU", {})
        nav1 = imu.nav_para1 or {}
        sens = imu.sens_para or {}
        gps = imu.gps_para or {}
        pure = imu.pure_ins or {}
        nav2 = imu.nav_para2 or {}
        dev = imu.dev_info or {}
        imu_fields.get("imu_link", QLabel()).setText("LIVE" if not imu.stale else "STALE")
        imu_fields.get("imu_time", QLabel()).setText(_fmt_imu_time(nav1.get("t")))
        imu_fields.get("imu_roll", QLabel()).setText(_fmt_list_item(nav1.get("euler_deg"), 0, " deg"))
        imu_fields.get("imu_pitch", QLabel()).setText(_fmt_list_item(nav1.get("euler_deg"), 1, " deg"))
        imu_fields.get("imu_heading", QLabel()).setText(_fmt_list_item(nav1.get("euler_deg"), 2, " deg"))
        imu_fields.get("imu_vned", QLabel()).setText(_fmt_vector(nav1.get("vned"), " m/s"))
        imu_fields.get("imu_wgs84", QLabel()).setText(_fmt_wgs84(nav1.get("wgs84")))
        imu_fields.get("imu_ins", QLabel()).setText(_fmt_text(nav1.get("ins")))
        imu_fields.get("imu_hw", QLabel()).setText(_fmt_text(nav1.get("hw")))
        imu_fields.get("imu_temp", QLabel()).setText(_fmt_float_value(_as_float(sens.get("temp")), " C"))
        imu_fields.get("imu_ang_rate", QLabel()).setText(_fmt_vector(sens.get("ang_dps"), " dps"))
        imu_fields.get("imu_accel", QLabel()).setText(_fmt_vector(sens.get("acc_mps2"), " m/s2"))
        imu_fields.get("imu_mag", QLabel()).setText(_fmt_vector(sens.get("mag_mg"), " mG"))
        imu_fields.get("imu_euler_rate", QLabel()).setText(_fmt_vector(sens.get("euler_rate_dps"), " dps"))
        imu_fields.get("imu_baro_p", QLabel()).setText(_fmt_float_value(_as_float(_dict_get(sens.get("baro"), "p_pa")), " Pa"))
        imu_fields.get("imu_baro_t", QLabel()).setText(_fmt_float_value(_as_float(_dict_get(sens.get("baro"), "t_c")), " C"))
        imu_fields.get("imu_baro_alt", QLabel()).setText(_fmt_float_value(_as_float(_dict_get(sens.get("baro"), "alt_m")), " m"))
        imu_fields.get("imu_gps_time", QLabel()).setText(_fmt_imu_time(gps.get("t")))
        imu_fields.get("imu_gps_wgs84", QLabel()).setText(_fmt_wgs84(gps.get("wgs84")))
        imu_fields.get("imu_gps_dop", QLabel()).setText(_fmt_dop(gps.get("dop")))
        imu_fields.get("imu_gps_status", QLabel()).setText(_fmt_text(gps.get("status")))
        imu_fields.get("imu_pure_angles", QLabel()).setText(_fmt_vector(pure.get("angles_deg"), " deg"))
        imu_fields.get("imu_pure_vel", QLabel()).setText(_fmt_vector(pure.get("vel_mps"), " m/s"))
        imu_fields.get("imu_pure_pos", QLabel()).setText(_fmt_vector(pure.get("pos_m"), " m"))
        imu_fields.get("imu_quat", QLabel()).setText(_fmt_vector(nav2.get("q"), ""))
        imu_fields.get("imu_ecef", QLabel()).setText(_fmt_vector(nav2.get("ecef"), " m"))
        imu_fields.get("imu_dev_model", QLabel()).setText(_fmt_text(dev.get("model")))
        imu_fields.get("imu_dev_serial", QLabel()).setText(_fmt_text(dev.get("serial")))
        imu_fields.get("imu_dev_versions", QLabel()).setText(_fmt_hw_fw(dev.get("hw"), dev.get("fw")))

        drv = self._page_fields.get("DRV", {})
        drv.get("pan_telemetry", QLabel()).setText("STALE" if self.model.pan.comms.stale else "LIVE")
        drv.get("pan_drive", QLabel()).setText(_fmt_yes_no(self.model.pan.drive_connected))
        drv.get("pan_enabled", QLabel()).setText(_fmt_yes_no(self.model.pan.enabled))
        drv.get("pan_system_ok", QLabel()).setText(_fmt_system_ok_value(self.model.pan.system_healthy()))
        drv.get("pan_actual", QLabel()).setText(_fmt_deg(self.model.pan.actual_deg))
        drv.get("pan_current", QLabel()).setText(_fmt_float_value(self.model.pan.motor_current, " A"))
        drv.get("tilt_telemetry", QLabel()).setText("STALE" if self.model.tilt.comms.stale else "LIVE")
        drv.get("tilt_drive", QLabel()).setText(_fmt_yes_no(self.model.tilt.drive_connected))
        drv.get("tilt_enabled", QLabel()).setText(_fmt_yes_no(self.model.tilt.enabled))
        drv.get("tilt_system_ok", QLabel()).setText(_fmt_system_ok_value(self.model.tilt.system_healthy()))
        drv.get("tilt_actual", QLabel()).setText(_fmt_deg(self.model.tilt.actual_deg))
        drv.get("tilt_current", QLabel()).setText(_fmt_float_value(self.model.tilt.motor_current, " A"))

    def _show_drive_health(self) -> None:
        self._drive_health_dialog.update_from(self.model.pan, self.model.tilt)
        self._drive_health_dialog.show()
        self._drive_health_dialog.raise_()
        self._drive_health_dialog.activateWindow()

    def _refresh_net_status(self) -> None:
        state = (self.model.link_state or "").upper().strip()
        lost = state == "LOST" or state == ""
        connected = not lost
        self._last_lcs_connected = connected

        # Link badge follows the same "lost vs not lost" semantics to avoid flicker at high rates.
        color = "#b00020" if lost else "#2ecc71"
        tooltip_lines = [
            f"LCS Link: {state or '-'}",
            _fmt_meta("PAN", self.model.pan),
            _fmt_meta("TILT", self.model.tilt),
        ]

        now_ms = int(time.time() * 1000)
        if now_ms - int(self._last_net_ui_ms) < 500:
            self._badge_link.set_state(color, tooltip="\n".join(tooltip_lines))
            self._set_system_status(f"LINK {state or 'LOST'}", good=connected, tooltip="\n".join(tooltip_lines))
            return
        self._last_net_ui_ms = now_ms

        try:
            stats = self.transport.rx_stats()
        except Exception:
            self._badge_link.set_state(color, tooltip="\n".join(tooltip_lines))
            self._set_system_status(f"LINK {state or 'LOST'}", good=connected, tooltip="\n".join(tooltip_lines))
            return

        # Compute rates/loss over the last UI window.
        prev = self._prev_rx_stats
        self._prev_rx_stats = (now_ms, stats)

        if stats.last_rx_time_ms is None or stats.rx_packets <= 0:
            tooltip_lines.append("Telemetry: no RX")
            self._badge_link.set_state(color, tooltip="\n".join(tooltip_lines))
            self._set_system_status(f"LINK {state or 'LOST'}", good=connected, tooltip="\n".join(tooltip_lines))
            return

        age_ms = max(0, now_ms - int(stats.last_rx_time_ms))
        raw_delay_ms = stats.last_raw_delay_ms
        skew_est_ms = stats.clock_skew_est_ms
        lat_ms = int(stats.last_latency_ms) if stats.last_latency_ms is not None else None

        rx_rate = None
        loss_pct = None
        drop_delta = None
        if prev is not None:
            prev_ms, prev_stats = prev
            dt_ms = max(1, int(now_ms - int(prev_ms)))
            rx_delta = int(stats.rx_packets) - int(prev_stats.rx_packets)
            lost_delta = int(stats.seq_lost) - int(prev_stats.seq_lost)
            drops_now = int(stats.dropped_out_of_order) + int(stats.dropped_stale) + int(stats.dropped_decode) + int(stats.dropped_bad_json)
            drops_prev = (
                int(prev_stats.dropped_out_of_order)
                + int(prev_stats.dropped_stale)
                + int(prev_stats.dropped_decode)
                + int(prev_stats.dropped_bad_json)
            )
            drop_delta = max(0, drops_now - drops_prev)
            rx_rate = max(0.0, float(rx_delta) * 1000.0 / float(dt_ms))
            denom = rx_delta + lost_delta
            if denom > 0 and lost_delta >= 0:
                loss_pct = float(lost_delta) * 100.0 / float(denom)

        parts = [f"age {age_ms}ms"]
        if lat_ms is not None:
            parts.append(f"lat {int(lat_ms)}ms")
        if loss_pct is not None:
            parts.append(f"loss {loss_pct:.1f}%")
        if rx_rate is not None:
            parts.append(f"rx {rx_rate:.0f}/s")
        if drop_delta is not None and drop_delta > 0:
            parts.append(f"drop {drop_delta}")
        tooltip_lines.append("Telemetry: " + "  ".join(parts))
        tooltip_lines.extend(
            [
                f"Packets: {stats.rx_packets}",
                f"Seq lost: {stats.seq_lost}",
                f"Dropped: ooo={stats.dropped_out_of_order} stale={stats.dropped_stale} decode={stats.dropped_decode} json={stats.dropped_bad_json}",
                f"Last age: {age_ms} ms",
                (f"Raw (rx_ms - tx_ms): {int(raw_delay_ms)} ms" if raw_delay_ms is not None else "Raw (rx_ms - tx_ms): -"),
                (f"Clock skew (est): {int(skew_est_ms)} ms" if skew_est_ms is not None else "Clock skew (est): pending"),
                (f"Latency (skew-corrected): {int(lat_ms)} ms" if lat_ms is not None else "Latency (skew-corrected): -"),
            ]
        )
        self._badge_link.set_state(color, tooltip="\n".join(tooltip_lines))
        summary = f"LINK {state or 'LOST'}"
        self._set_system_status(summary, good=connected, tooltip="\n".join(tooltip_lines))

    def _refresh_link_badge(self) -> None:
        # Back-compat (no longer used directly; kept to avoid churn for callers).
        state = (self.model.link_state or "").upper().strip()
        if state == "OK":
            color = "#2ecc71"
        elif state == "STALE":
            color = "#f1c40f"
        else:
            color = "#b00020"

        tooltip = "\n".join(
            [
                f"LCS Link: {state or '-'}",
                _fmt_meta("PAN", self.model.pan),
                _fmt_meta("TILT", self.model.tilt),
            ]
        )
        self._badge_link.set_state(color, tooltip=tooltip)

    def _refresh_bite_badges(self) -> None:
        for badge, axis in ((self._badge_pan_bite, self.model.pan), (self._badge_tilt_bite, self.model.tilt)):
            _state, color, tooltip = self._axis_bite_summary(axis)
            badge.set_state(color, tooltip=tooltip)

    def _axis_bite_summary(self, axis_state) -> tuple[str, str, str]:
        if axis_state.comms.stale:
            state = "STALE"
            color = "#374151"
        else:
            healthy = axis_state.system_healthy()
            if axis_state.is_critical_fault_active(self.cfg.safety.critical_fault_fields):
                state = "CRIT"
                color = "#b00020"
            elif healthy is True:
                state = "OK"
                color = "#2ecc71"
            elif healthy is False:
                state = "FAULT"
                color = "#b00020"
            else:
                state = "UNK"
                color = "#f1c40f"

        faults = axis_state.faults or {}
        active_faults = [k for k, v in faults.items() if int(v or 0) != 0 and k != "system_ok"]
        active_faults.sort()

        raw = getattr(axis_state, "fault_raw_code", None)
        raw_line = f"RAW: 0x{int(raw) & 0xFFFF:04X}" if raw is not None else "RAW: -"

        tooltip_lines: list[str] = [f"{axis_state.axis_name} BITE: {state}", raw_line]

        if "system_ok" in faults:
            try:
                system_ok = int(faults.get("system_ok") or 0)
                tooltip_lines.append(f"System Healthy: {'YES' if system_ok != 0 else 'NO'}")
            except Exception:
                pass

        if active_faults:
            tooltip_lines.append("Active faults:")
            max_lines = 18
            for k in active_faults[:max_lines]:
                v = int(faults.get(k) or 0)
                crit = " (CRIT)" if k in self.cfg.safety.critical_fault_fields else ""
                tooltip_lines.append(f"- {k}={v}{crit}")
            if len(active_faults) > max_lines:
                tooltip_lines.append(f"... {len(active_faults) - max_lines} more")
        else:
            tooltip_lines.append("Active faults: none")

        tooltip_lines.append(_fmt_meta(axis_state.axis_name, axis_state))
        tooltip = "\n".join(tooltip_lines)
        return state, color, tooltip

    def _refresh_safety(self) -> None:
        pan_summary, pan_sev = self.safety_gate.axis_summary(self.model.pan)
        tilt_summary, tilt_sev = self.safety_gate.axis_summary(self.model.tilt)
        cam = self._page_fields.get("CAM", {})

        self._panel_pan.setTitle(f"PAN  [{pan_summary}]")
        self._panel_tilt.setTitle(f"TILT  [{tilt_summary}]")

        self._gate_panel(self._panel_pan, self.model.pan)
        self._gate_panel(self._panel_tilt, self.model.tilt)

        # Lock/Unlock are LCS-level actions: only depend on link availability.
        lcs_ok = self._lcs_connected()
        self._panel_pan.set_command_enabled("LOCK", lcs_ok)
        self._panel_pan.set_command_enabled("UNLOCK", lcs_ok)
        self._panel_tilt.set_command_enabled("LOCK", lcs_ok)
        self._panel_tilt.set_command_enabled("UNLOCK", lcs_ok)

        crit_msgs = []
        for axis in (self.model.pan, self.model.tilt):
            if axis.comms.stale:
                crit_msgs.append(f"{axis.axis_name}: COMMS LOST")
            if axis.is_critical_fault_active(self.cfg.safety.critical_fault_fields):
                active = []
                for k in self.cfg.safety.critical_fault_fields:
                    try:
                        if int((axis.faults or {}).get(k, 0) or 0) != 0:
                            active.append(_fault_label(k))
                    except Exception:
                        continue
                suffix = ""
                if active:
                    suffix = " | " + " | ".join(active[:3]) + (f" | +{len(active) - 3}" if len(active) > 3 else "")
                crit_msgs.append(f"{axis.axis_name}: CRITICAL FAULT{suffix}")
            if axis.estop_active:
                crit_msgs.append("ESTOP ACTIVE")
        if crit_msgs:
            detail = " | ".join(crit_msgs)
            self._set_safety_status(detail, good=False, tooltip=detail)
            cam.get("safety_overall", QLabel()).setText(detail)
        else:
            self._set_safety_status("READY", good=True)
            cam.get("safety_overall", QLabel()).setText("READY")
        cam.get("safety_pan", QLabel()).setText(pan_summary)
        cam.get("safety_tilt", QLabel()).setText(tilt_summary)

    def _gate_panel(self, panel: DrivePanel, axis_state) -> None:
        for kind in (
            "ESTOP",
            "ENABLE",
            "DISABLE",
            "HALT",
            "RESET",
            "HOME",
            "STEP_PLUS",
            "STEP_MINUS",
            "MOVE",
            "JOG_PLUS",
            "JOG_MINUS",
        ):
            command_kind = _kind_to_gate(kind)
            res = self.safety_gate.gate(axis_state, command_kind)
            allowed = bool(res.allowed)

            # Interlocks based on current drive state (best-effort).
            if kind == "ENABLE":
                allowed = allowed and (not bool(axis_state.enabled))
            elif kind == "DISABLE":
                allowed = allowed and bool(axis_state.enabled)
            panel.set_command_enabled(kind, allowed, danger=(res.severity == "CRIT"))

    def _on_ui_command(self, cmd: UiCommand) -> None:
        if cmd.kind in ("LOCK", "UNLOCK"):
            if not self._lcs_connected():
                self._set_system_status("LCS LINK LOST", good=False)
                return
            axis_state = self.model.pan if cmd.axis == "PAN" else self.model.tilt
            parked = axis_state.actual_deg is not None and abs(float(axis_state.actual_deg)) <= 0.2
            if not parked:
                pos = _fmt_deg(axis_state.actual_deg)
                detail = f"{cmd.axis} {cmd.kind} blocked: drive must be at 0.0 deg. {cmd.axis}={pos}"
                self._set_safety_status(detail, good=False, tooltip=detail)
                return
            self._do_lock_unlock(cmd.axis, lock=(cmd.kind == "LOCK"))
            return

        if cmd.kind == "ESTOP":
            self._reset_tracker_for_manual_command("ESTOP")
            self._issue_estop(cmd.axis)
            return

        axis_state = self.model.pan if cmd.axis == "PAN" else self.model.tilt
        gate_kind = _kind_to_gate(cmd.kind)
        gate = self.safety_gate.gate(axis_state, gate_kind)
        if not gate.allowed:
            if gate.reason.startswith("DRIVE LOCK"):
                self._motion_blocked_by_lock(cmd.axis, cmd.kind, gate.reason)
            else:
                self._set_safety_status(gate.reason, good=False, tooltip=gate.reason)
            return

        if cmd.kind in ("MOVE", "STEP_PLUS", "STEP_MINUS", "HOME", "JOG_PLUS", "JOG_MINUS"):
            config_error = self._axis_motion_config_error(cmd.axis)
            if config_error:
                self._set_safety_status(config_error, good=False, tooltip=config_error)
                return
            self._reset_tracker_for_manual_command(f"{cmd.kind} OVERRIDE")

        if cmd.kind == "HALT":
            self._jog_dir[cmd.axis] = 0
            self._reset_tracker_for_manual_command("HALT OVERRIDE")

        if cmd.kind in ("JOG_PLUS", "JOG_MINUS"):
            detail = self._manual_jog_block_reason(cmd.axis, axis_state, +1 if cmd.kind == "JOG_PLUS" else -1)
            if detail:
                self._set_safety_status(detail, good=False, tooltip=detail)
                return

        if cmd.kind in ("STEP_PLUS", "STEP_MINUS"):
            drive = self._drive_cfg(cmd.axis)

            # STEP should accumulate from the last commanded step target, not raw feedback.
            # Actual feedback may lag or stick momentarily on some drives, which would cause
            # repeated presses to resend the same endpoint instead of advancing.
            base = axis_state.commanded_deg
            if base is None:
                base = axis_state.actual_deg
            if base is None:
                base = 0.0

            step_delta = float(drive.step_deg) * (1.0 if cmd.kind == "STEP_PLUS" else -1.0)
            target = float(base) + float(step_delta)
            target = max(float(drive.min_deg), min(float(drive.max_deg), float(target)))

            try:
                req = self.command_builder.cmd_move_to_position_deg(
                    cmd.axis,
                    self._ui_deg_to_lcs_deg(cmd.axis, target),
                    deg_per_s_to_mm_per_s(float(drive.velocity)),
                    deg_per_s2_to_mm_per_s2(float(drive.accel)),
                    deg_per_s2_to_mm_per_s2(float(drive.decel)),
                    motion_source=MOTION_SOURCE_STEP,
                )
                payload = self.command_builder.build(req)
            except Exception as e:
                detail = f"Bad command: {e}"
                self._set_command_status(detail, good=False, tooltip=detail)
                return

            self._tag_tx(payload, cmd.kind, cmd.axis)
            if not self._send_command_guarded(
                payload, blocked_reason=f"{cmd.axis} {cmd.kind} blocked: push button panel not connected"
            ):
                return
            axis_state.commanded_deg = float(target)
            axis_state.commanded_set_ms = int(time.time() * 1000)
            self._refresh()
            return

        req = self._ui_to_request(cmd, axis_state)
        if req is None:
            detail = f"Command not supported: {cmd.kind}"
            self._set_command_status(detail, good=False, tooltip=detail)
            return
        try:
            payload = self.command_builder.build(req)
        except Exception as e:
            detail = f"Bad command: {e}"
            self._set_command_status(detail, good=False, tooltip=detail)
            return

        self._tag_tx(payload, cmd.kind, cmd.axis)
        if not self._send_command_guarded(
            payload, blocked_reason=f"{cmd.axis} {cmd.kind} blocked: push button panel not connected"
        ):
            return
        if cmd.kind == "HOME":
            axis_state.commanded_deg = 0.0
            axis_state.commanded_set_ms = int(time.time() * 1000)
        if cmd.kind == "MOVE" and cmd.target_deg is not None:
            axis_state.commanded_deg = float(cmd.target_deg)
            axis_state.commanded_set_ms = int(time.time() * 1000)
        if cmd.kind == "JOG_PLUS":
            self._jog_dir[cmd.axis] = +1
        elif cmd.kind == "JOG_MINUS":
            self._jog_dir[cmd.axis] = -1
        self._optimistic_update(axis_state, cmd)

    def _manual_jog_block_reason(self, axis: str, axis_state, direction: int) -> str:
        axis = str(axis or "").upper().strip()
        if axis not in ("PAN", "TILT"):
            return "INVALID AXIS"

        config_error = self._axis_motion_config_error(axis)
        if config_error:
            return config_error

        drive = self._drive_cfg(axis)
        margin = max(0.0, float(self._jog_limit_margin_deg))
        current_deg = axis_state.actual_deg
        moving_positive = int(direction) >= 0

        if moving_positive and bool(axis_state.limit_max_active):
            return f"{axis} LIMIT ACTIVE"
        if (not moving_positive) and bool(axis_state.limit_min_active):
            return f"{axis} LIMIT ACTIVE"

        if current_deg is None or not self._motion_feedback_fresh(axis_state):
            return f"{axis} JOG BLOCKED: TELEMETRY STALE"

        current = float(current_deg)
        min_deg = float(drive.min_deg)
        max_deg = float(drive.max_deg)

        if current < min_deg:
            return f"{axis} JOG BLOCKED: BELOW MIN LIMIT" if not moving_positive else ""
        if current > max_deg:
            return f"{axis} JOG BLOCKED: ABOVE MAX LIMIT" if moving_positive else ""

        if moving_positive and current >= (max_deg - margin):
            return f"{axis} JOG BLOCKED: MAX LIMIT"
        if (not moving_positive) and current <= (min_deg + margin):
            return f"{axis} JOG BLOCKED: MIN LIMIT"
        return ""

    def _ui_to_request(self, cmd: UiCommand, axis_state) -> Optional[CommandRequest]:
        axis = cmd.axis
        if cmd.kind == "ENABLE":
            return self.command_builder.cmd_enable(axis)
        if cmd.kind == "DISABLE":
            return self.command_builder.cmd_disable(axis)
        if cmd.kind == "HALT":
            return self.command_builder.cmd_halt(axis, motion_source=MOTION_SOURCE_NORMAL)
        if cmd.kind == "RESET":
            return self.command_builder.cmd_reset(axis)
        if cmd.kind == "HOME":
            return self._build_home_request(axis)
        if cmd.kind == "STEP_PLUS":
            return None
        if cmd.kind == "STEP_MINUS":
            return None
        if cmd.kind == "MOVE":
            target = float(cmd.target_deg or 0.0)
            drive = self._drive_cfg(axis)
            target = max(drive.min_deg, min(drive.max_deg, target))
            base = axis_state.actual_deg
            if base is None:
                base = axis_state.commanded_deg
            if base is None:
                base = 0.0
            return self.command_builder.cmd_move_to_position_deg(
                axis,
                self._ui_deg_to_lcs_deg(axis, target),
                deg_per_s_to_mm_per_s(float(drive.velocity)),
                deg_per_s2_to_mm_per_s2(drive.accel),
                deg_per_s2_to_mm_per_s2(drive.decel),
                motion_source=MOTION_SOURCE_NORMAL,
            )
        if cmd.kind == "JOG_PLUS":
            drive = self._drive_cfg(axis)
            return self.command_builder.cmd_velocity(
                axis,
                deg_per_s_to_mm_per_s(self._ui_deg_s_to_lcs_deg_s(axis, +drive.velocity)),
                deg_per_s2_to_mm_per_s2(drive.accel),
                deg_per_s2_to_mm_per_s2(drive.decel),
                motion_source=MOTION_SOURCE_JOG,
            )
        if cmd.kind == "JOG_MINUS":
            drive = self._drive_cfg(axis)
            return self.command_builder.cmd_velocity(
                axis,
                deg_per_s_to_mm_per_s(self._ui_deg_s_to_lcs_deg_s(axis, -drive.velocity)),
                deg_per_s2_to_mm_per_s2(drive.accel),
                deg_per_s2_to_mm_per_s2(drive.decel),
                motion_source=MOTION_SOURCE_JOG,
            )
        if cmd.kind == "ESTOP":
            return self.command_builder.cmd_estop(axis)
        return None

    def _drive_cfg(self, axis: str):
        return self.cfg.drive_pan if axis == "PAN" else self.cfg.drive_tilt

    def _axis_motion_config_error(self, axis: str) -> str:
        err = getattr(self.cfg, "axis_limit_error", None)
        if callable(err):
            return str(err(axis) or "")
        drive = self._drive_cfg(axis)
        if float(drive.min_deg) > float(drive.max_deg):
            return (
                f"{str(axis or '').upper().strip()} CONFIG INVALID: "
                f"min_deg ({float(drive.min_deg):.3f}) > max_deg ({float(drive.max_deg):.3f})"
            )
        return ""

    def _joystick_cfg(self, axis: str):
        return self.cfg.joystick_pan if axis == "PAN" else self.cfg.joystick_tilt

    def _joystick_motion_limits(self, axis: str) -> tuple[float, float, float]:
        drive = self._drive_cfg(axis)
        joy = self._joystick_cfg(axis)
        velocity = float(getattr(joy, "velocity", drive.velocity))
        accel = float(getattr(joy, "accel", drive.accel))
        decel = float(getattr(joy, "decel", drive.decel))
        return velocity, accel, decel

    def _joystick_position_limits(self, axis: str) -> tuple[float, float]:
        drive = self._drive_cfg(axis)
        return float(drive.min_deg), float(drive.max_deg)

    def _motion_feedback_fresh(self, axis_state) -> bool:
        if bool(axis_state.comms.stale):
            return False
        last_rx = axis_state.comms.last_rx_time_ms
        if last_rx is None:
            return False
        now_ms = int(time.time() * 1000)
        fresh_window_ms = max(100, min(int(self.cfg.transport.staleness_ms), 250))
        return (now_ms - int(last_rx)) <= fresh_window_ms

    def _ui_deg_to_lcs_deg(self, axis: str, ui_deg: float) -> float:
        ui_target_deg = float(ui_deg)
        # The drive command interface already accepts signed engineering degrees
        # for MoveToPositionDeg. Do not wrap UI targets into absolute 0..360
        # encoder space here; doing so causes tracking commands such as -53 deg
        # to be transmitted as 307 deg and breaks the closed-loop behavior.
        log.info("CMD %s ui_deg=%.2f drive_deg=%.2f", axis, ui_target_deg, ui_target_deg)
        return float(ui_target_deg)

    def _ui_deg_s_to_lcs_deg_s(self, axis: str, ui_deg_s: float) -> float:
        return float(ui_deg_s)

    def _optimistic_update(self, axis_state, cmd: UiCommand) -> None:
        if cmd.kind == "ENABLE":
            axis_state.enabled = True
        elif cmd.kind == "DISABLE":
            axis_state.enabled = False
        elif cmd.kind == "RESET":
            axis_state.estop_active = False
        self._refresh()

    def _build_home_request(self, axis: str) -> CommandRequest:
        config_error = self._axis_motion_config_error(axis)
        if config_error:
            raise ValueError(config_error)
        drive = self._drive_cfg(axis)
        home = self.cfg.home_pan if axis == "PAN" else self.cfg.home_tilt
        target_ui_deg = max(float(drive.min_deg), min(float(drive.max_deg), 0.0))
        v_mm_s = deg_per_s_to_mm_per_s(float(home.velocity))
        a_mm_s2 = deg_per_s2_to_mm_per_s2(float(home.accel))
        d_mm_s2 = deg_per_s2_to_mm_per_s2(float(home.accel))
        return self.command_builder.cmd_home(
            axis,
            target_deg=self._ui_deg_to_lcs_deg(axis, target_ui_deg),
            velocity=v_mm_s,
            accel=a_mm_s2,
            decel=d_mm_s2,
            motion_source=MOTION_SOURCE_NORMAL,
        )

    def _build_home_plan(self, axis: str) -> dict:
        axis = str(axis or "").upper().strip()
        axis_state = self.model.pan if axis == "PAN" else self.model.tilt
        req = self._build_home_request(axis)
        return {
            "axis": axis,
            "axis_state": axis_state,
            "target_ui_deg": 0.0,
            "body": dict(req.body),
        }

    def _send_dual_position_command(self, kind: str, pan_plan: dict, tilt_plan: dict) -> bool:
        now_ms = int(time.time() * 1000)
        for axis_name, plan in (("PAN", pan_plan), ("TILT", tilt_plan)):
            try:
                req = CommandRequest(name="MoveToPositionDeg", axis=axis_name, body=dict(plan["body"]))
                payload = self.command_builder.build(req)
            except Exception:
                return False
            self._tag_tx(payload, kind, axis_name)
            if not self._send_command_guarded(payload, blocked_reason=f"{axis_name} {kind} blocked: push button panel not connected"):
                return False
            axis_state = plan["axis_state"]
            axis_state.commanded_deg = float(plan["target_ui_deg"])
            axis_state.commanded_set_ms = now_ms
        return True

    def _run_park_command(self, source: str) -> None:
        if not self._lcs_connected():
            self._set_system_status("LCS LINK LOST", good=False)
            return
        for axis_name, axis_state in (("PAN", self.model.pan), ("TILT", self.model.tilt)):
            gate = self.safety_gate.gate(axis_state, "HOME")
            if not gate.allowed:
                detail = f"PARK blocked on {axis_name}: {gate.reason}"
                self._set_safety_status(detail, good=False, tooltip=detail)
                return

        try:
            pan_plan = self._build_home_plan("PAN")
            tilt_plan = self._build_home_plan("TILT")
            if not self._send_dual_position_command(
                "PARK",
                pan_plan,
                tilt_plan,
            ):
                return
        except Exception as e:
            detail = f"PARK failed: {e}"
            self._set_command_status(detail, good=False, tooltip=detail)
            return

        self._panel_park_active = True
        detail = f"PARK requested ({source})"
        self._set_command_status(detail, good=True, tooltip=detail)
        self._refresh()

    def _run_lock_unlock_both(self, lock: bool, source: str) -> None:
        action = "LOCK" if lock else "UNLOCK"
        try:
            for axis_name in ("PAN", "TILT"):
                if axis_name == "PAN":
                    req = self.command_builder.cmd_pan_lock() if lock else self.command_builder.cmd_pan_unlock()
                else:
                    req = self.command_builder.cmd_tilt_lock() if lock else self.command_builder.cmd_tilt_unlock()
                payload = self.command_builder.build(req)
                self._tag_tx(payload, action, axis_name)
                if not self._send_command_guarded(
                    payload, blocked_reason=f"{action} blocked: push button panel not connected"
                ):
                    return
                self._set_pending_lock_feedback(axis_name, lock, source)
        except Exception as e:
            detail = f"{action} failed: {e}"
            self._set_command_status(detail, good=False, tooltip=detail)
            return

        self._panel_lock_state = None
        detail = f"{action} sent ({source}); waiting for telemetry"
        self._set_command_status(detail, good=True, tooltip=detail)
        self._refresh()

    def _do_lock_unlock(self, axis: str, lock: bool) -> None:
        try:
            if axis == "PAN":
                req = self.command_builder.cmd_pan_lock() if lock else self.command_builder.cmd_pan_unlock()
            else:
                req = self.command_builder.cmd_tilt_lock() if lock else self.command_builder.cmd_tilt_unlock()
            payload = self.command_builder.build(req)
            self._tag_tx(payload, "LOCK" if lock else "UNLOCK", axis)
            if not self._send_command_guarded(
                payload, blocked_reason=f"{axis} {'LOCK' if lock else 'UNLOCK'} blocked: push button panel not connected"
            ):
                return
            self._set_pending_lock_feedback(axis, lock, "ui")
        except Exception:
            return

        detail = f"{axis} {'LOCK' if lock else 'UNLOCK'} sent; waiting for telemetry"
        self._set_command_status(detail, good=True, tooltip=detail)
        self._refresh()

    def _issue_estop(self, axis: str) -> None:
        axis = str(axis or "BOTH").upper().strip()
        if axis not in ("PAN", "TILT", "BOTH"):
            axis = "BOTH"
        estop_axes = ("PAN", "TILT") if axis == "BOTH" else (axis,)
        self._tracker.reset_motion_state("ESTOP")
        self._tracking.reset()
        self._reset_tracker_feedback_wait()
        self._reset_tracker_motion_source()

        # ESTOP is an unconditional local emergency latch and bypasses normal
        # safety gates. TX may still be blocked by the panel interlock, so the
        # command status reports TX outcome separately to avoid false positives.
        for axis_name in estop_axes:
            axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
            axis_state.estop_active = True

        try:
            for axis_name in estop_axes:
                payload = self.command_builder.build(self.command_builder.cmd_estop(axis_name))
                self._tag_tx(payload, "ESTOP", axis_name)
                if not self._send_command_guarded(payload, blocked_reason=f"{axis_name} ESTOP TX blocked: push button panel not connected"):
                    detail = f"ESTOP TX BLOCKED ({axis_name}); local emergency latch is active but LCS TX was not accepted."
                    self._set_command_status("ESTOP TX BLOCKED", good=False, tooltip=detail)
                    self._set_safety_status("ESTOP LOCAL ONLY", good=False, tooltip=detail)
                    self._refresh()
                    return
        except Exception as e:
            detail = f"ESTOP TX FAILED: {e}"
            self._set_command_status("ESTOP TX FAILED", good=False, tooltip=detail)
            self._set_safety_status("ESTOP LOCAL ONLY", good=False, tooltip=detail)
            self._refresh()
            return

        detail = f"ESTOP SENT ({'/'.join(estop_axes)})"
        self._set_command_status("ESTOP SENT", good=False, tooltip=detail)
        self._set_safety_status("ESTOP ACTIVE", good=False, tooltip=detail)
        self._refresh()

    def _on_estop_pressed(self) -> None:
        self._issue_estop("BOTH")

    def _on_event_added(self, ev: Event) -> None:
        self._event_entries.appendleft(ev)
        self._refresh_event_view()

    def _set_tracker_command_debug_state(self, axis: str, **updates: object) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        state = self._tracker_command_debug.setdefault(axis_name, self._empty_tracker_command_debug_state())
        for key, value in updates.items():
            if key in state:
                state[key] = "-" if value is None or value == "" else str(value)
        self._refresh_tracker_command_debug_panel()

    def _track_debug_timestamp_text(self, ts_ms: int | None) -> str:
        if ts_ms is None:
            return "-"
        try:
            return datetime.fromtimestamp(float(ts_ms) / 1000.0).strftime("%H:%M:%S.%f")[:-3]
        except Exception:
            return str(ts_ms)

    def _log_track_tx_debug(self, payload: dict) -> None:
        meta = payload.get("meta") if isinstance(payload.get("meta"), dict) else {}
        if str(meta.get("pri_kind") or "").upper().strip() != "TRACK":
            return
        body = payload.get("body") if isinstance(payload.get("body"), dict) else {}
        tx_ms = int(time.time() * 1000)
        msg = f"TRACK TX JSON: {json.dumps(payload, ensure_ascii=False, sort_keys=True)}"
        self.event_log.info(msg)
        log.info(msg)
        axis = str(meta.get("axis") or body.get("axis") or "").upper().strip()
        if axis in ("PAN", "TILT"):
            tx_body = body if isinstance(body, dict) else {}
            self._set_tracker_command_debug_state(
                axis,
                tx_state="WAITING ACK",
                tx_time=self._track_debug_timestamp_text(tx_ms),
                tx_target_deg=_fmt_float_value(_as_float(tx_body.get("target_deg")), " deg"),
                tx_velocity=_fmt_float_value(_as_float(tx_body.get("velocity")), " deg/s"),
                tx_accel=_fmt_text(
                    f"{_fmt_float_value(_as_float(tx_body.get('accel')), ' deg/s^2')} / "
                    f"{_fmt_float_value(_as_float(tx_body.get('decel')), ' deg/s^2')}"
                ),
                tx_motion_source=_fmt_text(tx_body.get("motion_source")),
                tx_command_id=_fmt_text(payload.get("id")),
                ack_state="WAITING",
                ack_time="-",
                ack_kind="-",
                ack_seq="-",
                ack_actual_deg="-",
                ack_target_deg="-",
                ack_speed_deg_s="-",
                ack_result="-",
            )
            self._pending_track_debug[axis] = {
                "tx_ms": tx_ms,
                "payload": payload,
            }
            return
        for axis_name in ("PAN", "TILT"):
            axis_key = axis_name.lower()
            axis_body = body.get(axis_key)
            if not isinstance(axis_body, dict):
                continue
            self._set_tracker_command_debug_state(
                axis_name,
                tx_state="WAITING ACK",
                tx_time=self._track_debug_timestamp_text(tx_ms),
                tx_target_deg=_fmt_float_value(_as_float(axis_body.get("target_deg")), " deg"),
                tx_velocity=_fmt_float_value(_as_float(axis_body.get("velocity")), " deg/s"),
                tx_accel=_fmt_text(
                    f"{_fmt_float_value(_as_float(axis_body.get('accel')), ' deg/s^2')} / "
                    f"{_fmt_float_value(_as_float(axis_body.get('decel')), ' deg/s^2')}"
                ),
                tx_motion_source=_fmt_text(axis_body.get("motion_source")),
                tx_command_id=_fmt_text(payload.get("id")),
                ack_state="WAITING",
                ack_time="-",
                ack_kind="-",
                ack_seq="-",
                ack_actual_deg="-",
                ack_target_deg="-",
                ack_speed_deg_s="-",
                ack_result="-",
            )
            self._pending_track_debug[axis_name] = {
                "tx_ms": tx_ms,
                "payload": payload,
            }

    def _flush_pending_track_debug_feedback(self) -> None:
        if not self._pending_track_debug:
            return
        for axis in ("PAN", "TILT"):
            pending = self._pending_track_debug.get(axis)
            if not pending:
                continue
            axis_state = self.model.pan if axis == "PAN" else self.model.tilt
            rx_ms = axis_state.comms.last_rx_time_ms
            if rx_ms is None or int(rx_ms) < int(pending.get("tx_ms", 0)):
                continue
            rx_payload = axis_state.last_rx_payload
            if not isinstance(rx_payload, dict):
                continue
            kind = str(axis_state.last_rx_kind or "telemetry")
            seq = axis_state.comms.last_seq
            actual = axis_state.actual_deg
            target = axis_state.target_deg
            ack_speed_deg_s = _as_float(_dict_get(rx_payload, "speed_feedback_deg_s"))
            if ack_speed_deg_s is None:
                rx_body = rx_payload.get("body") if isinstance(rx_payload.get("body"), dict) else {}
                feedback_state = rx_body.get("feedback_state") if isinstance(rx_body.get("feedback_state"), dict) else {}
                axis_feedback = feedback_state.get(axis.lower()) if isinstance(feedback_state.get(axis.lower()), dict) else {}
                ack_speed_deg_s = _as_float(axis_feedback.get("speed_feedback_deg_s"))
            msg = (
                f"{axis} TRACK ACK {kind}: seq={seq if seq is not None else '-'} "
                f"actual_deg={actual if actual is not None else '-'} "
                f"target_deg={target if target is not None else '-'} "
                f"json={json.dumps(rx_payload, ensure_ascii=False, sort_keys=True)}"
            )
            self.event_log.info(msg)
            log.info(msg)
            ack_result = "-"
            if isinstance(rx_payload, dict):
                rx_body = rx_payload.get("body") if isinstance(rx_payload.get("body"), dict) else {}
                result = rx_body.get("result") if isinstance(rx_body.get("result"), dict) else {}
                if result:
                    code = str(result.get("code") or "").strip()
                    message = str(result.get("message") or "").strip()
                    ack_result = f"{code}: {message}".strip(": ").strip() or "-"
                else:
                    ack_result = _fmt_text(rx_payload.get("type"))
            self._set_tracker_command_debug_state(
                axis,
                tx_state="ACKED",
                ack_state="RECEIVED",
                ack_time=self._track_debug_timestamp_text(rx_ms),
                ack_kind=_fmt_text(kind),
                ack_seq=_fmt_int(seq),
                ack_actual_deg=_fmt_float_value(_as_float(actual), " deg"),
                ack_target_deg=_fmt_float_value(_as_float(target), " deg"),
                ack_speed_deg_s=_fmt_float_value(ack_speed_deg_s, " deg/s"),
                ack_result=ack_result,
            )
            self._pending_track_debug.pop(axis, None)

    def _on_joystick_axis(self, axis: str, value: float) -> None:
        axis = axis.upper()
        self._on_joystick_axis_position(axis, value)

    def _on_joystick_axis_sampled(self, axis: str, raw_value: float, filtered_value: float) -> None:
        axis_name = str(axis).upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        self._js_axis_raw[axis_name] = float(raw_value)
        self._js_axis_filtered[axis_name] = float(filtered_value)
        self._update_joystick_feedback_widgets(axis_name)

    def _on_joystick_axis_position(self, axis: str, value: float) -> None:
        if bool(getattr(self._tracker, "enabled", False)) and float(value) != 0.0:
            self._pause_tracker_for_manual_override(f"{axis} JOYSTICK OVERRIDE")
        axis_state = self.model.pan if axis == "PAN" else self.model.tilt
        config_error = self._axis_motion_config_error(axis)
        if config_error:
            self._set_safety_status(config_error, good=False, tooltip=config_error)
            self._jog_dir[axis] = 0
            self._js_pending_pos_plans.pop(axis, None)
            return
        self._maybe_resync_js_target_from_telemetry(axis, axis_state)

        now_ms = int(time.time() * 1000)
        now_s = float(time.monotonic())
        prev_update_s = self._js_last_update_s.get(axis)
        self._js_last_update_s[axis] = now_s

        # Gate joystick motion like MOVE: we are commanding absolute position targets, not velocity jog.
        gate = self.safety_gate.gate(axis_state, "MOVE")
        if not gate.allowed:
            if gate.reason.startswith("DRIVE LOCK"):
                self._motion_blocked_by_lock(axis, "POS_JOG", gate.reason)
            else:
                self._set_safety_status(gate.reason, good=False, tooltip=gate.reason)
            self._jog_dir[axis] = 0
            self._js_pending_pos_plans.pop(axis, None)
            return

        prev_nonzero = bool(self._js_last_nonzero.get(axis, False))
        cur_nonzero = bool(value != 0.0)
        self._js_last_nonzero[axis] = cur_nonzero

        target = self._js_target_deg.get(axis)
        if target is None:
            return

        mn, mx = self._joystick_position_limits(axis)

        # On release edge (nonzero -> zero), do not send a hold/brake command.
        # The position drive holds the last target without more input; sending a
        # redundant hold would add Modbus load and can delay useful commands.
        if not cur_nonzero:
            self._jog_dir[axis] = 0
            self._js_pending_pos_plans.pop(axis, None)
            if prev_nonzero:
                self._reset_joystick_motion_source(axis)
                hold = float(target)
                hold = max(mn, min(mx, hold))
                self._js_target_deg[axis] = hold
                self._js_last_sent_target_deg[axis] = hold
                self._set_joystick_preview_target(axis, hold)
                tooltip = (
                    f"{axis} POS HOLD: joystick released; WCS stopped position-jog commands. "
                    "Drive holds the last commanded target."
                )
                self._set_command_status("POS HOLD", good=True, tooltip=tooltip)
            return

        prev_target = float(target)
        shaped = float(shape_after_deadband(float(value), self._joystick_deadband(axis)))
        joy_velocity_deg_s, joy_accel_deg_s2, joy_decel_deg_s2 = self._joystick_motion_limits(axis)
        dt_s = 0.0 if prev_update_s is None else max(0.0, now_s - float(prev_update_s))
        dt_s = min(dt_s, 0.25)
        speed_deg_s = abs(shaped) * float(joy_velocity_deg_s)
        accel_mm_s2 = deg_per_s2_to_mm_per_s2(float(joy_accel_deg_s2))
        decel_mm_s2 = deg_per_s2_to_mm_per_s2(float(joy_decel_deg_s2))
        velocity_mm_s = deg_per_s_to_mm_per_s(float(speed_deg_s))
        min_velocity_mm_s = max(
            float(self._js_motion_min_mm_s),
            deg_per_s_to_mm_per_s(float(joy_velocity_deg_s) * float(self._js_motion_min_speed_frac)),
        )
        if (
            velocity_mm_s <= min_velocity_mm_s
            or accel_mm_s2 <= float(self._js_motion_min_mm_s2)
            or decel_mm_s2 <= float(self._js_motion_min_mm_s2)
        ):
            self._jog_dir[axis] = 0
            self._js_pending_pos_plans.pop(axis, None)
            return

        target = prev_target + (shaped * speed_deg_s * dt_s)
        target = max(float(mn), min(float(mx), float(target)))
        self._js_target_deg[axis] = target
        self._set_joystick_preview_target(axis, target)

        # Direction tracking for limit enforcement (outward push detection).
        delta = float(target) - float(prev_target)
        if abs(delta) < float(self._js_send_eps_deg):
            self._jog_dir[axis] = 0
            self._js_pending_pos_plans.pop(axis, None)
            return
        self._jog_dir[axis] = 0 if abs(delta) < 1e-6 else (+1 if delta > 0.0 else -1)

        # Throttle TCP commands and only send when target changes meaningfully.
        last_kind, last_ms = self._last_js_sent.get(axis, ("", 0))
        if (now_ms - int(last_ms)) < int(self._js_send_interval_ms):
            return
        last_sent_target = self._js_last_sent_target_deg.get(axis)
        if last_sent_target is not None and abs(float(target) - float(last_sent_target)) < float(self._js_send_eps_deg):
            return

        try:
            req = self.command_builder.cmd_move_to_position_deg(
                axis,
                self._ui_deg_to_lcs_deg(axis, float(target)),
                # Enforce hard motion limits from config; keep velocity scaled by stick deflection.
                velocity_mm_s,
                accel_mm_s2,
                decel_mm_s2,
                motion_source=MOTION_SOURCE_JOYSTICK,
            )
        except Exception:
            return
        self._js_pending_pos_plans[axis] = {
            "axis": axis,
            "axis_state": axis_state,
            "target_ui_deg": float(target),
            "body": dict(req.body),
            "request": req,
        }
        if len(self._js_pending_pos_plans) >= 2:
            self._flush_pending_joystick_position(force=True)
        elif not int(self._js_pending_pos_deadline_ms or 0):
            self._js_pending_pos_deadline_ms = now_ms + int(self._js_combined_window_ms)

    def _flush_pending_joystick_position(self, force: bool = False) -> None:
        plans = getattr(self, "_js_pending_pos_plans", {})
        if not plans:
            self._js_pending_pos_deadline_ms = 0
            return
        now_ms = int(time.time() * 1000)
        if len(plans) < 2 and not force and now_ms < int(self._js_pending_pos_deadline_ms or 0):
            return

        pan_plan = plans.get("PAN")
        tilt_plan = plans.get("TILT")
        if pan_plan is not None and tilt_plan is not None:
            if self._send_dual_position_command(
                "POS_JOG",
                pan_plan,
                tilt_plan,
            ):
                self._last_js_sent["PAN"] = ("POS_JOG", now_ms)
                self._last_js_sent["TILT"] = ("POS_JOG", now_ms)
                self._js_last_sent_target_deg["PAN"] = float(pan_plan["target_ui_deg"])
                self._js_last_sent_target_deg["TILT"] = float(tilt_plan["target_ui_deg"])
                self._js_motion_active["PAN"] = True
                self._js_motion_active["TILT"] = True
                self._js_last_motion_body["PAN"] = dict(pan_plan["body"])
                self._js_last_motion_body["TILT"] = dict(tilt_plan["body"])
            self._js_pending_pos_plans = {}
            self._js_pending_pos_deadline_ms = 0
            return

        axis, plan = next(iter(plans.items()))
        try:
            payload = self.command_builder.build(plan["request"])
        except Exception:
            self._js_pending_pos_plans.pop(axis, None)
            self._js_pending_pos_deadline_ms = 0
            return
        self._tag_tx(payload, "POS_JOG", axis)
        if self._send_command_guarded(payload, blocked_reason=f"{axis} POS_JOG blocked: push button panel not connected"):
            axis_state = plan["axis_state"]
            axis_state.commanded_deg = float(plan["target_ui_deg"])
            axis_state.commanded_set_ms = now_ms
            self._last_js_sent[axis] = ("POS_JOG", now_ms)
            self._js_last_sent_target_deg[axis] = float(plan["target_ui_deg"])
            self._js_motion_active[axis] = True
            self._js_last_motion_body[axis] = dict(plan["body"])
        self._js_pending_pos_plans.pop(axis, None)
        self._js_pending_pos_deadline_ms = 0

    def on_command_requested_from_joystick(self, cmd: JoystickCommand) -> None:
        axis = cmd.axis.upper()
        if axis not in ("PAN", "TILT", "BOTH"):
            return

        for ax in ("PAN", "TILT") if axis == "BOTH" else (axis,):
            self._flash_for_command_name(ax, cmd.command)
            ui_cmd = _command_name_to_ui(cmd.command, ax)
            if ui_cmd:
                if bool(getattr(self._tracker, "enabled", False)) and ui_cmd.kind in (
                    "MOVE",
                    "HOME",
                    "STEP_PLUS",
                    "STEP_MINUS",
                    "JOG_PLUS",
                    "JOG_MINUS",
                    "HALT",
                ):
                    continue
                self._on_ui_command(ui_cmd)

    def _flash_for_command_name(self, axis: str, command_name: str) -> None:
        panel = self._panel_pan if axis == "PAN" else self._panel_tilt
        panel.bind_button_flash(command_name)

    def _on_joystick_conn(self, connected: bool, desc: str) -> None:
        if connected:
            self._badge_js.set_state("#2ecc71", tooltip=f"Joystick: CONNECTED\n{desc}".strip())
        else:
            self._badge_js.set_state("#b00020", tooltip=f"Joystick: DISCONNECTED\n{desc}".strip())

    def _on_panel_conn(self, connected: bool, desc: str) -> None:
        if connected:
            self._badge_panel.set_state("#2ecc71", tooltip=f"Panel I/O: CONNECTED\n{desc}".strip())
            self._set_panel_status("PANEL READY", good=True, tooltip=desc)
        else:
            self._badge_panel.set_state("#b00020", tooltip=f"Panel I/O: DISCONNECTED\n{desc}".strip())
            self._set_panel_status("PANEL DISCONNECTED", good=False, tooltip=desc)

    def _on_settings_applied(self, info: object) -> None:
        d = info if isinstance(info, dict) else {}
        if bool(d.get("config_saved")):
            self._config_last_mtime_ns = self._config_file_mtime_ns()

        # UI theme/font
        try:
            self.setStyleSheet(build_stylesheet(self.cfg))
        except Exception:
            pass

        # Drive config (slider range + step sizing)
        try:
            self._panel_pan.apply_drive_cfg(self.cfg.drive_pan)
            self._panel_tilt.apply_drive_cfg(self.cfg.drive_tilt)
        except Exception:
            pass
        self._update_joystick_feedback_widgets("PAN")
        self._update_joystick_feedback_widgets("TILT")

        try:
            self._tracker.apply_settings_from_config(self.cfg)
        except Exception:
            pass
        if bool(d.get("tracking_runtime_reset_required")) or bool(d.get("config_file_reload")):
            try:
                self._tracker.reset_motion_state("TUNING UPDATED")
            except Exception:
                pass
        self._tracking = TrackingController(self.cfg)
        self._reset_tracker_feedback_wait()
        self._reset_tracker_motion_source()
        self._last_tracker_sample_key = None

        # Switch telemetry source live when simulated telemetry changes.
        sim_changed = bool(d.get("sim_changed"))
        sim_enabled = bool(self.cfg.app.simulated_telemetry)
        if sim_changed:
            try:
                if sim_enabled:
                    self.transport.stop()
                    self.sim_source.start()
                else:
                    self.sim_source.stop()
                    self.transport.start()
            except Exception:
                pass
        # Transport settings: restart multicast RX if needed (no app restart).
        elif not sim_enabled and bool(d.get("transport_restart_required")):
            try:
                self.transport.stop()
                self.transport.start()
            except Exception:
                pass

        if bool(d.get("tracker_transport_restart_required")) and self.tracker_transport is not None:
            try:
                self.tracker_transport.stop()
                self.tracker_transport.start()
            except Exception:
                pass

        if bool(d.get("camera_transport_restart_required")) and self.camera_transport is not None:
            try:
                self.camera_transport.stop()
                self.camera_transport.start()
            except Exception:
                pass

        if bool(d.get("imu_transport_restart_required")) and self.imu_transport is not None:
            try:
                self.imu_transport.stop()
                self.imu_transport.start()
            except Exception:
                pass

        if bool(d.get("panel_io_restart_required")):
            try:
                self.panel_io.stop()
                self.panel_io.start()
            except Exception:
                pass

        if bool(d.get("wcs_status_restart_required")) and self.status_publisher is not None:
            try:
                if self.status_timer is not None:
                    self.status_timer.stop()
                    self.status_timer.setInterval(max(50, int(self.cfg.wcs_status_multicast.cadence_ms)))
                self.status_publisher.stop()
                self.status_publisher.start()
                if self.status_timer is not None and bool(self.cfg.wcs_status_multicast.enabled):
                    self.status_timer.start()
                    self.status_publisher.publish_now()
            except Exception:
                pass

        # Joystick: restart to apply enable/poll/device changes.
        if bool(d.get("joystick_restart_required")):
            self._reset_joystick_runtime_state()
            try:
                self.joystick.stop()
                self.joystick.start()
            except Exception:
                pass

        if sim_changed:
            detail = "Simulated telemetry mode enabled" if sim_enabled else "Live telemetry mode enabled"
            self._set_system_status("SETTINGS APPLIED", good=True, tooltip=detail)
        elif d.get("config_saved") is False:
            detail = "Settings applied (save failed)"
            self._set_system_status("SAVE FAILED", good=False, tooltip=detail)
        else:
            detail = "Settings applied"
            self._set_system_status("SETTINGS APPLIED", good=True, tooltip=detail)
        self._refresh()

    def wcs_status_snapshot(self) -> dict:
        panel = self.panel_io.snapshot()
        js_connected, js_desc = self.joystick.status()
        return {
            "panel": {
                "connected": bool(panel.connected),
                "description": str(panel.description or ""),
                "last_rx_time_ms": panel.last_rx_time_ms,
            },
            "joystick": {
                "connected": bool(js_connected),
                "description": str(js_desc or ""),
                "last_rx_time_ms": None,
            },
            "control": {
                "slew_source": self._effective_slew_source(),
                "tracker_mode": self._effective_tracker_mode(),
                "tracker_profile": self._status_tracker_profile(),
                "tracker_enabled": bool(self._tracker.enabled),
                "tracker_reason": str(self._tracker.last_reason or ""),
                "motion_permitted": self._motion_permitted_for_status(),
                "estop_active": bool(self.model.pan.estop_active or self.model.tilt.estop_active),
                "push_button_interlock_ok": bool(panel.connected),
            },
            "motion": {
                "PAN": bool(self._panel_motion_state.get("PAN")),
                "TILT": bool(self._panel_motion_state.get("TILT")),
            },
        }

    def _status_tracker_profile(self) -> str:
        result = self._last_tracking_result
        if result is None:
            return ""
        profile_name = str(getattr(result, "profile_name", "") or "").strip()
        if profile_name:
            return profile_name.replace("_", " ").upper()
        mode = getattr(result, "mode", None)
        mode_value = str(getattr(mode, "value", mode) or "").strip()
        return mode_value.replace("_", " ").upper()

    def _motion_permitted_for_status(self) -> bool:
        if not self._lcs_connected():
            return False
        panel_ready, _ = self._panel_command_ready()
        if not panel_ready:
            return False
        if bool(self.model.pan.estop_active) or bool(self.model.tilt.estop_active):
            return False
        pan_allowed = bool(self.safety_gate.gate(self.model.pan, "MOVE").allowed)
        tilt_allowed = bool(self.safety_gate.gate(self.model.tilt, "MOVE").allowed)
        return pan_allowed or tilt_allowed

    def _effective_tracker_mode(self) -> str:
        mode = str(self._status_tracker_mode or "").upper().strip()
        if mode:
            return mode
        return _tracker_reason_to_mode(self._tracker.last_reason, enabled=self._tracker.enabled)

    def _effective_slew_source(self) -> str:
        mode = self._effective_tracker_mode()
        if mode in ("TRACKING", "WAITING"):
            return "TRACKER"
        if mode == "HOLDING":
            return "HOLD"
        source = str(self._status_slew_source or "").upper().strip() or "NONE"
        if source in ("MANUAL", "HOME", "PARK", "HOLD") and (int(time.time() * 1000) - int(self._last_tx_ms or 0)) > 2500:
            return "NONE"
        return source

    @staticmethod
    def _slew_source_from_kind(kind: str) -> Optional[str]:
        kind = str(kind or "").upper().strip()
        if kind == "TRACK":
            return "TRACKER"
        if kind == "HOME":
            return "HOME"
        if kind == "PARK":
            return "PARK"
        if kind in ("HALT", "POS_HOLD"):
            return "HOLD"
        if kind in ("MOVE", "POS_JOG", "JOG", "JOG_PLUS", "JOG_MINUS", "STEP_PLUS", "STEP_MINUS"):
            return "MANUAL"
        return None


def _fmt_meta(name: str, axis_state) -> str:
    if axis_state.comms.last_rx_time_ms is None:
        return f"{name}: no RX"
    age = int(time.time() * 1000) - int(axis_state.comms.last_rx_time_ms)
    return f"{name}: topic={axis_state.comms.last_topic_id} seq={axis_state.comms.last_seq} age_ms={age}"


def _fmt_deg(value: float | None) -> str:
    if value is None:
        return "-"
    return f"{float(value):+.2f} deg"


def _fmt_int(value: int | None) -> str:
    if value is None:
        return "-"
    return str(int(value))


def _fmt_track_camera_name(value: int | None) -> str:
    if value is None:
        return "-"
    camera_name = TRACK_CAM_ID_TO_CAMERA.get(int(value))
    if camera_name == "DAY":
        return "Day"
    if camera_name == "LOW_LIGHT":
        return "Low Light"
    if camera_name == "THERMAL":
        return "Thermal"
    return str(int(value))


def _fmt_float_value(value: float | None, suffix: str = "") -> str:
    if value is None:
        return "-"
    return f"{float(value):.2f}{suffix}"


def _fmt_yes_no(value: bool | None) -> str:
    if value is None:
        return "-"
    return "YES" if bool(value) else "NO"


def _fmt_system_ok_value(value: bool | None) -> str:
    if value is None:
        return "-"
    return "OK" if bool(value) else "FAULT"


def _fmt_bits(value: int) -> str:
    return f"0x{int(value) & 0xFFFF:04X}"


def _fmt_last_rx(last_rx_ms: int | None) -> str:
    if last_rx_ms is None:
        return "NO RX"
    age = max(0, int(time.time() * 1000) - int(last_rx_ms))
    return f"{age} ms ago"


def _fmt_lock_state(value: bool | None) -> str:
    if value is None:
        return "UNKNOWN"
    return "LOCKED" if bool(value) else "UNLOCKED"


def _fmt_pair(a: int | None, b: int | None) -> str:
    if a is None or b is None:
        return "-"
    return f"{int(a)}, {int(b)}"


def _fmt_fov(code: int | None, deg: float | None) -> str:
    parts = []
    if code is not None:
        parts.append(f"code {int(code)}")
    if deg is not None:
        parts.append(f"{float(deg):.3f} deg")
    return " | ".join(parts) if parts else "-"


def _fmt_sys_temp(value: float | None) -> str:
    if value is None:
        return "-"
    temp_c = float(value) / 100.0
    return f"{temp_c:.2f} C"


def _fmt_power_state(value: bool | None) -> str:
    if value is None:
        return "-"
    return "ON" if bool(value) else "OFF"


def _tracker_reason_to_mode(reason: str, *, enabled: bool) -> str:
    text = str(reason or "").upper().strip()
    if not enabled or text in ("TRACKER SLEW DISABLED", "TRACKER DISABLED"):
        return "OFF"
    if text == "TRACKING":
        return "TRACKING"
    if text == "TRACKER WAIT":
        return "WAITING"
    if text == "TRACK LOST":
        return "LOST_TRACK"
    if text == "TRACKER ANGLES INVALID":
        return "INVALID"
    return "WAITING"


def _fmt_gps(tracker) -> str:
    parts = []
    if tracker.lat is not None and tracker.ns_dir is not None:
        parts.append(f"LAT {float(tracker.lat):.5f} [{int(tracker.ns_dir)}]")
    if tracker.lon is not None and tracker.ew_dir is not None:
        parts.append(f"LON {float(tracker.lon):.5f} [{int(tracker.ew_dir)}]")
    if tracker.sat is not None:
        parts.append(f"SAT {int(tracker.sat)}")
    if tracker.gps_qos is not None:
        parts.append(f"QOS {int(tracker.gps_qos)}")
    return " | ".join(parts) if parts else "-"


def _fmt_imu_time(value: object) -> str:
    if not isinstance(value, dict):
        return "-"
    iso = value.get("iso")
    if iso:
        return str(iso)
    epoch = value.get("epoch")
    usec = value.get("usec")
    if epoch is None and usec is None:
        return "-"
    return f"epoch={epoch} usec={usec}"


def _fmt_text(value: object) -> str:
    text = str(value).strip() if value is not None else ""
    return text or "-"


def _fmt_vector(value: object, suffix: str) -> str:
    if not isinstance(value, (list, tuple)) or not value:
        return "-"
    parts = []
    for item in value:
        fv = _as_float(item)
        if fv is None:
            parts.append("-")
        else:
            parts.append(f"{fv:.3f}{suffix}")
    return ", ".join(parts)


def _fmt_list_item(value: object, index: int, suffix: str) -> str:
    if not isinstance(value, (list, tuple)) or len(value) <= index:
        return "-"
    fv = _as_float(value[index])
    return _fmt_float_value(fv, suffix)


def _fmt_wgs84(value: object) -> str:
    if not isinstance(value, dict):
        return "-"
    lat = _as_float(value.get("lat"))
    lon = _as_float(value.get("lon"))
    alt = _as_float(value.get("alt"))
    parts = []
    if lat is not None:
        parts.append(f"LAT {lat:.6f}")
    if lon is not None:
        parts.append(f"LON {lon:.6f}")
    if alt is not None:
        parts.append(f"ALT {alt:.3f} m")
    return " | ".join(parts) if parts else "-"


def _fmt_dop(value: object) -> str:
    if not isinstance(value, dict):
        return "-"
    parts = []
    for key in ("pdop", "hdop", "gdop"):
        fv = _as_float(value.get(key))
        if fv is not None:
            parts.append(f"{key.upper()} {fv:.3f}")
    return " | ".join(parts) if parts else "-"


def _fmt_hw_fw(hw: object, fw: object) -> str:
    if hw is None and fw is None:
        return "-"
    return f"HW {_fmt_text(hw)} | FW {_fmt_text(fw)}"


def _dict_get(value: object, key: str) -> object:
    if not isinstance(value, dict):
        return None
    return value.get(key)


def _as_float(value: object) -> float | None:
    try:
        if value is None:
            return None
        return float(value)
    except Exception:
        return None


def _kind_to_gate(kind: str) -> str:
    if kind in ("MOVE",):
        return "MOVE"
    if kind in ("STEP_PLUS", "STEP_MINUS"):
        return "STEP"
    if kind in ("HOME",):
        return "HOME"
    if kind in ("JOG_PLUS", "JOG_MINUS"):
        return "JOG"
    if kind in ("RESET",):
        return "RESET"
    if kind in ("ESTOP",):
        return "ESTOP"
    return "OTHER"


def _command_name_to_ui(command_name: str, axis: str) -> Optional[UiCommand]:
    command_name = str(command_name or "").strip()
    m = {
        "EnableDrive": "ENABLE",
        "DisableDrive": "DISABLE",
        "Halt": "HALT",
        "ResetDrive": "RESET",
        "EStop": "ESTOP",
        "HOME": "HOME",
        "Home": "HOME",
        "MoveToPositionDeg": "HOME",
        "JogFwd": "JOG_PLUS",
        "JogRev": "JOG_MINUS",
    }
    kind = m.get(command_name)
    if not kind:
        return None
    return UiCommand(kind=kind, axis=axis)


def _fault_label(field: str) -> str:
    k = (field or "").strip().lower()
    m = {
        "short_circuit": "SHORT",
        "rated_current": "OVR CURR",
        "over_temp": "OVR TEMP",
        "over_volt": "OVR VOLT",
        "under_volt": "UNDER VOLT",
        "motion_error": "MOTION ERR",
        "eeprom_error": "EEPROM",
        "commutation_err": "COMM ERR",
        "lock_rotor": "LOCK ROTOR",
        "emergency_err": "EMERG ERR",
        "command_error": "CMD ERR",
        "drive_disable": "DRIVE DIS",
    }
    if k in m:
        return m[k]
    return k.replace("_", " ").upper()


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


def _panel_default_state(panel_id: int, name: str) -> PanelElementState:
    return PanelElementState(id=int(panel_id), name=str(name), value=0)




