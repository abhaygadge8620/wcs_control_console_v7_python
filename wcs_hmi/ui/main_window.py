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

import csv
from collections import deque
from copy import deepcopy
from datetime import datetime
import json
import logging
import math
from pathlib import Path
import socket
import struct
import sys
import tempfile
import threading
import time
from typing import Any, Optional
import wave
try:
    import winsound
except Exception:
    winsound = None

from PyQt6.QtCore import QFileSystemWatcher, QPoint, QRect, Qt, QTimer, QProcess
from PyQt6.QtGui import QColor, QCloseEvent, QPainter, QPen, QPixmap, QWheelEvent
from PyQt6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QDialog,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QStackedWidget,
    QStatusBar,
    QSizePolicy,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from wcs_hmi.config import AppConfig, update_ini_keys
from wcs_hmi.controller.command_builder import (
    CommandBuilder,
    CommandRequest,
    MOTION_SOURCE_JOG,
    MOTION_SOURCE_JOYSTICK,
    MOTION_SOURCE_NORMAL,
    MOTION_SOURCE_STEP,
)
from wcs_hmi.controller.joystick import JoystickCommand, JoystickController
from wcs_hmi.controller.panel_io import PanelElementState, PanelIoController, PanelSnapshot
from wcs_hmi.controller.safety_gate import SafetyGate
from wcs_hmi.tracker import TRACK_CAM_ID_TO_CAMERA, TrackerController
from wcs_hmi.tracking.drive_profile import DriveCommandProfiler
from wcs_hmi.tracking.production_check import is_suspicious_actual_feedback_path
from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample
from wcs_hmi.tracking.vector_control import VectorCommandPlan, VectorControlRuntime, VectorRuntimeStatus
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
from wcs_hmi.ui.td_review_dialog import TdReviewDialog
from wcs_hmi.td.imu_adapter import TdImuAdapter, describe_live
from wcs_hmi.td.manager import TdManager
from wcs_hmi.td.models import DriveFeedback, MoveRequest, ReviewInfo, TdStatus
from wcs_hmi.ui.styles import build_stylesheet
from wcs_hmi.ui.widgets import NetworkGraph, StatusBadge, StatusField
from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.units import deg_per_s2_to_mm_per_s2, deg_per_s_to_mm_per_s
from wcs_hmi.wcs_log.event_log import Event, EventLog
from wcs_hmi.controller.joystick_position import shape_after_deadband

log = logging.getLogger("wcs_hmi.ui")

_TRACKER_INVALID_STATUSES = {
    "LOST",
    "INVALID",
    "STALE",
    "CAMERA_SWITCH",
    "CAMERA_CHANGED",
    "SWITCHING",
}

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
_ESI_RELAY_COMMANDS: dict[str, str] = {
    "BCU": "BcuPulse",
    "RESET": "ResetPulse",
    "LEBO": "LeboPulse",
}
_ESI_RELAY_GROUP = "239.255.0.9"
_ESI_RELAY_PORT = 50109

# Target Designator (TD): motion_source tag carried in the MoveToPositionDeg body,
# and the panel LED IDs driven by _sync_panel_leds (kept in sync manually; used only
# for the TD button-ID conflict check, never to change existing mappings).
MOTION_SOURCE_TD = "TD"
_PANEL_LED_IDS: dict[int, str] = {
    34: "LED TRN_LOCK",
    35: "LED TRN_UNLOCK",
    36: "LED TRN_MOVE",
    37: "LED ELV_LOCK",
    38: "LED ELV_UNLOCK",
    39: "LED ELV_MOVE",
    64: "LED PARK_LED",
}


def _td_reserved_panel_ids() -> dict[int, str]:
    """Every panel ID already used by the app (actions, soft buttons, LEDs)."""
    reserved: dict[int, str] = {}
    for name, panel_id in _PANEL_ACTION_IDS.items():
        reserved[int(panel_id)] = f"panel action {name}"
    for label, (input_name, panel_id, _section) in _SOFT_PANEL_BUTTONS.items():
        reserved.setdefault(int(panel_id), f"soft panel button {label} ({input_name})")
    for panel_id, name in _PANEL_LED_IDS.items():
        reserved.setdefault(int(panel_id), name)
    return reserved

_TRACKER_DEBUG_FIELD_ORDER: tuple[tuple[str, str], ...] = (
    ("tracker_enabled", "Tracker Enabled"),
    ("target_valid", "Target Valid"),
    ("timestamp_gate", "Timestamp Gate"),
    ("tracker_fresh", "Tracker Fresh"),
    ("mount_fresh", "Mount Fresh"),
    ("latency_upstream", "Latency Upstream"),
    ("latency_own", "Latency Own"),
    ("latency_downstream", "Latency Downstream"),
    ("confidence_gate", "Confidence >= Min"),
    ("usable_error_gate", "Usable Error Gate"),
    ("authority_gate", "Authority Ramp"),
    ("hold_state", "Hold State"),
    ("following_error_gate", "Following Error Headroom"),
    ("command_delta_gate", "Min Cmd Delta"),
    ("feedback_timeout_gate", "Feedback Cadence"),
    ("jump_reject_gate", "Jump Reject Gate"),
)

_TRACKER_COMMAND_DEBUG_FIELD_ORDER: tuple[tuple[str, str], ...] = (
    ("tx_state", "TX State"),
    ("tx_time", "Last TX Time"),
    ("tx_target_deg", "TX Target"),
    ("tx_velocity", "TX Velocity"),
    ("tx_accel", "TX Accel / Decel"),
    ("tx_upstream_age", "Upstream Sample Age"),
    ("tx_transport_age", "Tracker RX Age"),
    ("tx_motion_source", "Motion Source"),
    ("tx_command_id", "Command ID"),
    ("ack_state", "ACK State"),
    ("ack_time", "Last ACK Time"),
    ("ack_kind", "ACK Kind"),
    ("ack_seq", "ACK Seq"),
    ("ack_latency", "TX -> ACK"),
    ("feedback_latency", "TX -> Feedback"),
    ("ack_actual_deg", "ACK Actual"),
    ("ack_target_deg", "ACK Target"),
    ("ack_speed_deg_s", "ACK Speed"),
    ("ack_result", "ACK Result"),
)


class _RemovedTrackingRuntime:
    def reset(self) -> None:
        return


class TrackerAxisGraphWidget(QWidget):
    """Lightweight dual-axis tracker plot with wheel zoom and drag pan."""

    _TRACE_KEYS = (
        "slip_error_deg",
        "feedback_angle_deg",
        "commanded_angle_deg",
        "target_angle_deg",
    )
    _TRACE_COLORS = {
        "slip_error_deg": QColor("#f59e0b"),
        "feedback_angle_deg": QColor("#22c55e"),
        "commanded_angle_deg": QColor("#38bdf8"),
        "target_angle_deg": QColor("#f472b6"),
    }
    _TRACE_LABELS = {
        "slip_error_deg": "Slip/Error",
        "feedback_angle_deg": "Feedback",
        "commanded_angle_deg": "Commanded",
        "target_angle_deg": "Target",
    }

    def __init__(self, axis_name: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._axis_name = str(axis_name or "").upper().strip() or "AXIS"
        self._samples: list[dict[str, float]] = []
        self._time_window_sec: float = 12.0
        self._time_offset_sec: float = 0.0
        self._trace_enabled: dict[str, bool] = {key: True for key in self._TRACE_KEYS}
        self._cursor_pos: Optional[QPoint] = None
        self._pan_anchor_pos: Optional[QPoint] = None
        self.setMinimumHeight(250)
        self.setMouseTracking(True)

    @classmethod
    def trace_keys(cls) -> tuple[str, ...]:
        return cls._TRACE_KEYS

    @classmethod
    def trace_label(cls, key: str) -> str:
        return cls._TRACE_LABELS.get(key, key)

    def set_samples(self, samples: list[dict[str, float]]) -> None:
        self._samples = list(samples)
        self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec)
        self.update()

    def set_trace_enabled(self, key: str, enabled: bool) -> None:
        if key not in self._TRACE_KEYS:
            return
        self._trace_enabled[key] = bool(enabled)
        self.update()

    def enabled_trace_keys(self) -> tuple[str, ...]:
        return tuple(key for key in self._TRACE_KEYS if self._trace_enabled.get(key, False))

    def reset_view(self) -> None:
        self._time_window_sec = 12.0
        self._time_offset_sec = 0.0
        self._pan_anchor_pos = None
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
        if event.modifiers() & Qt.KeyboardModifier.ShiftModifier:
            step_sec = max(0.25, self._time_window_sec * 0.12)
            direction = -1.0 if delta > 0 else 1.0
            self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec + (direction * step_sec))
            self.update()
            event.accept()
            return
        factor = 0.85 if delta > 0 else 1.18
        self._time_window_sec = max(2.0, min(120.0, self._time_window_sec * factor))
        self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec)
        self.update()
        event.accept()

    def mousePressEvent(self, event) -> None:  # type: ignore[override]
        if event.button() == Qt.MouseButton.LeftButton and self._plot_rect().contains(event.position().toPoint()):
            self._pan_anchor_pos = event.position().toPoint()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # type: ignore[override]
        pos = event.position().toPoint()
        self._cursor_pos = pos
        if self._pan_anchor_pos is not None and self._samples:
            dx = pos.x() - self._pan_anchor_pos.x()
            plot_rect = self._plot_rect()
            if plot_rect.width() > 0:
                delta_sec = (float(dx) / float(plot_rect.width())) * self._time_window_sec
                self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec - delta_sec)
            self._pan_anchor_pos = pos
        self.update()
        event.accept()

    def mouseReleaseEvent(self, event) -> None:  # type: ignore[override]
        if event.button() == Qt.MouseButton.LeftButton and self._pan_anchor_pos is not None:
            self._pan_anchor_pos = None
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def leaveEvent(self, event) -> None:  # type: ignore[override]
        self._cursor_pos = None
        self._pan_anchor_pos = None
        self.update()
        super().leaveEvent(event)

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

        error_keys = tuple(key for key in ("slip_error_deg",) if self._trace_enabled.get(key, False))
        angle_keys = tuple(
            key for key in ("feedback_angle_deg", "commanded_angle_deg", "target_angle_deg") if self._trace_enabled.get(key, False)
        )
        if not error_keys and not angle_keys:
            painter.setPen(QColor("#cbd5e1"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"{self._axis_name}: enable at least one trace")
            return

        latest = float(self._samples[-1]["timestamp_sec"])
        start_sec = float(visible[0]["timestamp_sec"])
        end_sec = float(visible[-1]["timestamp_sec"])
        if end_sec <= start_sec:
            end_sec = start_sec + 1e-3

        left_min, left_max = self._axis_range(visible, error_keys, floor=0.5, include_zero=True)
        right_min, right_max = self._axis_range(visible, angle_keys, floor=0.5)
        self._draw_grid(painter, plot_rect)
        if error_keys:
            self._draw_zero_error_line(painter, plot_rect, left_min, left_max)
        for key in error_keys:
            self._draw_trace(painter, plot_rect, visible, key, start_sec, end_sec, left_min, left_max)
        for key in angle_keys:
            self._draw_trace(painter, plot_rect, visible, key, start_sec, end_sec, right_min, right_max)
        self._draw_labels(
            painter,
            plot_rect,
            latest,
            start_sec,
            end_sec,
            left_min,
            left_max,
            right_min,
            right_max,
            has_error=bool(error_keys),
            has_angle=bool(angle_keys),
        )
        self._draw_legend(painter, plot_rect, error_keys, angle_keys)
        self._draw_cursor_overlay(
            painter,
            plot_rect,
            visible,
            start_sec,
            end_sec,
            left_min,
            left_max,
            right_min,
            right_max,
            error_keys,
            angle_keys,
        )

    def _plot_rect(self) -> QRect:
        return self.rect().adjusted(70, 30, -78, -38)

    def _visible_samples(self) -> list[dict[str, float]]:
        if not self._samples:
            return []
        latest = float(self._samples[-1]["timestamp_sec"])
        end_sec = latest - self._clamp_time_offset(self._time_offset_sec)
        start_sec = end_sec - self._time_window_sec
        visible = [sample for sample in self._samples if start_sec <= float(sample["timestamp_sec"]) <= end_sec]
        if len(visible) >= 2:
            return visible
        return self._samples[-min(2, len(self._samples)) :]

    def _clamp_time_offset(self, offset_sec: float) -> float:
        if not self._samples:
            return 0.0
        latest = float(self._samples[-1]["timestamp_sec"])
        earliest = float(self._samples[0]["timestamp_sec"])
        history_span_sec = max(0.0, latest - earliest)
        max_offset_sec = max(0.0, history_span_sec - self._time_window_sec)
        return max(0.0, min(float(offset_sec), max_offset_sec))

    def _axis_range(
        self,
        samples: list[dict[str, float]],
        keys: tuple[str, ...],
        *,
        floor: float,
        include_zero: bool = False,
    ) -> tuple[float, float]:
        values = [float(sample[key]) for sample in samples for key in keys if key in sample]
        if include_zero:
            values.append(0.0)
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

    def _draw_zero_error_line(self, painter: QPainter, plot_rect: QRect, min_val: float, max_val: float) -> None:
        span_val = max(1e-6, max_val - min_val)
        y_frac = (0.0 - min_val) / span_val
        y = plot_rect.bottom() - int(y_frac * plot_rect.height())
        painter.save()
        painter.setPen(QPen(QColor("#60a5fa"), 1, Qt.PenStyle.DashLine))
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
        *,
        has_error: bool,
        has_angle: bool,
    ) -> None:
        painter.save()
        painter.setPen(QColor("#e2e8f0"))
        painter.drawText(12, 20, f"{self._axis_name} Tracking Graph")
        painter.drawText(plot_rect.left(), 20, "Error (deg)")
        painter.drawText(plot_rect.right() - 110, 20, "Angle (deg)")
        painter.drawText(10, plot_rect.top() + 6, f"{left_max:.2f}" if has_error else "--")
        painter.drawText(10, plot_rect.bottom(), f"{left_min:.2f}" if has_error else "--")
        painter.drawText(plot_rect.right() + 8, plot_rect.top() + 6, f"{right_max:.2f}" if has_angle else "--")
        painter.drawText(plot_rect.right() + 8, plot_rect.bottom(), f"{right_min:.2f}" if has_angle else "--")
        painter.drawText(plot_rect.center().x() - 28, plot_rect.bottom() + 32, "Time (s)")
        span_sec = max(1e-3, end_sec - start_sec)
        for idx in range(6):
            frac = idx / 5.0
            x = plot_rect.left() + int(frac * plot_rect.width())
            sec = start_sec + (frac * span_sec)
            rel = sec - latest_sec
            painter.drawText(x - 18, plot_rect.bottom() + 18, f"{rel:.1f}s")
        painter.restore()

    def _draw_legend(
        self,
        painter: QPainter,
        plot_rect: QRect,
        error_keys: tuple[str, ...],
        angle_keys: tuple[str, ...],
    ) -> None:
        painter.save()
        x = plot_rect.left() + 8
        y = plot_rect.top() + 8
        if error_keys:
            painter.setPen(QPen(QColor("#60a5fa"), 1, Qt.PenStyle.DashLine))
            painter.drawLine(x, y, x + 18, y)
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(x + 24, y + 5, "Zero Error")
            y += 18
        for key in error_keys + angle_keys:
            painter.setPen(QPen(self._TRACE_COLORS[key], 2))
            painter.drawLine(x, y, x + 18, y)
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(x + 24, y + 5, self._TRACE_LABELS[key])
            y += 18
        painter.restore()

    def _draw_cursor_overlay(
        self,
        painter: QPainter,
        plot_rect: QRect,
        samples: list[dict[str, float]],
        start_sec: float,
        end_sec: float,
        left_min: float,
        left_max: float,
        right_min: float,
        right_max: float,
        error_keys: tuple[str, ...],
        angle_keys: tuple[str, ...],
    ) -> None:
        if self._cursor_pos is None or not plot_rect.contains(self._cursor_pos):
            return
        sample = self._nearest_sample_for_cursor(plot_rect, samples, start_sec, end_sec, self._cursor_pos.x())
        if sample is None:
            return
        cursor_x = self._sample_x(plot_rect, float(sample["timestamp_sec"]), start_sec, end_sec)
        painter.save()
        painter.setPen(QPen(QColor("#94a3b8"), 1, Qt.PenStyle.DashLine))
        painter.drawLine(cursor_x, plot_rect.top(), cursor_x, plot_rect.bottom())
        for key in error_keys:
            if key in sample:
                self._draw_cursor_marker(
                    painter, plot_rect, cursor_x, float(sample[key]), left_min, left_max, self._TRACE_COLORS[key]
                )
        for key in angle_keys:
            if key in sample:
                self._draw_cursor_marker(
                    painter, plot_rect, cursor_x, float(sample[key]), right_min, right_max, self._TRACE_COLORS[key]
                )
        self._draw_cursor_label(painter, plot_rect, sample, error_keys, angle_keys, cursor_x)
        painter.restore()

    def _nearest_sample_for_cursor(
        self,
        plot_rect: QRect,
        samples: list[dict[str, float]],
        start_sec: float,
        end_sec: float,
        cursor_x: int,
    ) -> Optional[dict[str, float]]:
        nearest_sample: Optional[dict[str, float]] = None
        nearest_dist: Optional[int] = None
        for sample in samples:
            sample_x = self._sample_x(plot_rect, float(sample["timestamp_sec"]), start_sec, end_sec)
            dist = abs(sample_x - int(cursor_x))
            if nearest_dist is None or dist < nearest_dist:
                nearest_dist = dist
                nearest_sample = sample
        return nearest_sample

    def _sample_x(self, plot_rect: QRect, timestamp_sec: float, start_sec: float, end_sec: float) -> int:
        span_sec = max(1e-3, end_sec - start_sec)
        x_frac = (float(timestamp_sec) - start_sec) / span_sec
        return plot_rect.left() + int(x_frac * plot_rect.width())

    def _draw_cursor_marker(
        self,
        painter: QPainter,
        plot_rect: QRect,
        x: int,
        value: float,
        min_val: float,
        max_val: float,
        color: QColor,
    ) -> None:
        span_val = max(1e-6, max_val - min_val)
        y_frac = (float(value) - min_val) / span_val
        y = plot_rect.bottom() - int(y_frac * plot_rect.height())
        painter.save()
        painter.setPen(QPen(color, 2))
        painter.setBrush(color)
        painter.drawEllipse(QPoint(x, y), 3, 3)
        painter.restore()

    def _draw_cursor_label(
        self,
        painter: QPainter,
        plot_rect: QRect,
        sample: dict[str, float],
        error_keys: tuple[str, ...],
        angle_keys: tuple[str, ...],
        cursor_x: int,
    ) -> None:
        latest_sec = float(self._samples[-1]["timestamp_sec"])
        sample_sec = float(sample["timestamp_sec"])
        rows = [f"t {sample_sec - latest_sec:+.2f}s"]
        for key in error_keys + angle_keys:
            if key in sample:
                rows.append(f"{self._TRACE_LABELS[key]} {float(sample[key]):.3f}")
        text_width = max(92, max(len(row) for row in rows) * 7)
        text_height = 10 + (len(rows) * 16)
        box_left = cursor_x + 10
        if box_left + text_width > plot_rect.right() - 4:
            box_left = cursor_x - text_width - 10
        box_left = max(plot_rect.left() + 4, box_left)
        box_top = plot_rect.top() + 6
        painter.save()
        painter.setPen(QPen(QColor("#475569"), 1))
        painter.setBrush(QColor(11, 18, 32, 220))
        painter.drawRoundedRect(box_left, box_top, text_width, text_height, 6, 6)
        painter.setPen(QColor("#e2e8f0"))
        text_y = box_top + 16
        for row in rows:
            painter.drawText(box_left + 8, text_y, row)
            text_y += 16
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


class TrackerSCurveGraphWidget(QWidget):
    """Dual-scale S-curve plot overlaying velocity and acceleration for one axis."""

    _TRACE_COLORS = {
        "actual_velocity_deg_s": QColor("#22c55e"),
        "commanded_velocity_deg_s": QColor("#38bdf8"),
        "actual_accel_deg_s2": QColor("#f59e0b"),
        "commanded_accel_deg_s2": QColor("#f472b6"),
    }
    _TRACE_LABELS = {
        "actual_velocity_deg_s": "Actual Vel",
        "commanded_velocity_deg_s": "Cmd Vel",
        "actual_accel_deg_s2": "Actual Accel",
        "commanded_accel_deg_s2": "Cmd Accel",
    }

    def __init__(self, axis_name: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._axis_name = str(axis_name or "").upper().strip() or "AXIS"
        self._samples: list[dict[str, float]] = []
        self._time_window_sec: float = 12.0
        self._time_offset_sec: float = 0.0
        self._pan_anchor_pos: Optional[QPoint] = None
        self.setMinimumHeight(260)
        self.setMouseTracking(True)

    def set_samples(self, samples: list[dict[str, float]]) -> None:
        self._samples = list(samples)
        self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec)
        self.update()

    def reset_view(self) -> None:
        self._time_window_sec = 12.0
        self._time_offset_sec = 0.0
        self._pan_anchor_pos = None
        self.update()

    def wheelEvent(self, event: QWheelEvent) -> None:  # type: ignore[override]
        if not self._samples:
            event.ignore()
            return
        delta = event.angleDelta().y()
        if delta == 0:
            event.ignore()
            return
        if event.modifiers() & Qt.KeyboardModifier.ShiftModifier:
            step_sec = max(0.25, self._time_window_sec * 0.12)
            direction = -1.0 if delta > 0 else 1.0
            self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec + (direction * step_sec))
            self.update()
            event.accept()
            return
        factor = 0.85 if delta > 0 else 1.18
        self._time_window_sec = max(2.0, min(120.0, self._time_window_sec * factor))
        self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec)
        self.update()
        event.accept()

    def mousePressEvent(self, event) -> None:  # type: ignore[override]
        if event.button() == Qt.MouseButton.LeftButton and self._plot_rect().contains(event.position().toPoint()):
            self._pan_anchor_pos = event.position().toPoint()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # type: ignore[override]
        pos = event.position().toPoint()
        if self._pan_anchor_pos is not None and self._samples:
            dx = pos.x() - self._pan_anchor_pos.x()
            plot_rect = self._plot_rect()
            if plot_rect.width() > 0:
                delta_sec = (float(dx) / float(plot_rect.width())) * self._time_window_sec
                self._time_offset_sec = self._clamp_time_offset(self._time_offset_sec - delta_sec)
            self._pan_anchor_pos = pos
            self.update()
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # type: ignore[override]
        if event.button() == Qt.MouseButton.LeftButton and self._pan_anchor_pos is not None:
            self._pan_anchor_pos = None
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def leaveEvent(self, event) -> None:  # type: ignore[override]
        self._pan_anchor_pos = None
        super().leaveEvent(event)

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
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"{self._axis_name}: no S-curve data yet")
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

        vel_min, vel_max = self._axis_range(
            visible,
            ("actual_velocity_deg_s", "commanded_velocity_deg_s"),
            floor=0.5,
        )
        accel_min, accel_max = self._axis_range(
            visible,
            ("actual_accel_deg_s2", "commanded_accel_deg_s2"),
            floor=0.5,
        )

        self._draw_grid(painter, plot_rect)
        self._draw_trace(
            painter, plot_rect, visible, "actual_velocity_deg_s", start_sec, end_sec, vel_min, vel_max, left_axis=True
        )
        self._draw_trace(
            painter, plot_rect, visible, "commanded_velocity_deg_s", start_sec, end_sec, vel_min, vel_max, left_axis=True
        )
        self._draw_trace(
            painter, plot_rect, visible, "actual_accel_deg_s2", start_sec, end_sec, accel_min, accel_max, left_axis=False
        )
        self._draw_trace(
            painter, plot_rect, visible, "commanded_accel_deg_s2", start_sec, end_sec, accel_min, accel_max, left_axis=False
        )
        self._draw_labels(painter, plot_rect, latest, start_sec, end_sec, vel_min, vel_max, accel_min, accel_max)
        self._draw_legend(painter, plot_rect)

    def _plot_rect(self) -> QRect:
        return self.rect().adjusted(74, 30, -82, -38)

    def _visible_samples(self) -> list[dict[str, float]]:
        if not self._samples:
            return []
        latest = float(self._samples[-1]["timestamp_sec"])
        end_sec = latest - self._clamp_time_offset(self._time_offset_sec)
        start_sec = end_sec - self._time_window_sec
        visible = [sample for sample in self._samples if start_sec <= float(sample["timestamp_sec"]) <= end_sec]
        if len(visible) >= 2:
            return visible
        return self._samples[-min(2, len(self._samples)) :]

    def _clamp_time_offset(self, offset_sec: float) -> float:
        if not self._samples:
            return 0.0
        latest = float(self._samples[-1]["timestamp_sec"])
        earliest = float(self._samples[0]["timestamp_sec"])
        history_span_sec = max(0.0, latest - earliest)
        max_offset_sec = max(0.0, history_span_sec - self._time_window_sec)
        return max(0.0, min(float(offset_sec), max_offset_sec))

    def _axis_range(
        self,
        samples: list[dict[str, float]],
        keys: tuple[str, ...],
        *,
        floor: float,
        include_zero: bool = False,
    ) -> tuple[float, float]:
        values = [float(sample[key]) for sample in samples for key in keys if key in sample]
        if include_zero:
            values.append(0.0)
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

    def _draw_zero_error_line(self, painter: QPainter, plot_rect: QRect, min_val: float, max_val: float) -> None:
        span_val = max(1e-6, max_val - min_val)
        y_frac = (0.0 - min_val) / span_val
        y = plot_rect.bottom() - int(y_frac * plot_rect.height())
        painter.save()
        painter.setPen(QPen(QColor("#60a5fa"), 1, Qt.PenStyle.DashLine))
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
        *,
        left_axis: bool,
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
        pen = QPen(self._TRACE_COLORS[key], 2)
        if not left_axis:
            pen.setStyle(Qt.PenStyle.DashLine)
        painter.save()
        painter.setPen(pen)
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
        vel_min: float,
        vel_max: float,
        accel_min: float,
        accel_max: float,
    ) -> None:
        painter.save()
        painter.setPen(QColor("#e2e8f0"))
        painter.drawText(12, 18, f"{self._axis_name} S-Curve")
        painter.drawText(plot_rect.left(), 18, "Velocity (deg/s)")
        painter.drawText(plot_rect.right() - 128, 18, "Acceleration (deg/s^2)")
        painter.drawText(10, plot_rect.top() + 6, f"{vel_max:.2f}")
        painter.drawText(10, plot_rect.bottom(), f"{vel_min:.2f}")
        painter.drawText(plot_rect.right() + 8, plot_rect.top() + 6, f"{accel_max:.2f}")
        painter.drawText(plot_rect.right() + 8, plot_rect.bottom(), f"{accel_min:.2f}")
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
        for key in (
            "actual_velocity_deg_s",
            "commanded_velocity_deg_s",
            "actual_accel_deg_s2",
            "commanded_accel_deg_s2",
        ):
            pen = QPen(self._TRACE_COLORS[key], 2)
            if "accel" in key:
                pen.setStyle(Qt.PenStyle.DashLine)
            painter.setPen(pen)
            painter.drawLine(x, y, x + 18, y)
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(x + 24, y + 5, self._TRACE_LABELS[key])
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
    STATUS_FIELD_MIN_WIDTH = 170  # status bar fields shrink to this when the screen is narrow
    CLOCK_FIELD_WIDTH = 200  # TD field and two-line date/time box (fits "30 September 2026")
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
        self._config_watch = QFileSystemWatcher(self)
        self._config_reload_timer = QTimer(self)
        self._config_reload_timer.setSingleShot(True)
        self._config_reload_timer.setInterval(250)
        self._config_reload_in_progress = False
        self._config_reload_pending = False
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
        alert_cfg = self.cfg.tracker_settle_alert
        log.info(
            "MAIN WINDOW LOADED: source=%s config=%s tracker_settle_alert={enabled=%s threshold_deg=%.3f dwell_ms=%d hz=%d duration_ms=%d}",
            Path(__file__).resolve(),
            self._config_path.resolve(),
            bool(getattr(alert_cfg, "enabled", True)),
            float(getattr(alert_cfg, "error_threshold_deg", 0.8) or 0.8),
            int(getattr(alert_cfg, "stable_dwell_ms", 1000) or 1000),
            int(getattr(alert_cfg, "beep_hz", 1000) or 1000),
            int(getattr(alert_cfg, "beep_duration_ms", 200) or 200),
        )
        self._config_watch.fileChanged.connect(self._on_config_watch_file_changed)
        self._config_watch.directoryChanged.connect(self._on_config_watch_directory_changed)
        self._config_reload_timer.timeout.connect(self._process_scheduled_config_reload)
        self._refresh_config_watch()

        self.setWindowTitle("WCS Control Console V3")
        self.setWindowFlags(Qt.WindowType.Window | Qt.WindowType.FramelessWindowHint)
        self.setStyleSheet(build_stylesheet(cfg))
        self.setFixedSize(self.FIXED_WIDTH, self.FIXED_HEIGHT)

        self._status = QStatusBar()
        self._status.setObjectName("main_status_bar")
        self.setStatusBar(self._status)
        self._build_status_widgets()

        # Tracker slew must always start disabled on application launch,
        # regardless of any persisted config state.
        self.cfg.tracking.enabled = False
        self._settings = self._create_settings_dialog()
        self._tracker = TrackerController(self.cfg)
        self._tracking = VectorControlRuntime(cfg)
        self._tracker_feedback_slew_min_interval_ms: int = int(cfg.command_dispatch.feedback_slew_min_interval_ms)
        self._last_tracker_feedback_slew_ms: int = 0
        self._last_tracker_sample_key: Optional[tuple[Any, ...]] = None
        self._last_tracker_processed_sample_key: Optional[tuple[Any, ...]] = None
        self._last_tracker_dispatch_sample_key: Optional[tuple[Any, ...]] = None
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
        # Tracker dispatch state:
        # - The LCU accepts one motion command at a time, so tracker dispatch must
        #   choose the single highest-value axis update on each control tick.
        # - At long range and low LOS rates, pan and tilt often cross the 0.09 deg
        #   command gate on adjacent ticks instead of the same tick. Without a
        #   small batching window, linear/vertical motion is acceptable but
        #   diagonal and maneuvering motion turn into an alternating stair-step.
        # - These fields let the dispatcher briefly wait for the paired axis and
        #   then pick the more lagging axis using vector-aware priority.
        # D-07: dispatch-arbitration constants are config-driven
        # (CommandDispatchSection) rather than hardcoded class attributes, so
        # they can be tuned like every other tracking parameter. Defaults in
        # config.py match the values that used to be hardcoded here, so this
        # is behavior-neutral until someone changes config. See
        # _apply_command_dispatch_config, also re-invoked on settings reload.
        self._tracker_vector_pending_deadline_ms: int = 0
        self._tracker_vector_wait_cycles: int = 0
        self._tracker_vector_plan_hold_cycle_count: dict[str, int] = {"PAN": 0, "TILT": 0}
        self._tracker_last_dispatched_axis: str = ""
        self._tracker_settle_debug_last_ms: int = 0
        # Repeated same-axis wins are expected when one axis is genuinely more
        # stale, but low-speed diagonal motion can also create a false bias
        # because one axis crosses the quantized gate slightly earlier on
        # several consecutive ticks. Track a short streak so selection can
        # rebalance when the competing score is close enough.
        self._tracker_dispatch_streak_axis: str = ""
        self._tracker_dispatch_streak_count: int = 0
        self._apply_command_dispatch_config(cfg)
        self._jog_dir: dict[str, int] = {"PAN": 0, "TILT": 0}  # -1,0,+1
        self._axis_command_source: dict[str, Optional[str]] = {"PAN": None, "TILT": None}
        self._tracker_settle_start_ms: int = 0
        self._tracker_settle_beeped: bool = False
        self._tracker_settle_status: Optional[VectorRuntimeStatus] = None
        self._tracker_settle_tone_file: Optional[Path] = None
        self._tracker_settle_tone_stop = threading.Event()
        self._tracker_settle_tone_thread: Optional[threading.Thread] = None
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

        self._btn_estop = QPushButton("â›” ESTOP")
        self._btn_estop.setObjectName("danger")
        self._btn_estop.clicked.connect(self._on_estop_pressed)
        self._btn_tracker_debug = QPushButton("Tracker Debug")
        self._btn_tracker_debug.clicked.connect(self._show_tracker_follow_debug_window)
        self._btn_tracker_debug.setToolTip("Open live tracker plots, demand-rate diagnostics, and command/ACK timing.")
        self._btn_settings = QPushButton("Settings")
        self._btn_settings.clicked.connect(self._show_settings_dialog)
        self._drive_health_dialog = DriveHealthDialog(self)
        self._page_stack = QStackedWidget()
        self._deferred_refresh_timer = QTimer(self)
        self._deferred_refresh_timer.setSingleShot(True)
        self._deferred_refresh_timer.setInterval(75)
        self._deferred_refresh_timer.timeout.connect(self._refresh)
        self._panel_sync_timer = QTimer(self)
        self._panel_sync_timer.setInterval(100)
        self._panel_sync_timer.timeout.connect(self._sync_panel_state)
        self._tracker_control_timer = QTimer(self)
        self._tracker_control_timer.timeout.connect(self._run_tracker_slew)
        self._tracker_settle_timer = QTimer(self)
        self._tracker_settle_timer.setInterval(25)
        self._tracker_settle_timer.timeout.connect(self._service_tracker_settle_beep)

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
        self._tracker_latency_metrics: dict[str, Any] = {
            "sample_age_ms": None,
            "tracker_reported_age_ms": None,
            "tracker_transport_age_ms": None,
            "PAN": {"ack_latency_ms": None, "feedback_latency_ms": None, "feedback_state": "-"},
            "TILT": {"ack_latency_ms": None, "feedback_latency_ms": None, "feedback_state": "-"},
        }
        self._tracker_command_debug_panels: dict[str, list[dict[str, QLabel]]] = {"PAN": [], "TILT": []}
        self._active_page_name: str = "CTL"
        self._last_tracking_sample: Optional[TrackingInputSample] = None
        self._last_tracking_result = None
        self._last_tracking_update_ms: Optional[int] = None
        self._tracker_follow_idle_reason: str = "No live tracking update yet."
        self._tracker_feedback_interval_ms: dict[str, deque[int]] = {"PAN": deque(maxlen=20), "TILT": deque(maxlen=20)}
        self._tracker_feedback_latency_samples_ms: dict[str, deque[float]] = {"PAN": deque(maxlen=30), "TILT": deque(maxlen=30)}
        self._tracker_feedback_prev_ms: dict[str, Optional[int]] = {"PAN": None, "TILT": None}
        self._tracker_stream_lag_samples_ms: dict[str, deque[float]] = {"PAN": deque(maxlen=30), "TILT": deque(maxlen=30)}
        self._tracker_follow_history: dict[str, deque[dict[str, float]]] = {
            "PAN": deque(maxlen=3600),
            "TILT": deque(maxlen=3600),
        }
        self._tracker_gain_reco_history: deque[dict[str, Any]] = deque(maxlen=3600)
        self._tracker_gain_reco_fields: dict[str, QLabel] = {}
        self._s_curve_motion_body: dict[str, Optional[dict[str, Any]]] = {"PAN": None, "TILT": None}
        self._drive_profile = DriveCommandProfiler(enabled=False, report_interval_sec=5.0, sample_window=300, motion_threshold_deg=0.03)
        self._tracker_feedback_warning_logged: dict[str, bool] = {"PAN": False, "TILT": False}
        self._tracker_velocity_quantization_notice: dict[str, Optional[tuple[float, float, float, float]]] = {
            "PAN": None,
            "TILT": None,
        }
        self._tracker_velocity_burst_phase: dict[str, float] = {"PAN": 0.0, "TILT": 0.0}
        self._tracker_shadow_log_ms: int = 0
        self._build_tracker_follow_debug_dock()
        self._restart_tracker_control_timer()
        self._tracker_settle_timer.start()
        self._panel_sync_timer.start()
        self._init_target_designator()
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
        self._td_close_review_dialog()
        for dlg in (
            self._settings,
            self._drive_health_dialog,
            getattr(self, "_tracker_follow_dialog", None),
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
        self._status_td = StatusField("TD", width=self.STATUS_FIELD_WIDTH)
        self._status_td.set_status("OFF", tone="neutral", tooltip="Target Designator")
        self._status_td.setVisible(bool(self.cfg.target_designator.feature_enabled))
        # Display only: the five fields share the free space equally (same stretch, same
        # minimum) up to the date/time box, and shrink on narrow / high-DPI screens.
        for field in (self._status_system, self._status_safety, self._status_command,
                      self._status_panel_text, self._status_td):
            field.setMinimumWidth(self.STATUS_FIELD_MIN_WIDTH)
            field.setMaximumWidth(16777215)
            field.setSizePolicy(QSizePolicy.Policy.Expanding, field.sizePolicy().verticalPolicy())
            self._status.addWidget(field, 1)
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
        # Date on the first line, time below, centred: fully visible at the TD field width.
        self._clock_label.setFixedWidth(self.CLOCK_FIELD_WIDTH)
        self._clock_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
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
        self._last_command_status_text = str(text or "-")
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
                ("low_light_ret", "Low Light Reticle"),
                ("thermal_ret", "Thermal Reticle"),
                ("tracker_ret", "Tracker Reticle"),
                ("tracker_bb", "Bounding Box"),
                ("lrf_range", "LRF Range"),
            ),
        )
        cam_tracker, tracker_fields = self._build_field_box(
            "Telemetry",
            (
                ("seq", "Seq"),
                ("camera_id", "Camera ID"),
                ("payload_type", "Payload Type"),
                ("camera_mode", "Mode"),
                ("camera_tracker_mode", "Tracker Mode"),
                ("owl_time", "OWL Time"),
                ("camera_time", "Camera Time"),
                ("camera_latency", "Camera Latency"),
            ),
        )
        cam_system, system_fields = self._build_field_box(
            "System State",
            (
                ("camera_link", "Camera Link"),
                ("sys_temp", "System Temp"),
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
        button_key = str(button_label or "").upper().strip()
        button_def = _SOFT_PANEL_BUTTONS.get(button_key)
        if button_def is None:
            return
        input_name, panel_id, section = button_def
        self.panel_io.publish_input_state(panel_id, input_name, 1 if pressed else 0, section=section)
        if pressed:
            relay_name = _ESI_RELAY_COMMANDS.get(button_key)
            if relay_name:
                self._send_esi_relay_command(relay_name)

    def _send_esi_relay_command(self, command_name: str) -> None:
        payload = {
            "type": "Command",
            "name": str(command_name),
            "id": f"{command_name}-{int(time.time() * 1000)}",
        }
        iface = str(getattr(self.cfg.transport, "iface", "") or "").strip()
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP) as sock:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("B", 1))
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, struct.pack("B", 1))
                if iface and iface != "0.0.0.0":
                    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface))
                sock.sendto(
                    json.dumps(payload, separators=(",", ":")).encode("utf-8"),
                    (_ESI_RELAY_GROUP, _ESI_RELAY_PORT),
                )
            detail = f"ESI relay sent: {command_name} -> {_ESI_RELAY_GROUP}:{_ESI_RELAY_PORT}"
            self._set_command_status(detail, good=True, tooltip=detail)
            log.info("%s iface=%s", detail, iface or "default")
        except Exception as e:
            detail = f"ESI relay send failed for {command_name}: {e}"
            self._set_command_status(detail, good=False, tooltip=detail)
            self._event_entries.append(Event(datetime.now(), "ERROR", detail))
            self._refresh_event_view()
            log.exception("ESI relay send failed for %s", command_name)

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

    def _build_debug_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        note = QLabel(
            "Use Tracker Debug from the top bar to open the live tracking graphs and gate/debug modal."
        )
        note.setWordWrap(True)
        lay.addWidget(note)
        lay.addWidget(self._event_box())
        page.setLayout(lay)
        return page

    def _build_tracker_follow_debug_dock(self) -> None:
        self._tracker_follow_dialog: Optional[QDialog] = None
        self._tracker_follow_tabs: Optional[QTabWidget] = None
        self._tracker_axis_graphs: dict[str, TrackerAxisGraphWidget] = {}
        self._tracker_s_curve_graphs: dict[str, TrackerSCurveGraphWidget] = {}
        self._tracker_trace_checks: dict[str, dict[str, QCheckBox]] = {"PAN": {}, "TILT": {}}
        self._tracker_follow_axis_fields: dict[str, dict[str, QLabel]] = {}
        self._tracker_demand_summary_fields: dict[str, dict[str, QLabel]] = {}

    def _build_tracker_axis_graph_box(self, axis_name: str, graph: TrackerAxisGraphWidget) -> QGroupBox:
        box = QGroupBox(f"{str(axis_name or '').upper().strip() or 'AXIS'} Tracking Graph")
        layout = QVBoxLayout()
        controls = QHBoxLayout()
        controls.setContentsMargins(0, 0, 0, 0)
        controls.setSpacing(10)
        controls.addWidget(QLabel("Traces"))
        axis_key = str(axis_name or "").upper().strip()
        self._tracker_trace_checks.setdefault(axis_key, {})
        for key in graph.trace_keys():
            checkbox = QCheckBox(graph.trace_label(key))
            checkbox.setChecked(True)
            checkbox.toggled.connect(lambda checked, axis=axis_key, trace=key: self._on_tracker_trace_toggled(axis, trace, checked))
            self._tracker_trace_checks[axis_key][key] = checkbox
            controls.addWidget(checkbox)
        controls.addStretch(1)
        hint = QLabel("Wheel: zoom  Left-drag: pan  Shift+Wheel: scroll")
        controls.addWidget(hint)
        layout.addLayout(controls)
        layout.addWidget(graph, 1)
        box.setLayout(layout)
        return box

    def _selected_tracker_axis_graphs(self) -> list[tuple[str, TrackerAxisGraphWidget]]:
        return [(axis, widget) for axis, widget in self._tracker_axis_graphs.items() if widget is not None]

    def _reset_tracker_graph_zoom(self) -> None:
        for _axis, graph in self._selected_tracker_axis_graphs():
            graph.reset_view()
        for graph in self._tracker_s_curve_graphs.values():
            graph.reset_view()

    def _export_tracker_graphs_png(self) -> None:
        if self._tracker_follow_dialog is None or self._tracker_follow_tabs is None:
            return
        current_widget = self._tracker_follow_tabs.currentWidget()
        if current_widget is None:
            return
        path, _filter = QFileDialog.getSaveFileName(
            self._tracker_follow_dialog,
            "Export Tracker Debug PNG",
            str(Path.cwd() / "tracker_debug.png"),
            "PNG Files (*.png)",
        )
        if not path:
            return
        pixmap = QPixmap(current_widget.size())
        pixmap.fill(Qt.GlobalColor.transparent)
        current_widget.render(pixmap)
        if pixmap.save(path, "PNG"):
            self._set_command_status("TRACK DEBUG PNG SAVED", good=True, tooltip=path)
        else:
            self._set_command_status("TRACK DEBUG PNG FAILED", good=False, tooltip=path)

    def _export_tracker_graphs_csv(self) -> None:
        if self._tracker_follow_dialog is None or self._tracker_follow_tabs is None:
            return
        current_index = int(self._tracker_follow_tabs.currentIndex())
        default_name = "tracker_demand.csv" if current_index == 1 else "tracker_trajectory.csv"
        path, _filter = QFileDialog.getSaveFileName(
            self._tracker_follow_dialog,
            "Export Tracker Debug CSV",
            str(Path.cwd() / default_name),
            "CSV Files (*.csv)",
        )
        if not path:
            return
        if current_index == 1:
            ok = self._export_tracker_s_curve_csv_to_path(path)
        else:
            ok = self._export_tracker_history_csv(
                path,
                (
                    "timestamp_sec",
                    "axis",
                    "target_angle_deg",
                    "commanded_angle_deg",
                    "feedback_angle_deg",
                    "slip_error_deg",
                    "target_age_ms",
                    "feedback_age_ms",
                    "effective_delay_ms",
                    "camera_error_deg",
                    "predicted_error_deg",
                ),
            )
        self._set_command_status("TRACK DEBUG CSV SAVED" if ok else "TRACK DEBUG CSV FAILED", good=ok, tooltip=path)

    def _export_tracker_s_curve_png(self) -> None:
        self._export_tracker_graphs_png()

    def _export_tracker_s_curve_csv(self) -> None:
        if self._tracker_follow_dialog is None:
            return
        path, _filter = QFileDialog.getSaveFileName(
            self._tracker_follow_dialog,
            "Export Tracker Demand CSV",
            str(Path.cwd() / "tracker_demand.csv"),
            "CSV Files (*.csv)",
        )
        if not path:
            return
        ok = self._export_tracker_s_curve_csv_to_path(path)
        self._set_command_status("TRACK DEMAND CSV SAVED" if ok else "TRACK DEMAND CSV FAILED", good=ok, tooltip=path)

    def _export_tracker_s_curve_csv_to_path(self, path: str) -> bool:
        return self._export_tracker_history_csv(
            path,
            (
                "timestamp_sec",
                "axis",
                "feedback_angle_deg",
                "actual_velocity_deg_s",
                "actual_accel_deg_s2",
                "commanded_velocity_deg_s",
                "commanded_accel_deg_s2",
                "target_angle_deg",
                "commanded_angle_deg",
                "camera_error_deg",
                "predicted_error_deg",
                "slip_error_deg",
                "target_age_ms",
                "feedback_age_ms",
                "effective_delay_ms",
            ),
        )

    def _export_tracker_history_csv(
        self,
        path: str,
        fieldnames: tuple[str, ...],
        *,
        axes: tuple[str, ...] = ("PAN", "TILT"),
    ) -> bool:
        try:
            rows: list[dict[str, Any]] = []
            for axis in axes:
                for sample in self._tracker_follow_history.get(str(axis).upper().strip(), ()):
                    row = {"axis": str(axis).upper().strip()}
                    for field in fieldnames:
                        if field == "axis":
                            continue
                        row[field] = sample.get(field, "")
                    rows.append(row)
            rows.sort(key=lambda item: (float(item.get("timestamp_sec", 0.0) or 0.0), str(item.get("axis", ""))))
            with open(path, "w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=list(fieldnames))
                writer.writeheader()
                for row in rows:
                    writer.writerow({key: row.get(key, "") for key in fieldnames})
            return True
        except Exception:
            log.exception("Failed to export tracker history CSV")
            return False

    def _clear_tracker_graph_data(self) -> None:
        self._tracker_follow_history = {
            "PAN": deque(maxlen=3600),
            "TILT": deque(maxlen=3600),
        }
        self._tracker_gain_reco_history = deque(maxlen=3600)
        self._refresh_tracker_follow_graphs()
        self._refresh_tracker_follow_debug_panel()

    def _tracker_debug_capture_enabled(self) -> bool:
        return bool(self._tracker_follow_dialog is not None and self._tracker_follow_dialog.isVisible())

    def _build_tracker_dynamics_axis_box(self, axis: str, *, include_jerk: bool = True) -> QWidget:
        axis_name = str(axis or "").upper().strip()
        box = QGroupBox(f"{axis_name} Demanded Dynamics")
        layout = QVBoxLayout()
        summary = QGridLayout()
        summary.setHorizontalSpacing(10)
        summary.setVerticalSpacing(6)
        fields: dict[str, QLabel] = {}
        for row, (key, label_text) in enumerate(
            (
                ("current_velocity", "Current Cmd Velocity"),
                ("current_accel", "Current Cmd Acceleration"),
                ("max_velocity", "Max Cmd Velocity"),
                ("max_accel", "Max Cmd Acceleration"),
            )
        ):
            label = QLabel(label_text)
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            summary.addWidget(label, row, 0)
            summary.addWidget(value, row, 1)
            fields[key] = value
        self._tracker_demand_summary_fields[axis_name] = fields
        graph = TrackerSCurveGraphWidget(axis_name)
        self._tracker_s_curve_graphs[axis_name] = graph
        layout.addLayout(summary)
        layout.addWidget(graph, 1)
        if include_jerk:
            hint = QLabel("Wheel: zoom  Left-drag: pan  Shift+Wheel: scroll")
            layout.addWidget(hint)
        box.setLayout(layout)
        wrapper = QWidget()
        wrapper.setLayout(QVBoxLayout())
        wrapper.layout().setContentsMargins(0, 0, 0, 0)
        wrapper.layout().addWidget(box)
        return wrapper

    def _build_tracker_s_curve_axis_box(self, axis: str) -> QWidget:
        return self._build_tracker_dynamics_axis_box(axis)

    def _build_tracker_gain_recommendation_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        box = QGroupBox("Vector Gain Recommendations")
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(6)
        rows = (
            ("status", "Recommendation Status"),
            ("healthy_window", "Healthy Samples / Window"),
            ("current_gains", "Current Gains"),
            ("quality", "Input Quality"),
            ("kp_band", "Kp P10 / P50 / P90"),
            ("kp_avg", "Kp P10-P90 Avg"),
            ("kd_band", "Kd P10 / P50 / P90"),
            ("kd_avg", "Kd P10-P90 Avg"),
            ("ff_band", "FF P10 / P50 / P90"),
            ("ff_avg", "FF P10-P90 Avg"),
            ("notes", "Heuristic Notes"),
        )
        fields: dict[str, QLabel] = {}
        for row, (key, label_text) in enumerate(rows):
            label = QLabel(label_text)
            value = QLabel("-")
            value.setWordWrap(True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(label, row, 0)
            grid.addWidget(value, row, 1)
            fields[key] = value
        box.setLayout(grid)
        self._tracker_gain_reco_fields = fields

        note = QLabel(
            "Read-only heuristic recommendations from recent live tracker-follow samples. "
            "Suggestions are withheld when tracker age, FPS, or effective delay are outside a usable range."
        )
        note.setWordWrap(True)
        layout.addWidget(box)
        layout.addWidget(note)
        layout.addStretch(1)
        page.setLayout(layout)
        return page

    def _build_tracker_follow_axis_grid(self, axis: str) -> dict[str, Any]:
        container = QWidget()
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(6)
        fields: dict[str, QLabel] = {}
        rows = (
            ("target_angle_deg", "Target"),
            ("commanded_angle_deg", "Command"),
            ("feedback_angle_deg", "Feedback"),
            ("slip_error_deg", "Slip"),
            ("target_age_ms", "Target Age"),
            ("feedback_age_ms", "Feedback Age"),
            ("effective_delay_ms", "Effective Delay"),
            ("camera_error_deg", "Tracker Error"),
            ("predicted_error_deg", "Planner Error"),
            ("commanded_velocity_deg_s", "Demanded Velocity"),
            ("commanded_accel_deg_s2", "Demanded Accel"),
            ("primary_reason", "State / Reason"),
        )
        for row, (key, label_text) in enumerate(rows):
            label = QLabel(label_text)
            value = QLabel("-")
            value.setWordWrap(True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(label, row, 0)
            grid.addWidget(value, row, 1)
            fields[key] = value
        container.setLayout(grid)
        self._tracker_follow_axis_fields[str(axis or "").upper().strip()] = fields
        return {"container": container, "fields": fields}

    @staticmethod
    def _empty_tracker_command_debug_state() -> dict[str, str]:
        return {key: "-" for key, _label in _TRACKER_COMMAND_DEBUG_FIELD_ORDER}

    def _build_tracker_command_debug_grid(self, axis: str) -> dict[str, Any]:
        axis_name = str(axis or "").upper().strip()
        box = QGroupBox(f"{axis_name} Command / ACK")
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(6)
        fields: dict[str, QLabel] = {}
        for row, (key, label_text) in enumerate(_TRACKER_COMMAND_DEBUG_FIELD_ORDER):
            label = QLabel(label_text)
            value = QLabel("-")
            value.setWordWrap(True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(label, row, 0)
            grid.addWidget(value, row, 1)
            fields[key] = value
        box.setLayout(grid)
        self._tracker_command_debug_panels.setdefault(axis_name, []).append(fields)
        return {"container": box, "fields": fields}

    def _build_tracker_command_debug_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        layout.addWidget(self._build_tracker_command_debug_grid("PAN")["container"], 1)
        layout.addWidget(self._build_tracker_command_debug_grid("TILT")["container"], 1)
        page.setLayout(layout)
        return page

    def _refresh_tracker_command_debug_panel(self) -> None:
        for axis in ("PAN", "TILT"):
            state = self._tracker_command_debug.get(axis, {})
            for fields in self._tracker_command_debug_panels.get(axis, []):
                for key, label in fields.items():
                    label.setText(str(state.get(key, "-")))

    def _set_tracker_debug_field(self, fields: dict[str, Any], key: str, text: str, *, gating: bool | None) -> None:
        label = fields.get(key)
        if not isinstance(label, QLabel):
            return
        label.setText(str(text or "-"))
        if gating is None:
            label.setStyleSheet("")
        elif gating:
            label.setStyleSheet("color: #22c55e;")
        else:
            label.setStyleSheet("color: #f87171;")

    def _on_tracker_trace_toggled(self, axis: str, trace_key: str, checked: bool) -> None:
        graph = self._tracker_axis_graphs.get(str(axis or "").upper().strip())
        if graph is None:
            return
        graph.set_trace_enabled(trace_key, bool(checked))

    def _on_joystick_button_pressed(self, idx: int) -> None:
        if int(idx) != int(self._tracker.TRACKER_TOGGLE_BUTTON_ID):
            return
        self._tracker.set_toggle_button_state(True)
        self._tracking.reset()
        self._tracker_settle_status = None
        self._reset_tracker_settle_beep_state()
        self._status_tracker_mode = "WAITING" if self._tracker.enabled else "OFF"
        self._status_slew_source = "TRACKER" if self._tracker.enabled else "NONE"
        msg = self._tracker.last_reason
        self._set_command_status(msg, good=bool(self._tracker.enabled), tooltip=msg)
        log.info("Tracker slew toggle button pressed: idx=%s enabled=%s", idx, self._tracker.enabled)

    def _run_tracker_slew(self) -> None:
        if not bool(getattr(self._tracker, "enabled", False)):
            self._tracker_follow_idle_reason = "Tracker slew is off."
            self._status_tracker_mode = "OFF"
            self._status_slew_source = "NONE"
            self._tracker_settle_status = None
            self._reset_tracker_settle_beep_state()
            self._reset_tracker_motion_source()
            return
        if self._manual_tracker_override_active():
            self._tracker_settle_status = None
            self._reset_tracker_settle_beep_state()
            self._pause_tracker_for_manual_override("MANUAL OVERRIDE")
            return

        sample = self._current_tracking_sample()
        pan_mount = self._mount_feedback("PAN")
        tilt_mount = self._mount_feedback("TILT")
        status, plans = self._tracking.tick(sample=sample, pan_mount=pan_mount, tilt_mount=tilt_mount)
        self._record_tracker_follow_debug(sample=sample, result=status, pan_mount=pan_mount, tilt_mount=tilt_mount, now_ms=int(time.time() * 1000))
        self._tracker_follow_idle_reason = str(status.reason or "")
        self._status_tracker_mode = str(status.mode or "WAITING").upper().strip()
        self._status_slew_source = "TRACKER"
        self._tracker_settle_status = status
        tracker_age_ms = float(getattr(sample, "tracker_age_ms", -1.0) or -1.0) if sample is not None else -1.0
        tracker_transport_age_ms = float(getattr(sample, "tracker_transport_age_ms", -1.0) or -1.0) if sample is not None else -1.0
        tracker_rx_interval_ms = float(getattr(sample, "tracker_rx_interval_ms", -1.0) or -1.0) if sample is not None else -1.0
        tracker_rx_fps = float(getattr(sample, "tracker_rx_fps", -1.0) or -1.0) if sample is not None else -1.0
        if self.cfg.tracking_diagnostics.log_control_ticks:
            log.info(
                "VECTOR TICK: mode=%s reason=%s E=%.4f rate=%.4f desired_rate=%.4f correction=%.4f holding=%s pan=%.4f tilt=%.4f raw_pan=%.4f raw_tilt=%.4f pan_rate=%.4f tilt_rate=%.4f delay_ms=%.1f trk_age_ms=%.1f trk_transport_ms=%.1f trk_rx_ms=%.1f trk_fps=%.2f ff_rate=%.4f pan_q=%.4f tilt_q=%.4f pan_res=%.4f tilt_res=%.4f emit=%s",
                status.mode,
                status.reason,
                status.vector_error_deg,
                status.vector_rate_deg_s,
                status.desired_rate_deg_s,
                status.correction_rate_deg_s,
                status.holding,
                status.pan_error_deg,
                status.tilt_error_deg,
                status.raw_pan_error_deg,
                status.raw_tilt_error_deg,
                status.pan_error_rate_deg_s,
                status.tilt_error_rate_deg_s,
                float(status.compensation_delay_sec) * 1000.0,
                tracker_age_ms,
                tracker_transport_age_ms,
                tracker_rx_interval_ms,
                tracker_rx_fps,
                status.target_vec_rate_deg_s,
                status.pan_quantized_step_deg,
                status.tilt_quantized_step_deg,
                status.pan_residual_deg,
                status.tilt_residual_deg,
                status.should_emit,
            )
        if plans:
            sent = self._send_tracker_targets(plans)
            if sent:
                self._tracker_motion_active = True
                self._status_slew_source = "TRACKER"
                self._set_command_status(status.emit_reason or "TRACKING", good=True, tooltip=status.reason)
        elif self.cfg.tracking_diagnostics.log_no_emit_reasons:
            log.info(
                "VECTOR TRACK HOLD: reason=%s E=%.4f pan=%.4f tilt=%.4f raw_pan=%.4f raw_tilt=%.4f pan_rate=%.4f tilt_rate=%.4f delay_ms=%.1f trk_age_ms=%.1f trk_transport_ms=%.1f trk_rx_ms=%.1f trk_fps=%.2f ff_rate=%.4f pan_res=%.4f tilt_res=%.4f",
                status.reason,
                status.vector_error_deg,
                status.pan_error_deg,
                status.tilt_error_deg,
                status.raw_pan_error_deg,
                status.raw_tilt_error_deg,
                status.pan_error_rate_deg_s,
                status.tilt_error_rate_deg_s,
                float(status.compensation_delay_sec) * 1000.0,
                tracker_age_ms,
                tracker_transport_age_ms,
                tracker_rx_interval_ms,
                tracker_rx_fps,
                status.target_vec_rate_deg_s,
                status.pan_residual_deg,
                status.tilt_residual_deg,
            )

    def _reset_tracker_settle_beep_state(self) -> None:
        self._stop_tracker_settle_beep()
        self._tracker_settle_start_ms = 0
        self._tracker_settle_beeped = False

    def _service_tracker_settle_beep(self) -> None:
        status = self._tracker_settle_status
        if status is None:
            self._reset_tracker_settle_beep_state()
            return
        self._update_tracker_settle_beep(status)

    def _reset_tracker_settle_beep_state_with_reason(self, reason: str) -> None:
        if bool(self._tracker_settle_beeped):
            log.info("TRACKER SETTLE STOP: reason=%s", reason)
        if int(self._tracker_settle_start_ms) > 0 and not bool(self._tracker_settle_beeped):
            dwell_ms = max(0, int(time.time() * 1000) - int(self._tracker_settle_start_ms))
            log.info("TRACKER SETTLE RESET: reason=%s dwell_ms=%d", reason, dwell_ms)
        self._reset_tracker_settle_beep_state()

    def _update_tracker_settle_beep(self, status) -> None:
        alert_cfg = self.cfg.tracker_settle_alert
        now_ms = int(time.time() * 1000)
        if not bool(getattr(alert_cfg, "enabled", True)):
            self._reset_tracker_settle_beep_state()
            return
        mode = str(getattr(status, "mode", "") or "").upper().strip()
        if mode not in ("TRACKING", "HOLDING"):
            self._reset_tracker_settle_beep_state_with_reason(f"mode={mode or 'NONE'}")
            return
        raw_pan_error_deg = getattr(status, "raw_pan_error_deg", None)
        raw_tilt_error_deg = getattr(status, "raw_tilt_error_deg", None)
        if raw_pan_error_deg is None or raw_tilt_error_deg is None:
            settle_error_deg = abs(float(getattr(status, "vector_error_deg", 0.0) or 0.0))
            raw_pan_error_deg = float(raw_pan_error_deg or 0.0)
            raw_tilt_error_deg = float(raw_tilt_error_deg or 0.0)
        else:
            raw_pan_error_deg = float(raw_pan_error_deg)
            raw_tilt_error_deg = float(raw_tilt_error_deg)
            settle_error_deg = math.hypot(raw_pan_error_deg, raw_tilt_error_deg)
        if (now_ms - int(self._tracker_settle_debug_last_ms or 0)) >= 1000:
            self._tracker_settle_debug_last_ms = now_ms
            threshold_deg = float(getattr(alert_cfg, "error_threshold_deg", 0.8) or 0.8)
            dwell_target_ms = max(1, int(getattr(alert_cfg, "stable_dwell_ms", 1000) or 1000))
            dwell_elapsed_ms = 0
            if int(self._tracker_settle_start_ms) > 0:
                dwell_elapsed_ms = max(0, now_ms - int(self._tracker_settle_start_ms))
            log.info(
                "TRACKER SETTLE HEARTBEAT: enabled=%s mode=%s tracking_enabled=%s settle_error_deg=%.4f threshold_deg=%.4f dwell_elapsed_ms=%d dwell_target_ms=%d start_ms=%d beeped=%s raw_pan_deg=%.4f raw_tilt_deg=%.4f",
                bool(getattr(alert_cfg, "enabled", True)),
                mode or "NONE",
                bool(getattr(self._tracker, "enabled", False)),
                settle_error_deg,
                threshold_deg,
                dwell_elapsed_ms,
                dwell_target_ms,
                int(self._tracker_settle_start_ms or 0),
                bool(self._tracker_settle_beeped),
                raw_pan_error_deg,
                raw_tilt_error_deg,
            )
        if settle_error_deg > float(getattr(alert_cfg, "error_threshold_deg", 0.8) or 0.8):
            self._reset_tracker_settle_beep_state_with_reason(
                f"settle_error_deg={settle_error_deg:.4f} threshold_deg={float(getattr(alert_cfg, 'error_threshold_deg', 0.8) or 0.8):.4f}"
            )
            return
        if int(self._tracker_settle_start_ms) <= 0:
            self._tracker_settle_start_ms = now_ms
            self._tracker_settle_beeped = False
            log.info(
                "TRACKER SETTLE ARM: mode=%s settle_error_deg=%.4f raw_pan_deg=%.4f raw_tilt_deg=%.4f dwell_target_ms=%d",
                mode,
                settle_error_deg,
                raw_pan_error_deg,
                raw_tilt_error_deg,
                max(1, int(getattr(alert_cfg, "stable_dwell_ms", 1000) or 1000)),
            )
            return
        if self._tracker_settle_beeped:
            return
        dwell_ms = max(1, int(getattr(alert_cfg, "stable_dwell_ms", 1000) or 1000))
        if now_ms - int(self._tracker_settle_start_ms or now_ms) < dwell_ms:
            return
        self._tracker_settle_beeped = True
        log.info(
            "TRACKER SETTLE BEEP: settle_error_deg=%.4f raw_pan_deg=%.4f raw_tilt_deg=%.4f dwell_ms=%d",
            settle_error_deg,
            raw_pan_error_deg,
            raw_tilt_error_deg,
            now_ms - int(self._tracker_settle_start_ms),
        )
        self._emit_tracker_settle_beep()

    def _emit_tracker_settle_beep(self) -> None:
        alert_cfg = self.cfg.tracker_settle_alert
        beep_hz = max(1, int(getattr(alert_cfg, "beep_hz", 1000) or 1000))

        existing = self._tracker_settle_tone_thread
        if existing is not None and existing.is_alive():
            return
        self._tracker_settle_tone_stop.clear()

        def _play() -> None:
            try:
                if winsound is not None:
                    tone_file = str(self._ensure_tracker_settle_tone_file(beep_hz))
                    winsound.PlaySound(
                        tone_file,
                        winsound.SND_FILENAME | winsound.SND_ASYNC | winsound.SND_LOOP,
                    )
                    while not self._tracker_settle_tone_stop.wait(0.1):
                        pass
                    winsound.PlaySound(None, 0)
                    return
                while not self._tracker_settle_tone_stop.is_set():
                    try:
                        QApplication.beep()
                    except Exception:
                        pass
                    time.sleep(0.2)
            finally:
                self._tracker_settle_tone_thread = None

        self._tracker_settle_tone_thread = threading.Thread(
            target=_play, name="tracker-settle-beep", daemon=True
        )
        self._tracker_settle_tone_thread.start()

    def _stop_tracker_settle_beep(self) -> None:
        self._tracker_settle_tone_stop.set()
        if winsound is not None:
            try:
                winsound.PlaySound(None, 0)
            except Exception:
                pass

    def _ensure_tracker_settle_tone_file(self, beep_hz: int) -> Path:
        tone_file = self._tracker_settle_tone_file
        if tone_file is not None and tone_file.exists() and tone_file.stem.endswith(f"_{int(beep_hz)}hz"):
            return tone_file
        tone_file = Path(tempfile.gettempdir()) / f"wcs_tracker_settle_{int(beep_hz)}hz.wav"
        sample_rate = 22050
        duration_sec = 1.0
        amplitude = 12000
        frame_count = max(1, int(sample_rate * duration_sec))
        with wave.open(str(tone_file), "wb") as wav_file:
            wav_file.setnchannels(1)
            wav_file.setsampwidth(2)
            wav_file.setframerate(sample_rate)
            frames = bytearray()
            for idx in range(frame_count):
                sample = int(amplitude * math.sin((2.0 * math.pi * float(beep_hz) * idx) / sample_rate))
                frames.extend(struct.pack("<h", sample))
            wav_file.writeframes(bytes(frames))
        self._tracker_settle_tone_file = tone_file
        return tone_file

    def _tracker_sample_key(self, sample: TrackingInputSample) -> tuple[Any, ...]:
        return (
            round(float(sample.timestamp_sec), 6),
            round(float(sample.pan_camera_error_deg), 6),
            round(float(sample.tilt_camera_error_deg), 6),
            bool(sample.target_valid),
        )

    def _current_tracking_sample(self) -> TrackingInputSample | None:
        tracker = self.model.tracker
        pan_error = getattr(tracker, "tracker_pan_offset_deg", None)
        tilt_error = getattr(tracker, "tracker_tilt_offset_deg", None)
        if pan_error is None or tilt_error is None:
            return None
        timestamp_sec = time.time()
        tracker_time_us = getattr(tracker, "tracker_time_us", None)
        if tracker_time_us is not None:
            try:
                timestamp_sec = float(tracker_time_us) / 1_000_000.0
            except Exception:
                timestamp_sec = time.time()
        sample_age_sec = None
        tracker_age_ms = getattr(tracker, "tracker_age_ms", None)
        if tracker_age_ms is not None:
            try:
                sample_age_sec = max(0.0, float(tracker_age_ms) / 1000.0)
            except Exception:
                sample_age_sec = None
        tx_queue_latency_sec = self._tracker_tx_queue_latency_sec()
        downstream_latency_sec = self._tracker_dynamic_downstream_latency_sec()
        return TrackingInputSample(
            timestamp_sec=timestamp_sec,
            pan_camera_error_deg=float(pan_error),
            tilt_camera_error_deg=float(tilt_error),
            target_valid=not bool(getattr(tracker, "stale", True)) and bool(getattr(tracker, "tracker_valid", True)),
            tracker_confidence=getattr(tracker, "tracker_confidence", None),
            camera_id=getattr(tracker, "tracker_camera_id", None),
            tracker_state=getattr(tracker, "tracker_state", None) or getattr(tracker, "tracker_status", None),
            tracker_age_ms=tracker_age_ms,
            tracker_transport_age_ms=getattr(tracker, "tracker_transport_age_ms", None),
            tracker_rx_interval_ms=getattr(tracker, "tracker_rx_interval_ms", None),
            tracker_rx_fps=getattr(tracker, "tracker_rx_fps", None),
            tracker_time_us=tracker_time_us,
            sample_age_sec=sample_age_sec,
            tracker_processing_latency_sec=(
                max(0.0, float(getattr(tracker, "trk_latency_us", 0) or 0.0) / 1_000_000.0)
                if getattr(tracker, "trk_latency_us", None) is not None
                else None
            ),
            wcs_tx_queue_latency_sec=tx_queue_latency_sec,
            downstream_latency_sec=downstream_latency_sec,
        )

    def _apply_command_dispatch_config(self, cfg: AppConfig) -> None:
        """@brief Sync dispatch-arbitration tuning (D-07) from CommandDispatchSection."""
        dispatch_cfg = cfg.command_dispatch
        self._tracker_vector_window_ms = int(dispatch_cfg.vector_window_ms)
        self._tracker_vector_priority_rate_deg_s = float(dispatch_cfg.vector_priority_rate_deg_s)
        self._tracker_dispatch_rebalance_streak_threshold = int(dispatch_cfg.dispatch_rebalance_streak_threshold)
        self._tracker_dispatch_rebalance_score_margin = float(dispatch_cfg.dispatch_rebalance_score_margin)
        self._tracker_vector_max_wait_cycles = int(dispatch_cfg.vector_max_wait_cycles)
        self._tracker_vector_plan_hold_cycles = int(dispatch_cfg.vector_plan_hold_cycles)
        self._tracker_vector_plan_hold_min_error_deg = float(dispatch_cfg.vector_plan_hold_min_error_deg)
        self._tracker_vector_command_delta_scale = float(dispatch_cfg.vector_command_delta_scale)
        self._tracker_vector_command_delta_recent_ms = int(dispatch_cfg.vector_command_delta_recent_ms)
        self._tracker_vector_max_target_offset_deg = float(dispatch_cfg.vector_max_target_offset_deg)
        self._tracker_feedback_slew_min_interval_ms = int(dispatch_cfg.feedback_slew_min_interval_ms)

    def _restart_tracker_control_timer(self) -> None:
        interval_ms = max(5, int(round(1000.0 / max(1.0, float(self.cfg.tracking.control_loop_hz)))))
        self._tracker_control_timer.stop()
        self._tracker_control_timer.setInterval(interval_ms)
        self._tracker_control_timer.start()

    def _mount_feedback(self, axis: str) -> MountAxisFeedback:
        axis_name = str(axis or "").upper().strip()
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        angle = getattr(axis_state, "actual_deg", None)
        if angle is None:
            angle = getattr(axis_state, "angle_feedback_deg", None)
        rate = getattr(axis_state, "feedback_velocity_deg_s", None)
        feedback_ms = getattr(axis_state, "feedback_sample_time_ms", None)
        has_feedback_timestamp = feedback_ms is not None
        if feedback_ms is None:
            feedback_ms = int(time.time() * 1000)
        latency_ms = max(0.0, float(getattr(self.cfg.vector_control, "feedback_latency_ms", 0.0)))
        compensated_feedback_ms = max(0.0, float(feedback_ms) - latency_ms)
        return MountAxisFeedback(
            angle_deg=float(angle if angle is not None else 0.0),
            rate_deg_s=float(rate if rate is not None else 0.0),
            timestamp_sec=compensated_feedback_ms / 1000.0,
            stale=bool(getattr(axis_state.comms, "stale", True)),
            timestamp_source=f"{axis_name or 'AXIS'}_FEEDBACK",
            timestamp_valid_for_latency=has_feedback_timestamp,
            feedback_lcu_drv_timestamp_us=getattr(axis_state, "feedback_lcu_drv_timestamp_us", None),
            feedback_local_time_utc_us=getattr(axis_state, "feedback_local_time_utc_us", None),
            clock_skew_est_us=getattr(self.model, "lcu_clock_skew_est_us", None),
        )

    def _hold_tracker_position(self, reason: str) -> None:
        reason_text = str(reason or "TRACKER HOLD").strip() or "TRACKER HOLD"
        self._set_command_status(reason_text, good=False, tooltip=reason_text)

    def _auto_disable_tracker_slew(self, reason: str) -> None:
        reason_text = str(reason or "TRACKER SLEW OFF").strip() or "TRACKER SLEW OFF"
        self._tracker.disable(reason_text)
        self._tracker_settle_status = None
        self._reset_tracker_settle_beep_state()
        self._reset_tracker_feedback_wait()
        self._reset_tracker_motion_source()
        self._status_tracker_mode = "OFF"
        self._status_slew_source = "NONE"
        self._tracker_follow_idle_reason = reason_text

    def _send_tracker_targets(self, result) -> bool:
        plans = list(result or [])
        if not plans:
            return False
        ok = True
        for plan in plans:
            ok = self._send_tracker_target_single(plan) and ok
        return ok

    def _send_tracker_target_single(self, plan: dict) -> bool:
        if isinstance(plan, VectorCommandPlan):
            axis_name = str(plan.axis).upper().strip()
            axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
            gate = self.safety_gate.gate(axis_state, "MOVE")
            if not gate.allowed:
                self._set_safety_status(gate.reason, good=False, tooltip=gate.reason)
                return False
            try:
                payload = self.command_builder.build(
                    self.command_builder.cmd_move_to_position_deg(
                        axis_name,
                        float(plan.target_deg),
                        float(plan.velocity_deg_s),
                        float(plan.accel_deg_s2),
                        float(plan.accel_deg_s2),
                        motion_source="TRACK",
                    )
                )
            except Exception as exc:
                detail = f"{axis_name} TRACK COMMAND BUILD FAILED: {exc}"
                self._set_command_status(detail, good=False, tooltip=detail)
                return False
            if not isinstance(payload.get("meta"), dict):
                payload["meta"] = {}
            payload["meta"]["pri_kind"] = "TRACK"
            payload["meta"]["axis"] = axis_name
            self._log_track_tx_debug(payload)
            sent = self._send_command_guarded(payload, blocked_reason="TRACKER TX BLOCKED: push button panel not connected")
            if sent:
                self._set_axis_command_reference(axis_name, float(plan.target_deg), "TRACK")
                self._tracker_last_motion_body[axis_name] = {
                    "target_deg": float(plan.target_deg),
                    "velocity": float(plan.velocity_deg_s),
                    "accel": float(plan.accel_deg_s2),
                    "decel": float(plan.accel_deg_s2),
                    "motion_source": "TRACK",
                }
                self._note_tracker_command_sent(axis_name, float(plan.target_deg))
            return sent
        return False

    def _reset_tracker_feedback_wait(self) -> None:
        self._tracker_feedback_wait = {"PAN": False, "TILT": False}

    def _note_tracker_command_sent(self, axis: str, target_deg: float) -> None:
        axis_name = str(axis or "").upper().strip()
        now_ms = int(time.time() * 1000)
        self._tracker_feedback_last_command_ms[axis_name] = now_ms
        self._tracker_feedback_command_ms[axis_name] = now_ms
        self._tracker_feedback_command_deg[axis_name] = float(target_deg)

    def _record_tracker_follow_debug(
        self,
        *,
        sample: TrackingInputSample | None,
        result,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
        now_ms: int,
    ) -> None:
        self._last_tracking_sample = sample
        self._last_tracking_result = result
        self._last_tracking_update_ms = now_ms
        if sample is not None and result is not None:
            self._append_tracker_follow_sample(axis="PAN", sample=sample, result=result, mount=pan_mount, now_ms=now_ms)
            self._append_tracker_follow_sample(axis="TILT", sample=sample, result=result, mount=tilt_mount, now_ms=now_ms)
            self._append_tracker_gain_recommendation_sample(
                sample=sample,
                result=result,
                pan_mount=pan_mount,
                tilt_mount=tilt_mount,
                now_ms=now_ms,
            )
        self._refresh_tracker_follow_graphs()
        self._refresh_tracker_follow_debug_panel()

    def _append_tracker_follow_sample(
        self,
        axis: str,
        *,
        sample: TrackingInputSample,
        result,
        mount: MountAxisFeedback,
        now_ms: int,
    ) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        camera_error_deg = float(sample.pan_camera_error_deg if axis_name == "PAN" else sample.tilt_camera_error_deg)
        feedback_angle_deg = float(
            axis_state.angle_feedback_deg
            if axis_state.angle_feedback_deg is not None
            else (axis_state.actual_deg if axis_state.actual_deg is not None else mount.angle_deg)
        )
        target_angle_deg = float(mount.angle_deg) + float(camera_error_deg)
        commanded_angle_deg = float(
            axis_state.commanded_deg
            if axis_state.commanded_deg is not None
            else (
                self._tracker_feedback_command_deg.get(axis_name)
                if self._tracker_feedback_command_deg.get(axis_name) is not None
                else target_angle_deg
            )
        )
        command_body = self._tracker_last_motion_body.get(axis_name) or {}
        commanded_velocity_deg_s = abs(float(_as_float(command_body.get("velocity")) or 0.0))
        commanded_accel_deg_s2 = abs(float(_as_float(command_body.get("accel")) or 0.0))
        measured_velocity_deg_s = float(axis_state.feedback_velocity_deg_s if axis_state.feedback_velocity_deg_s is not None else mount.rate_deg_s)
        predicted_error_deg = float(result.pan_error_deg if axis_name == "PAN" else result.tilt_error_deg)
        upstream_sec, own_sec, downstream_sec = self._tracker_latency_breakdown(
            sample=sample,
            mount=mount,
            now_sec=float(now_ms) / 1000.0,
        )
        target_age_ms = max(0.0, float(upstream_sec) * 1000.0) if upstream_sec is not None else None
        feedback_age_ms = max(0.0, float(downstream_sec) * 1000.0) if downstream_sec is not None else None
        effective_delay_ms = None
        if upstream_sec is not None or own_sec is not None or downstream_sec is not None:
            effective_delay_ms = max(
                0.0,
                (float(upstream_sec or 0.0) + float(own_sec or 0.0) + float(downstream_sec or 0.0)) * 1000.0,
            )
        self._append_motion_history_sample(
            axis=axis_name,
            ts_sec=float(now_ms) / 1000.0,
            feedback_angle_deg=feedback_angle_deg,
            measured_velocity_deg_s=measured_velocity_deg_s,
            command_position_deg=commanded_angle_deg,
            command_velocity_deg_s=commanded_velocity_deg_s,
            command_accel_deg_s2=commanded_accel_deg_s2,
            camera_error_deg=camera_error_deg,
            predicted_error_deg=predicted_error_deg,
            desired_angle_deg=target_angle_deg,
            target_age_ms=target_age_ms,
            feedback_age_ms=feedback_age_ms,
            effective_delay_ms=effective_delay_ms,
        )

    def _append_motion_history_sample(
        self,
        axis: str,
        *,
        ts_sec: float,
        feedback_angle_deg: float,
        measured_velocity_deg_s: float,
        command_position_deg: float,
        command_velocity_deg_s: float,
        command_accel_deg_s2: float,
        camera_error_deg: float,
        predicted_error_deg: float,
        desired_angle_deg: float,
        target_age_ms: float | None = None,
        feedback_age_ms: float | None = None,
        effective_delay_ms: float | None = None,
    ) -> None:
        if not self._tracker_debug_capture_enabled():
            return
        axis_name = str(axis or "").upper().strip()
        history = self._tracker_follow_history.setdefault(axis_name, deque(maxlen=3600))
        actual_accel_deg_s2 = 0.0
        if history:
            prev = history[-1]
            prev_ts = float(prev.get("timestamp_sec", ts_sec))
            dt = max(1e-6, float(ts_sec) - prev_ts)
            prev_vel = float(prev.get("actual_velocity_deg_s", measured_velocity_deg_s))
            actual_accel_deg_s2 = (float(measured_velocity_deg_s) - prev_vel) / dt
        history.append(
            {
                "timestamp_sec": float(ts_sec),
                "target_angle_deg": float(desired_angle_deg),
                "commanded_angle_deg": float(command_position_deg),
                "feedback_angle_deg": float(feedback_angle_deg),
                "slip_error_deg": float(command_position_deg) - float(feedback_angle_deg),
                "camera_error_deg": float(camera_error_deg),
                "predicted_error_deg": float(predicted_error_deg),
                "actual_velocity_deg_s": float(measured_velocity_deg_s),
                "actual_accel_deg_s2": float(actual_accel_deg_s2),
                "commanded_velocity_deg_s": abs(float(command_velocity_deg_s)),
                "commanded_accel_deg_s2": abs(float(command_accel_deg_s2)),
                "target_age_ms": float(target_age_ms) if target_age_ms is not None else None,
                "feedback_age_ms": float(feedback_age_ms) if feedback_age_ms is not None else None,
                "effective_delay_ms": float(effective_delay_ms) if effective_delay_ms is not None else None,
            }
        )

    def _append_tracker_gain_recommendation_sample(
        self,
        *,
        sample: TrackingInputSample,
        result,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
        now_ms: int,
    ) -> None:
        if not self._tracker_debug_capture_enabled():
            return
        upstream_sec, own_sec, downstream_pan_sec = self._tracker_latency_breakdown(
            sample=sample,
            mount=pan_mount,
            now_sec=float(now_ms) / 1000.0,
        )
        _upstream_tilt_sec, _own_tilt_sec, downstream_tilt_sec = self._tracker_latency_breakdown(
            sample=sample,
            mount=tilt_mount,
            now_sec=float(now_ms) / 1000.0,
        )
        downstream_samples = [value for value in (downstream_pan_sec, downstream_tilt_sec) if value is not None]
        downstream_avg_sec = (sum(float(value) for value in downstream_samples) / float(len(downstream_samples))) if downstream_samples else None
        effective_delay_ms = None
        if upstream_sec is not None or own_sec is not None or downstream_avg_sec is not None:
            effective_delay_ms = max(
                0.0,
                (float(upstream_sec or 0.0) + float(own_sec or 0.0) + float(downstream_avg_sec or 0.0)) * 1000.0,
            )
        tracker_age_ms = _as_float(getattr(sample, "tracker_age_ms", None))
        tracker_fps = _as_float(getattr(sample, "tracker_rx_fps", None))
        vector_error_deg = abs(float(getattr(result, "vector_error_deg", 0.0) or 0.0))
        opening_rate_deg_s = max(0.0, float(getattr(result, "opening_rate_deg_s", 0.0) or 0.0))
        target_vec_rate_deg_s = max(0.0, float(getattr(result, "target_vec_rate_deg_s", 0.0) or 0.0))
        vector_rate_deg_s = max(0.0, float(getattr(result, "vector_rate_deg_s", 0.0) or 0.0))
        healthy = (
            bool(getattr(sample, "target_valid", False))
            and (tracker_age_ms is None or tracker_age_ms <= 400.0)
            and (tracker_fps is None or tracker_fps >= 12.0)
            and (effective_delay_ms is None or effective_delay_ms <= 250.0)
            and vector_error_deg >= max(0.03, float(self.cfg.quantization.min_effective_angle_deg))
        )
        self._tracker_gain_reco_history.append(
            {
                "timestamp_sec": float(now_ms) / 1000.0,
                "healthy": bool(healthy),
                "tracker_age_ms": tracker_age_ms,
                "tracker_fps": tracker_fps,
                "effective_delay_ms": effective_delay_ms,
                "vector_error_deg": vector_error_deg,
                "opening_rate_deg_s": opening_rate_deg_s,
                "target_vec_rate_deg_s": target_vec_rate_deg_s,
                "vector_rate_deg_s": vector_rate_deg_s,
                "should_emit": bool(getattr(result, "should_emit", False)),
                "mode": str(getattr(result, "mode", "") or ""),
                "reason": str(getattr(result, "reason", "") or ""),
            }
        )

    def _capture_manual_motion_history(self) -> None:
        return

    def _sync_tracker_follow_debug_dock(self) -> None:
        self._btn_tracker_debug.setEnabled(True)
        if self._tracker_follow_dialog is not None and self._tracker_follow_dialog.isVisible():
            self._refresh_tracker_follow_debug_panel()

    def _sync_tracker_follow_dialog_bounds(self) -> None:
        if self._tracker_follow_dialog is None:
            return
        target_size = self.size()
        self._tracker_follow_dialog.setMinimumSize(target_size)
        self._tracker_follow_dialog.setMaximumSize(target_size)
        self._tracker_follow_dialog.resize(target_size)
        self._tracker_follow_dialog.move(self.mapToGlobal(self.rect().topLeft()))

    def _show_tracker_follow_debug_window(self) -> None:
        if self._tracker_follow_dialog is None:
            dialog = QDialog(self)
            dialog.setWindowTitle("Tracker Debug")
            root = QVBoxLayout()
            controls = QHBoxLayout()
            btn_reset = QPushButton("Reset Zoom")
            btn_reset.clicked.connect(self._reset_tracker_graph_zoom)
            btn_png = QPushButton("Export PNG")
            btn_png.clicked.connect(self._export_tracker_graphs_png)
            btn_csv = QPushButton("Export CSV")
            btn_csv.clicked.connect(self._export_tracker_graphs_csv)
            btn_clear = QPushButton("Clear History")
            btn_clear.clicked.connect(self._clear_tracker_graph_data)
            btn_close = QPushButton("Close")
            btn_close.clicked.connect(dialog.close)
            for widget in (btn_reset, btn_png, btn_csv, btn_clear):
                controls.addWidget(widget)
            controls.addStretch(1)
            controls.addWidget(btn_close)
            root.addLayout(controls)

            tabs = QTabWidget()
            tabs.tabBar().setExpanding(True)

            trajectory_tab = QWidget()
            trajectory_layout = QGridLayout()
            trajectory_layout.setContentsMargins(0, 0, 0, 0)
            trajectory_layout.setHorizontalSpacing(10)
            trajectory_layout.setVerticalSpacing(10)
            for column, axis in enumerate(("PAN", "TILT")):
                graph = TrackerAxisGraphWidget(axis)
                self._tracker_axis_graphs[axis] = graph
                trajectory_layout.addWidget(self._build_tracker_axis_graph_box(axis, graph), 0, column)
                trajectory_layout.addWidget(self._build_tracker_follow_axis_grid(axis)["container"], 1, column)
                trajectory_layout.setColumnStretch(column, 1)
            trajectory_tab.setLayout(trajectory_layout)

            dynamics_tab = QWidget()
            dynamics_layout = QGridLayout()
            dynamics_layout.setContentsMargins(0, 0, 0, 0)
            dynamics_layout.setHorizontalSpacing(10)
            dynamics_layout.setVerticalSpacing(10)
            dynamics_layout.addWidget(self._build_tracker_dynamics_axis_box("PAN"), 0, 0)
            dynamics_layout.addWidget(self._build_tracker_dynamics_axis_box("TILT"), 0, 1)
            dynamics_layout.setColumnStretch(0, 1)
            dynamics_layout.setColumnStretch(1, 1)
            dynamics_tab.setLayout(dynamics_layout)

            tabs.addTab(trajectory_tab, "Trajectory")
            tabs.addTab(dynamics_tab, "Demanded Rates")
            tabs.addTab(self._build_tracker_gain_recommendation_tab(), "Gain Recommendations")
            tabs.addTab(self._build_tracker_command_debug_tab(), "Command / ACK")
            root.addWidget(tabs, 1)
            dialog.setLayout(root)

            self._tracker_follow_dialog = dialog
            self._tracker_follow_tabs = tabs
            self._sync_tracker_follow_dialog_bounds()

        self._clear_tracker_graph_data()
        self._refresh_tracker_follow_graphs()
        self._refresh_tracker_follow_debug_panel()
        self._sync_tracker_follow_dialog_bounds()
        self._tracker_follow_dialog.show()
        self._tracker_follow_dialog.raise_()
        self._tracker_follow_dialog.activateWindow()

    def _tracker_follow_primary_reason(self, sample: TrackingInputSample, result) -> str:
        state = str(getattr(result, "mode", "") or "").upper().strip() or "WAITING"
        reason = str(getattr(result, "reason", "") or self._tracker_follow_idle_reason).strip() or "Waiting for tracking data."
        tracker_state = str(getattr(sample, "tracker_state", "") or "").strip()
        if tracker_state:
            return f"{state}: {reason} [{tracker_state}]"
        return f"{state}: {reason}"

    def _refresh_tracker_follow_debug_panel(self) -> None:
        if self._tracker_follow_dialog is None:
            return
        sample = self._last_tracking_sample
        result = self._last_tracking_result
        for axis in ("PAN", "TILT"):
            fields = self._tracker_follow_axis_fields.get(axis, {})
            history = self._tracker_follow_history.get(axis, deque())
            if fields:
                if sample is None or result is None or not history:
                    self._update_tracker_follow_idle_grid(axis, fields)
                else:
                    self._update_tracker_follow_axis_grid(axis, sample, result, fields)
            latest = history[-1] if history else {}
            summary = self._tracker_demand_summary_fields.get(axis, {})
            max_vel = max((abs(float(item.get("commanded_velocity_deg_s", 0.0))) for item in history), default=0.0)
            max_accel = max((abs(float(item.get("commanded_accel_deg_s2", 0.0))) for item in history), default=0.0)
            if summary:
                summary["current_velocity"].setText(_fmt_float_value(_as_float(latest.get("commanded_velocity_deg_s")), " deg/s"))
                summary["current_accel"].setText(_fmt_float_value(_as_float(latest.get("commanded_accel_deg_s2")), " deg/s^2"))
                summary["max_velocity"].setText(_fmt_float_value(max_vel, " deg/s") if history else "-")
                summary["max_accel"].setText(_fmt_float_value(max_accel, " deg/s^2") if history else "-")
        self._refresh_tracker_gain_recommendation_panel()

    def _refresh_tracker_follow_graphs(self) -> None:
        for axis, graph in self._tracker_axis_graphs.items():
            graph.set_samples(list(self._tracker_follow_history.get(axis, ())))
        for axis, graph in self._tracker_s_curve_graphs.items():
            graph.set_samples(list(self._tracker_follow_history.get(axis, ())))

    def _update_tracker_follow_idle_grid(self, axis: str, fields: dict[str, Any]) -> None:
        for key in fields:
            fields[key].setText("-")
        reason_label = fields.get("primary_reason")
        if isinstance(reason_label, QLabel):
            reason_label.setText(self._tracker_follow_idle_reason)

    def _update_tracker_follow_axis_grid(self, axis: str, sample: TrackingInputSample, result, fields: dict[str, Any]) -> None:
        history = self._tracker_follow_history.get(str(axis or "").upper().strip(), deque())
        latest = history[-1] if history else {}
        fields["target_angle_deg"].setText(_fmt_float_value(_as_float(latest.get("target_angle_deg")), " deg"))
        fields["commanded_angle_deg"].setText(_fmt_float_value(_as_float(latest.get("commanded_angle_deg")), " deg"))
        fields["feedback_angle_deg"].setText(_fmt_float_value(_as_float(latest.get("feedback_angle_deg")), " deg"))
        fields["slip_error_deg"].setText(_fmt_float_value(_as_float(latest.get("slip_error_deg")), " deg"))
        fields["target_age_ms"].setText(self._fmt_latency_ms(latest.get("target_age_ms")))
        fields["feedback_age_ms"].setText(self._fmt_latency_ms(latest.get("feedback_age_ms")))
        fields["effective_delay_ms"].setText(self._fmt_latency_ms(latest.get("effective_delay_ms")))
        fields["camera_error_deg"].setText(_fmt_float_value(_as_float(latest.get("camera_error_deg")), " deg"))
        fields["predicted_error_deg"].setText(_fmt_float_value(_as_float(latest.get("predicted_error_deg")), " deg"))
        fields["commanded_velocity_deg_s"].setText(_fmt_float_value(_as_float(latest.get("commanded_velocity_deg_s")), " deg/s"))
        fields["commanded_accel_deg_s2"].setText(_fmt_float_value(_as_float(latest.get("commanded_accel_deg_s2")), " deg/s^2"))
        fields["primary_reason"].setText(self._tracker_follow_primary_reason(sample, result))

    def _refresh_tracker_gain_recommendation_panel(self) -> None:
        fields = self._tracker_gain_reco_fields
        if not fields:
            return
        history = list(self._tracker_gain_reco_history)
        window_count = len(history)
        healthy = [item for item in history if bool(item.get("healthy"))]
        fields["healthy_window"].setText(f"{len(healthy)} / {window_count}")
        fields["current_gains"].setText(
            f"Kp {float(self.cfg.vector_control.vector_kp):.2f}   "
            f"Kd {float(self.cfg.vector_control.vector_kd_opening):.2f}   "
            f"FF {float(self.cfg.vector_control.vector_ff):.2f}"
        )
        fields["quality"].setText(self._tracker_recommendation_quality_summary(history))
        if len(healthy) < 25:
            fields["status"].setText("INSUFFICIENT HEALTHY DATA")
            for key in ("kp_band", "kp_avg", "kd_band", "kd_avg", "ff_band", "ff_avg"):
                fields[key].setText("-")
            fields["notes"].setText(
                "Need at least 25 healthy live samples. Recommendations are suppressed while tracker age, "
                "FPS, or effective delay remain outside the usable window."
            )
            return

        ff_candidates = self._recommendation_candidates_ff(healthy)
        ff_stats = self._summarize_recommendation_candidates(ff_candidates)
        ff_base = float(ff_stats["avg"]) if ff_stats["avg"] is not None else float(self.cfg.vector_control.vector_ff)

        kp_candidates = self._recommendation_candidates_kp(healthy, ff_base=ff_base)
        kp_stats = self._summarize_recommendation_candidates(kp_candidates)
        kp_base = float(kp_stats["avg"]) if kp_stats["avg"] is not None else float(self.cfg.vector_control.vector_kp)

        kd_candidates = self._recommendation_candidates_kd(healthy, kp_base=kp_base, ff_base=ff_base)
        kd_stats = self._summarize_recommendation_candidates(kd_candidates)

        fields["status"].setText("LIVE HEURISTIC RECOMMENDATIONS")
        fields["kp_band"].setText(self._format_recommendation_band(kp_stats))
        fields["kp_avg"].setText(self._format_recommendation_avg(kp_stats))
        fields["kd_band"].setText(self._format_recommendation_band(kd_stats))
        fields["kd_avg"].setText(self._format_recommendation_avg(kd_stats))
        fields["ff_band"].setText(self._format_recommendation_band(ff_stats))
        fields["ff_avg"].setText(self._format_recommendation_avg(ff_stats))
        fields["notes"].setText(
            "FF uses low-error steady-motion samples. Kp uses FF-subtracted low-opening-rate chase samples. "
            "Kd uses positive opening-rate samples after subtracting the FF and Kp baseline terms."
        )

    def _tracker_recommendation_quality_summary(self, history: list[dict[str, Any]]) -> str:
        if not history:
            return "No samples"
        age_values = [float(value) for value in (item.get("tracker_age_ms") for item in history) if _as_float(value) is not None]
        fps_values = [float(value) for value in (item.get("tracker_fps") for item in history) if _as_float(value) is not None]
        delay_values = [float(value) for value in (item.get("effective_delay_ms") for item in history) if _as_float(value) is not None]
        age_text = self._format_stat_triplet(age_values, "ms")
        fps_text = self._format_stat_triplet(fps_values, "")
        delay_text = self._format_stat_triplet(delay_values, "ms")
        return f"Age {age_text} | FPS {fps_text} | Effective delay {delay_text}"

    def _recommendation_candidates_ff(self, history: list[dict[str, Any]]) -> list[float]:
        values: list[float] = []
        for item in history:
            vec_rate = max(0.0, float(item.get("vector_rate_deg_s") or 0.0))
            target_rate = max(0.0, float(item.get("target_vec_rate_deg_s") or 0.0))
            vector_error = abs(float(item.get("vector_error_deg") or 0.0))
            opening_rate = max(0.0, float(item.get("opening_rate_deg_s") or 0.0))
            if target_rate < 0.20 or vec_rate < 0.10:
                continue
            if vector_error > 0.75:
                continue
            if opening_rate > max(0.20, target_rate * 0.35):
                continue
            values.append(max(0.0, min(5.0, vec_rate / max(target_rate, 1e-6))))
        return values

    def _recommendation_candidates_kp(self, history: list[dict[str, Any]], *, ff_base: float) -> list[float]:
        values: list[float] = []
        for item in history:
            vector_error = abs(float(item.get("vector_error_deg") or 0.0))
            target_rate = max(0.0, float(item.get("target_vec_rate_deg_s") or 0.0))
            vec_rate = max(0.0, float(item.get("vector_rate_deg_s") or 0.0))
            opening_rate = max(0.0, float(item.get("opening_rate_deg_s") or 0.0))
            if vector_error < 0.08:
                continue
            if target_rate < 0.25 or vec_rate < 0.10:
                continue
            # Kp should be inferred from samples where FF accounts for most of the
            # steady-motion demand and the remaining opening contribution is modest
            # relative to the active tracking rate. This keeps 3 deg/s runs eligible
            # instead of excluding everything above near-settle motion.
            if opening_rate > max(0.12, target_rate * 0.08):
                continue
            if vector_error > max(2.0, target_rate * 0.9):
                continue
            residual = vec_rate - (float(ff_base) * target_rate)
            if residual <= max(0.02, target_rate * 0.015):
                continue
            values.append(max(0.0, min(50.0, residual / max(vector_error, 1e-6))))
        return values

    def _recommendation_candidates_kd(self, history: list[dict[str, Any]], *, kp_base: float, ff_base: float) -> list[float]:
        values: list[float] = []
        for item in history:
            vector_error = abs(float(item.get("vector_error_deg") or 0.0))
            target_rate = max(0.0, float(item.get("target_vec_rate_deg_s") or 0.0))
            vec_rate = max(0.0, float(item.get("vector_rate_deg_s") or 0.0))
            opening_rate = max(0.0, float(item.get("opening_rate_deg_s") or 0.0))
            if opening_rate < 0.12:
                continue
            residual = vec_rate - (float(ff_base) * target_rate) - (float(kp_base) * vector_error)
            if residual <= 0.02:
                continue
            values.append(max(0.0, min(50.0, residual / max(opening_rate, 1e-6))))
        return values

    @staticmethod
    def _summarize_recommendation_candidates(values: list[float]) -> dict[str, float | int | None]:
        if not values:
            return {"count": 0, "p10": None, "p50": None, "p90": None, "avg": None}
        sorted_values = sorted(float(value) for value in values)
        p10 = MainWindow._percentile(sorted_values, 10.0)
        p50 = MainWindow._percentile(sorted_values, 50.0)
        p90 = MainWindow._percentile(sorted_values, 90.0)
        trimmed = [value for value in sorted_values if value >= p10 and value <= p90]
        avg = (sum(trimmed) / float(len(trimmed))) if trimmed else None
        return {"count": len(sorted_values), "p10": p10, "p50": p50, "p90": p90, "avg": avg}

    @staticmethod
    def _percentile(sorted_values: list[float], pct: float) -> float:
        if not sorted_values:
            raise ValueError("percentile requires non-empty values")
        if len(sorted_values) == 1:
            return float(sorted_values[0])
        rank = max(0.0, min(1.0, float(pct) / 100.0)) * float(len(sorted_values) - 1)
        lower = int(math.floor(rank))
        upper = int(math.ceil(rank))
        if lower == upper:
            return float(sorted_values[lower])
        frac = rank - float(lower)
        return float(sorted_values[lower]) + ((float(sorted_values[upper]) - float(sorted_values[lower])) * frac)

    @staticmethod
    def _format_recommendation_band(stats: dict[str, float | int | None]) -> str:
        if stats.get("p10") is None:
            return "-"
        return (
            f"{float(stats['p10']):.2f} / "
            f"{float(stats['p50']):.2f} / "
            f"{float(stats['p90']):.2f} "
            f"(n={int(stats.get('count') or 0)})"
        )

    @staticmethod
    def _format_recommendation_avg(stats: dict[str, float | int | None]) -> str:
        if stats.get("avg") is None:
            return "-"
        return f"{float(stats['avg']):.2f}"

    @staticmethod
    def _format_stat_triplet(values: list[float], suffix: str) -> str:
        if not values:
            return "-"
        sorted_values = sorted(float(value) for value in values)
        p10 = MainWindow._percentile(sorted_values, 10.0)
        p50 = MainWindow._percentile(sorted_values, 50.0)
        p90 = MainWindow._percentile(sorted_values, 90.0)
        tail = f" {suffix}".rstrip()
        return f"{p10:.0f}/{p50:.0f}/{p90:.0f}{tail}"

    def _update_clock_label(self) -> None:
        now = datetime.now()
        self._clock_label.setText(now.strftime("%d %B %Y\n%H:%M:%S.%f")[:-3])

    def _reset_joystick_runtime_state(self) -> None:
        self._js_target_deg = {"PAN": None, "TILT": None}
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
        td_manager = getattr(self, "_td_manager", None)
        if td_manager is not None:
            td_manager.on_panel_inputs(snap.inputs_by_id)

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
                    self._set_axis_command_reference(axis_name, float(target), MOTION_SOURCE_NORMAL)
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
                self._set_axis_command_reference(axis_name, float(target), MOTION_SOURCE_NORMAL)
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

    def _set_axis_command_reference(self, axis: str, target_deg: Optional[float], source: Optional[str]) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        if target_deg is None:
            axis_state.commanded_deg = None
            axis_state.commanded_set_ms = None
        else:
            axis_state.commanded_deg = float(target_deg)
            axis_state.commanded_set_ms = int(time.time() * 1000)
        source_name = None if source is None else str(source).upper().strip()
        self._axis_command_source[axis_name] = source_name or None

    def _command_base_deg(self, axis: str, axis_state, source: str) -> Optional[float]:
        axis_name = str(axis or "").upper().strip()
        source_name = str(source or "").upper().strip()
        current_source = str(self._axis_command_source.get(axis_name) or "").upper().strip()
        if current_source == source_name and axis_state.commanded_deg is not None:
            return float(axis_state.commanded_deg)
        if axis_state.actual_deg is not None:
            return float(axis_state.actual_deg)
        if axis_state.commanded_deg is not None:
            return float(axis_state.commanded_deg)
        return None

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
        motion_ok, motion_detail, motion_drop = self._validate_downstream_motion_payload(payload)
        if not motion_ok:
            self._set_command_status(motion_detail, good=False, tooltip=motion_detail)
            if motion_drop:
                self._set_panel_status(motion_detail, good=False, tooltip=motion_detail)
            return False
        panel_ready, panel_desc = self._panel_command_ready()
        if not panel_ready:
            detail = f"{blocked_reason} [{panel_desc}]"
            self._set_panel_status(detail, good=False, tooltip=detail)
            return False
        self.transport.send_command(payload)
        self._note_panel_motion_command(payload)
        return True

    def _validate_downstream_motion_payload(self, payload: dict) -> tuple[bool, str, bool]:
        if not isinstance(payload, dict):
            return True, "", False
        name = str(payload.get("name") or "").strip()
        if name not in ("MoveToPositionDeg", "JogFwd", "JogRev", "Move", "SetMotionParams", "SetAngleParams", "Jog"):
            return True, "", False
        body = payload.get("body")
        if not isinstance(body, dict):
            return True, "", False

        def _check_motion_fields(axis_label: str, motion_body: dict[str, Any]) -> tuple[bool, str, bool]:
            velocity = _as_float(motion_body.get("velocity"))
            accel = _as_float(motion_body.get("accel"))
            decel = _as_float(motion_body.get("decel"))
            source = str(motion_body.get("motion_source") or name).strip().upper()
            prefix = f"{axis_label} {source}".strip()
            if velocity is not None and velocity <= 0.0:
                return False, f"{prefix} command dropped: downstream velocity must be > 0.", True
            if accel is not None and accel <= 0.0:
                return False, f"{prefix} command blocked: downstream accel must be > 0.", False
            if decel is not None and decel <= 0.0:
                return False, f"{prefix} command blocked: downstream decel must be > 0.", False
            return True, "", False

        shared_ok, shared_detail, shared_drop = _check_motion_fields(str(body.get("axis") or "").upper().strip(), body)
        if not shared_ok:
            return shared_ok, shared_detail, shared_drop
        for axis_key in ("pan", "tilt"):
            axis_body = body.get(axis_key)
            if not isinstance(axis_body, dict):
                continue
            axis_ok, axis_detail, axis_drop = _check_motion_fields(axis_key.upper(), axis_body)
            if not axis_ok:
                return axis_ok, axis_detail, axis_drop
        return True, "", False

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
        self._capture_manual_motion_history()
        self._flush_pending_track_debug_feedback()
        self._refresh_lock_feedback()
        self._panel_pan.update_from(self.model.pan)
        self._panel_tilt.update_from(self.model.tilt)
        tracker_live = not bool(self.model.tracker.stale)
        tracker_slew_active = self._effective_slew_source() == "TRACKER"
        pan_track_cmd_deg = self._tracker_feedback_command_deg.get("PAN") if tracker_slew_active else None
        tilt_track_cmd_deg = self._tracker_feedback_command_deg.get("TILT") if tracker_slew_active else None
        pan_tracker_deg = self._tracker_camera_error_deg("PAN") if tracker_live else None
        tilt_tracker_deg = self._tracker_camera_error_deg("TILT") if tracker_live else None
        # The upstream tracker already provides relative camera LOS error in degrees.
        # The CTL panel TRK box should show that raw angular error directly, not a
        # reconstructed inertial LOS angle from mount feedback + tracker error.
        self._panel_pan.set_tracker_target_deg(pan_tracker_deg)
        self._panel_tilt.set_tracker_target_deg(tilt_tracker_deg)
        self._panel_pan.set_preview_target_deg(pan_track_cmd_deg)
        self._panel_tilt.set_preview_target_deg(tilt_track_cmd_deg)
        self._bite_panel.update_from(self.model.pan, self.model.tilt)
        self._drive_health_dialog.update_from(self.model.pan, self.model.tilt)

        self._refresh_net_status()
        self._refresh_bite_badges()
        self._refresh_safety()
        self._refresh_system_pages()
        self._refresh_tracker_status_bar()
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
            command_ms = self._tracker_feedback_command_ms.get(axis_name)
            if command_ms is not None and int(feedback_ms) >= int(command_ms):
                feedback_latency_ms = max(0.0, float(int(feedback_ms) - int(command_ms)))
                self._tracker_feedback_latency_samples_ms[axis_name].append(feedback_latency_ms)
                self._tracker_latency_metrics[axis_name]["feedback_latency_ms"] = int(
                    round(self._median_or_default(self._tracker_feedback_latency_samples_ms[axis_name], feedback_latency_ms))
                )
                self._tracker_latency_metrics[axis_name]["feedback_state"] = "LIVE"
            stream_lag_sec = self._tracker_stream_lag_sec(axis_name)
            if stream_lag_sec is not None:
                stream_lag_ms = float(stream_lag_sec) * 1000.0
                self._tracker_stream_lag_samples_ms[axis_name].append(stream_lag_ms)
                self._tracker_latency_metrics[axis_name]["stream_lag_ms"] = int(
                    round(self._median_or_default(self._tracker_stream_lag_samples_ms[axis_name], stream_lag_ms))
                )
            self._drive_profile.record_feedback(
                axis=axis_name,
                feedback_ms=int(feedback_ms),
                angle_deg=axis_state.angle_feedback_deg if axis_state.angle_feedback_deg is not None else axis_state.actual_deg,
            )
            self._maybe_log_drive_profile_report(int(feedback_ms))
        self._refresh_lock_feedback(axis_name)
        if axis_name == "PAN":
            self._panel_pan.update_live_feedback(self.model.pan)
        elif axis_name == "TILT":
            self._panel_tilt.update_live_feedback(self.model.tilt)
        self._maybe_run_tracker_feedback_microstep()

    def _maybe_log_drive_profile_report(self, now_ms: int) -> None:
        for line in self._drive_profile.maybe_build_report(int(now_ms)) or ():
            log.info(line)
            try:
                self.event_log.info(line)
            except Exception:
                pass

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
        cam.get("low_light_ret", QLabel()).setText(_fmt_pair(camera.low_light_ret_x, camera.low_light_ret_y))
        cam.get("thermal_ret", QLabel()).setText(_fmt_pair(camera.thermal_ret_x, camera.thermal_ret_y))
        cam.get("lrf_range", QLabel()).setText(_fmt_float_value(camera.lrf_range, " m"))
        cam.get("seq", QLabel()).setText(_fmt_int(camera.seq))
        cam.get("camera_id", QLabel()).setText(_fmt_int(camera.camera_id))
        cam.get("payload_type", QLabel()).setText(_fmt_text(camera.payload_type))
        cam.get("camera_mode", QLabel()).setText(_fmt_int(getattr(camera, "mode", None)))
        cam.get("camera_tracker_mode", QLabel()).setText(_fmt_int(camera.tracker_mode))
        cam.get("owl_time", QLabel()).setText(_fmt_timestamp_us(camera.owl_timestamp_us))
        cam.get("camera_time", QLabel()).setText(_fmt_timestamp_us(camera.camera_timestamp_us))
        cam.get("camera_latency", QLabel()).setText(_fmt_latency_us(camera.camera_latency_us))
        cam.get("tracker_ret", QLabel()).setText(_fmt_pair(camera.tracker_ret_x, camera.tracker_ret_y))
        cam.get("tracker_bb", QLabel()).setText(_fmt_pair(camera.tracker_bb_w, camera.tracker_bb_h))
        cam.get("camera_link", QLabel()).setText("LIVE" if camera_live else "STALE")
        cam.get("sys_temp", QLabel()).setText(_fmt_sys_temp(camera.sys_temp))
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
            base = self._command_base_deg(cmd.axis, axis_state, MOTION_SOURCE_STEP)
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
            self._s_curve_motion_body[cmd.axis] = dict(req.body)
            self._set_axis_command_reference(cmd.axis, float(target), MOTION_SOURCE_STEP)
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
        if cmd.kind in ("HOME", "MOVE", "JOG_PLUS", "JOG_MINUS"):
            self._s_curve_motion_body[cmd.axis] = dict(req.body)
        if cmd.kind == "HOME":
            self._set_axis_command_reference(cmd.axis, 0.0, MOTION_SOURCE_NORMAL)
        if cmd.kind == "MOVE" and cmd.target_deg is not None:
            self._set_axis_command_reference(cmd.axis, float(cmd.target_deg), MOTION_SOURCE_NORMAL)
        if cmd.kind in ("JOG_PLUS", "JOG_MINUS"):
            self._axis_command_source[cmd.axis] = MOTION_SOURCE_JOG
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
            self._s_curve_motion_body[axis_name] = dict(plan["body"])
            source = str(plan["body"].get("motion_source") or MOTION_SOURCE_NORMAL).upper().strip()
            self._set_axis_command_reference(axis_name, float(plan["target_ui_deg"]), source)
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

    def _lcu_remote_utc_to_local_ms(self, remote_utc_us: object) -> int | None:
        try:
            if remote_utc_us is None:
                return None
            skew_us = getattr(self.model, "lcu_clock_skew_est_us", None)
            if skew_us is None:
                return None
            return int((int(remote_utc_us) + int(skew_us)) // 1000)
        except Exception:
            return None

    def _tracker_latency_breakdown(
        self,
        *,
        sample: TrackingInputSample | None,
        mount: MountAxisFeedback | None,
        now_sec: float,
    ) -> tuple[float | None, float | None, float | None]:
        upstream_sec = None
        own_sec = None
        downstream_sec = None
        if sample is not None:
            try:
                if getattr(sample, "sample_age_sec", None) is not None:
                    upstream_sec = max(0.0, float(sample.sample_age_sec))
            except Exception:
                upstream_sec = None
            try:
                own_sec = max(
                    0.0,
                    float(getattr(sample, "wcs_processing_latency_sec", 0.0) or 0.0)
                    + float(getattr(sample, "wcs_tx_queue_latency_sec", 0.0) or 0.0),
                )
            except Exception:
                own_sec = None
            try:
                if getattr(sample, "downstream_latency_sec", None) is not None:
                    downstream_sec = max(0.0, float(sample.downstream_latency_sec))
            except Exception:
                downstream_sec = None
        if downstream_sec is None and mount is not None:
            try:
                downstream_sec = max(0.0, float(now_sec) - float(mount.timestamp_sec))
            except Exception:
                downstream_sec = None
        return upstream_sec, own_sec, downstream_sec

    @staticmethod
    def _median_or_default(values: deque[float], default_value: float) -> float:
        if not values:
            return float(default_value)
        samples = sorted(float(value) for value in values)
        return float(samples[len(samples) // 2])

    def _tracker_tx_queue_latency_sec(self) -> float | None:
        try:
            stats = self.transport.command_tx_stats()
        except Exception:
            return None
        queue_ms = getattr(stats, "track_queue_delay_med_ms", None)
        if queue_ms is None:
            queue_ms = getattr(stats, "track_queue_delay_ms", None)
        try:
            if queue_ms is None:
                return None
            return max(0.0, float(queue_ms) / 1000.0)
        except Exception:
            return None

    def _tracker_stream_lag_sec(self, axis: str) -> float | None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return None
        axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
        commanded_deg = getattr(axis_state, "commanded_deg", None)
        actual_deg = getattr(axis_state, "actual_deg", None)
        if actual_deg is None:
            actual_deg = getattr(axis_state, "angle_feedback_deg", None)
        if commanded_deg is None or actual_deg is None:
            return None
        slip_deg = float(commanded_deg) - float(actual_deg)
        if axis_name == "PAN":
            slip_deg = wrap_m180_180(slip_deg)
        slip_deg = abs(float(slip_deg))
        if slip_deg < max(0.03, float(self.cfg.quantization.min_effective_angle_deg)):
            return None
        measured_rate = abs(float(getattr(axis_state, "feedback_velocity_deg_s", 0.0) or 0.0))
        command_body = self._tracker_last_motion_body.get(axis_name) or {}
        commanded_rate = abs(float(_as_float(command_body.get("velocity")) or 0.0))
        denom_rate = measured_rate
        if denom_rate < 0.25:
            denom_rate = max(0.25, min(commanded_rate, 3.0))
        if denom_rate <= 1e-6:
            return None
        return min(0.75, max(0.0, float(slip_deg) / float(denom_rate)))

    def _tracker_dynamic_downstream_latency_sec(self) -> float | None:
        base_candidates_sec: list[float] = []
        feedback_candidates_sec: list[float] = []
        queue_sec = self._tracker_tx_queue_latency_sec()
        if queue_sec is not None:
            base_candidates_sec.append(float(queue_sec))
        cfg_feedback_sec = max(0.0, float(getattr(self.cfg.vector_control, "feedback_latency_ms", 0.0)) / 1000.0)
        if cfg_feedback_sec > 0.0:
            base_candidates_sec.append(cfg_feedback_sec)
        for axis_name in ("PAN", "TILT"):
            axis_metrics = self._tracker_latency_metrics.get(axis_name, {})
            feedback_latency_ms = axis_metrics.get("feedback_latency_ms")
            if feedback_latency_ms is not None:
                try:
                    feedback_candidates_sec.append(max(0.0, float(feedback_latency_ms) / 1000.0))
                except Exception:
                    pass
            # NOTE: stream_lag_ms / _tracker_stream_lag_sec (commanded_deg -
            # actual_deg, i.e. drive execution slip) used to feed a third
            # candidate list here. commanded_deg is set by our own dispatch
            # (_set_axis_command_reference), so that slip *is* the vector
            # controller's own tracking error restated as a time -- feeding
            # it back in as more lead-compensation is circular: any tracking
            # shortfall from any cause (gain tuning, jerk shaping, whatever)
            # gets reinterpreted as "latency" and compensated with more lead,
            # which doesn't fix the actual cause and just adds noise/bias to
            # the lead term. feedback_latency_ms (command TX -> next RX) is
            # not self-referential on position error the same way, so it's
            # kept.
        all_candidates = base_candidates_sec + feedback_candidates_sec
        if not all_candidates:
            return None

        def _median(values: list[float]) -> float | None:
            filtered = sorted(float(value) for value in values if float(value) >= 0.0)
            if not filtered:
                return None
            return float(filtered[len(filtered) // 2])

        base_sec = _median(base_candidates_sec)
        feedback_sec = _median(feedback_candidates_sec)

        # Treat raw command->feedback lag as a hint, not literal transport
        # delay -- it still bundles some genuine round-trip timing with
        # dispatch-cadence effects, so scale it down rather than using it 1:1.
        estimate_sec = max(0.0, float(base_sec or 0.0))
        if feedback_sec is not None:
            estimate_sec = max(estimate_sec, min(0.04, float(feedback_sec) * 0.20))
        # No forced floor: a system with a genuinely small round-trip latency
        # (sub-50ms hardware, e.g.) must be able to report that, not be
        # pinned to an arbitrary 90ms minimum -- that over-leads the target
        # prediction, which is its own source of tracking error. The 0.13s
        # ceiling remains as a sanity cap against a runaway estimate.
        return min(0.13, estimate_sec)

    @staticmethod
    def _format_debug_latency(value_sec: float | None) -> str:
        try:
            if value_sec is None:
                return "-"
            return f"{(float(value_sec) * 1000.0):.1f} ms"
        except Exception:
            return "-"

    @staticmethod
    def _fmt_latency_ms(value_ms: object) -> str:
        try:
            if value_ms is None:
                return "-"
            return f"{int(round(float(value_ms)))} ms"
        except Exception:
            return "-"

    def _update_tracker_latency_metrics(
        self,
        *,
        now_ms: int | None = None,
        sample: TrackingInputSample | None = None,
    ) -> dict[str, int | None]:
        current_ms = int(now_ms if now_ms is not None else time.time() * 1000)
        tracker = self.model.tracker
        active_sample = sample if sample is not None else self._last_tracking_sample

        sample_age_ms: int | None = None
        if active_sample is not None and getattr(active_sample, "sample_age_sec", None) is not None:
            try:
                sample_age_ms = max(0, int(round(float(active_sample.sample_age_sec) * 1000.0)))
            except Exception:
                sample_age_ms = None
        if sample_age_ms is None and active_sample is not None and getattr(active_sample, "timestamp_sec", None) is not None:
            sample_age_ms = max(0, int(current_ms - int(float(active_sample.timestamp_sec) * 1000.0)))

        tracker_reported_age_ms = getattr(tracker, "tracker_age_ms", None)
        if tracker_reported_age_ms is not None:
            try:
                tracker_reported_age_ms = max(0, int(tracker_reported_age_ms))
            except Exception:
                tracker_reported_age_ms = None

        tracker_transport_age_ms: int | None = None
        tracker_last_rx_ms = getattr(tracker, "last_rx_time_ms", None)
        if tracker_last_rx_ms is not None:
            try:
                tracker_transport_age_ms = max(0, int(current_ms) - int(tracker_last_rx_ms))
            except Exception:
                tracker_transport_age_ms = None

        self._tracker_latency_metrics["sample_age_ms"] = sample_age_ms
        self._tracker_latency_metrics["tracker_reported_age_ms"] = tracker_reported_age_ms
        self._tracker_latency_metrics["tracker_transport_age_ms"] = tracker_transport_age_ms
        return {
            "sample_age_ms": sample_age_ms,
            "tracker_reported_age_ms": tracker_reported_age_ms,
            "tracker_transport_age_ms": tracker_transport_age_ms,
        }

    def _log_track_tx_debug(self, payload: dict) -> None:
        meta = payload.get("meta") if isinstance(payload.get("meta"), dict) else {}
        if str(meta.get("pri_kind") or "").upper().strip() != "TRACK":
            return
        body = payload.get("body") if isinstance(payload.get("body"), dict) else {}
        tx_ms = int(time.time() * 1000)
        latency = self._update_tracker_latency_metrics(now_ms=tx_ms)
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
                tx_upstream_age=self._fmt_latency_ms(
                    latency.get("tracker_reported_age_ms") if latency.get("tracker_reported_age_ms") is not None else latency.get("sample_age_ms")
                ),
                tx_transport_age=self._fmt_latency_ms(latency.get("tracker_transport_age_ms")),
                tx_motion_source=_fmt_text(tx_body.get("motion_source")),
                tx_command_id=_fmt_text(payload.get("id")),
                ack_state="WAITING",
                ack_time="-",
                ack_kind="-",
                ack_seq="-",
                ack_latency="-",
                feedback_latency="-",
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
                tx_upstream_age=self._fmt_latency_ms(
                    latency.get("tracker_reported_age_ms") if latency.get("tracker_reported_age_ms") is not None else latency.get("sample_age_ms")
                ),
                tx_transport_age=self._fmt_latency_ms(latency.get("tracker_transport_age_ms")),
                tx_motion_source=_fmt_text(axis_body.get("motion_source")),
                tx_command_id=_fmt_text(payload.get("id")),
                ack_state="WAITING",
                ack_time="-",
                ack_kind="-",
                ack_seq="-",
                ack_latency="-",
                feedback_latency="-",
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
            ack_sample_time_ms = None
            if isinstance(rx_payload, dict):
                ack_sample_time_ms = self._lcu_remote_utc_to_local_ms(rx_payload.get("local_time_utc_us"))
            ack_latency_ref_ms = ack_sample_time_ms if ack_sample_time_ms is not None else rx_ms
            ack_latency_ms = max(0, int(ack_latency_ref_ms) - int(pending.get("tx_ms", ack_latency_ref_ms)))
            self._tracker_latency_metrics[axis]["ack_latency_ms"] = int(ack_latency_ms)
            payload = pending.get("payload")
            command_id = str(payload.get("id") or "-") if isinstance(payload, dict) else "-"
            self._drive_profile.record_ack(axis=axis, command_id=command_id, ack_ms=int(ack_latency_ref_ms))
            self._maybe_log_drive_profile_report(int(ack_latency_ref_ms))
            self._set_tracker_command_debug_state(
                axis,
                tx_state="ACKED",
                ack_state="RECEIVED",
                ack_time=self._track_debug_timestamp_text(rx_ms),
                ack_kind=_fmt_text(kind),
                ack_seq=_fmt_int(seq),
                ack_latency=self._fmt_latency_ms(ack_latency_ms),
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
                # After release, drop back to fresh mount feedback before the
                # next stick movement so joystick motion resumes from where the
                # drive actually settled, not from the last retargeted setpoint.
                self._js_need_resync_from_tel[axis] = True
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
            self._set_axis_command_reference(axis, float(plan["target_ui_deg"]), MOTION_SOURCE_JOYSTICK)
            self._last_js_sent[axis] = ("POS_JOG", now_ms)
            self._js_last_sent_target_deg[axis] = float(plan["target_ui_deg"])
            self._js_motion_active[axis] = True
            self._js_last_motion_body[axis] = dict(plan["body"])
            self._s_curve_motion_body[axis] = dict(plan["body"])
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

    def _refresh_config_watch(self) -> None:
        watched_files = set(self._config_watch.files())
        watched_dirs = set(self._config_watch.directories())
        config_file = str(self._config_path)
        config_dir = str(self._config_path.parent)

        if self._config_path.is_file() and config_file not in watched_files:
            self._config_watch.addPath(config_file)
        if self._config_path.parent.is_dir() and config_dir not in watched_dirs:
            self._config_watch.addPath(config_dir)

    def _schedule_config_reload(self) -> None:
        self._refresh_config_watch()
        self._config_reload_pending = True
        self._config_reload_timer.start()

    def _on_config_watch_file_changed(self, _path: str) -> None:
        self._schedule_config_reload()

    def _on_config_watch_directory_changed(self, _path: str) -> None:
        self._schedule_config_reload()

    def _build_reload_apply_info(self, reloaded: AppConfig, *, apply_mode: str) -> dict[str, Any]:
        prev_transport = self._transport_reload_signature(self.cfg)
        prev_joystick = self._joystick_reload_signature(self.cfg)
        prev_panel_io = self._panel_io_reload_signature(self.cfg)
        prev_tracker = self._tracker_rx_reload_signature(self.cfg.tracker_telemetry, self.cfg.transport)
        prev_camera = self._tracker_rx_reload_signature(self.cfg.camera_telemetry, self.cfg.transport)
        prev_imu = self._tracker_rx_reload_signature(self.cfg.imu_telemetry, self.cfg.transport)
        prev_status = self._wcs_status_reload_signature(self.cfg)
        prev_sim = bool(self.cfg.app.simulated_telemetry)
        prev_ui = (int(self.cfg.ui.font_point_size), str(self.cfg.ui.theme))
        prev_drive = (
            float(self.cfg.drive_pan.min_deg),
            float(self.cfg.drive_pan.max_deg),
            float(self.cfg.drive_pan.step_deg),
            float(getattr(self.cfg.drive_pan, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_pan.velocity),
            float(self.cfg.drive_pan.accel),
            float(self.cfg.drive_pan.decel),
            float(self.cfg.home_pan.velocity),
            float(self.cfg.home_pan.accel),
            float(self.cfg.drive_tilt.min_deg),
            float(self.cfg.drive_tilt.max_deg),
            float(self.cfg.drive_tilt.step_deg),
            float(getattr(self.cfg.drive_tilt, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_tilt.velocity),
            float(self.cfg.drive_tilt.accel),
            float(self.cfg.drive_tilt.decel),
            float(self.cfg.home_tilt.velocity),
            float(self.cfg.home_tilt.accel),
        )
        prev_telemetry_paths = (
            str(self.cfg.telemetry.pan_axis_state_path),
            str(self.cfg.telemetry.pan_fault_status_path),
            str(self.cfg.telemetry.tilt_axis_state_path),
            str(self.cfg.telemetry.tilt_fault_status_path),
            str(self.cfg.telemetry.pan_actual_deg_path),
            str(self.cfg.telemetry.tilt_actual_deg_path),
            bool(self.cfg.telemetry.allow_target_pos_as_actual_feedback),
        )
        prev_dio = (
            int(self.cfg.dio.pan_limit_min_di),
            int(self.cfg.dio.pan_limit_max_di),
            int(self.cfg.dio.tilt_limit_min_di),
            int(self.cfg.dio.tilt_limit_max_di),
        )
        prev_safety = tuple(str(v) for v in self.cfg.safety.critical_fault_fields)
        prev_tracker_settings = self._settings._tracking_tuning_signature(self.cfg)

        self.cfg.__dict__.update(deepcopy(reloaded.__dict__))

        ui_changed = prev_ui != (int(self.cfg.ui.font_point_size), str(self.cfg.ui.theme))
        drive_changed = prev_drive != (
            float(self.cfg.drive_pan.min_deg),
            float(self.cfg.drive_pan.max_deg),
            float(self.cfg.drive_pan.step_deg),
            float(getattr(self.cfg.drive_pan, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_pan.velocity),
            float(self.cfg.drive_pan.accel),
            float(self.cfg.drive_pan.decel),
            float(self.cfg.home_pan.velocity),
            float(self.cfg.home_pan.accel),
            float(self.cfg.drive_tilt.min_deg),
            float(self.cfg.drive_tilt.max_deg),
            float(self.cfg.drive_tilt.step_deg),
            float(getattr(self.cfg.drive_tilt, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_tilt.velocity),
            float(self.cfg.drive_tilt.accel),
            float(self.cfg.drive_tilt.decel),
            float(self.cfg.home_tilt.velocity),
            float(self.cfg.home_tilt.accel),
        )
        telemetry_path_restart_required = prev_telemetry_paths != (
            str(self.cfg.telemetry.pan_axis_state_path),
            str(self.cfg.telemetry.pan_fault_status_path),
            str(self.cfg.telemetry.tilt_axis_state_path),
            str(self.cfg.telemetry.tilt_fault_status_path),
            str(self.cfg.telemetry.pan_actual_deg_path),
            str(self.cfg.telemetry.tilt_actual_deg_path),
            bool(self.cfg.telemetry.allow_target_pos_as_actual_feedback),
        )
        dio_changed = prev_dio != (
            int(self.cfg.dio.pan_limit_min_di),
            int(self.cfg.dio.pan_limit_max_di),
            int(self.cfg.dio.tilt_limit_min_di),
            int(self.cfg.dio.tilt_limit_max_di),
        )
        safety_changed = prev_safety != tuple(str(v) for v in self.cfg.safety.critical_fault_fields)
        tracker_changed = prev_tracker_settings != self._settings._tracking_tuning_signature(self.cfg)

        live_applied_sections: list[str] = []
        subsystem_restarts: list[str] = []
        if ui_changed:
            live_applied_sections.append("UI theme and font")
        if drive_changed:
            live_applied_sections.append("Drive limits and motion")
        if dio_changed:
            live_applied_sections.append("Digital I/O limit mapping")
        if safety_changed:
            live_applied_sections.append("Safety fault gating")
        if telemetry_path_restart_required:
            live_applied_sections.append("Telemetry field paths")
        if tracker_changed:
            live_applied_sections.append("Tracker telemetry settings")

        transport_restart_required = prev_transport != self._transport_reload_signature(self.cfg)
        tracker_transport_restart_required = prev_tracker != self._tracker_rx_reload_signature(
            self.cfg.tracker_telemetry, self.cfg.transport
        )
        camera_transport_restart_required = prev_camera != self._tracker_rx_reload_signature(
            self.cfg.camera_telemetry, self.cfg.transport
        )
        imu_transport_restart_required = prev_imu != self._tracker_rx_reload_signature(
            self.cfg.imu_telemetry, self.cfg.transport
        )
        panel_io_restart_required = prev_panel_io != self._panel_io_reload_signature(self.cfg)
        wcs_status_restart_required = prev_status != self._wcs_status_reload_signature(self.cfg)
        joystick_restart_required = prev_joystick != self._joystick_reload_signature(self.cfg)
        sim_changed = prev_sim != bool(self.cfg.app.simulated_telemetry)

        if sim_changed:
            subsystem_restarts.append("Telemetry source")
        if transport_restart_required:
            subsystem_restarts.append("Main telemetry receiver")
        if tracker_transport_restart_required:
            subsystem_restarts.append("Tracker telemetry receiver")
        if camera_transport_restart_required:
            subsystem_restarts.append("Camera telemetry receiver")
        if imu_transport_restart_required:
            subsystem_restarts.append("IMU telemetry receiver")
        if panel_io_restart_required:
            subsystem_restarts.append("Panel I/O receiver")
        if wcs_status_restart_required:
            subsystem_restarts.append("WCS status multicast publisher")
        if joystick_restart_required:
            subsystem_restarts.append("Joystick controller")

        return {
            "config_file_reload": True,
            "transport_restart_required": bool(transport_restart_required),
            "telemetry_path_restart_required": bool(telemetry_path_restart_required),
            "tracker_transport_restart_required": bool(tracker_transport_restart_required),
            "camera_transport_restart_required": bool(camera_transport_restart_required),
            "imu_transport_restart_required": bool(imu_transport_restart_required),
            "panel_io_restart_required": bool(panel_io_restart_required),
            "wcs_status_restart_required": bool(wcs_status_restart_required),
            "ui_changed": bool(ui_changed),
            "joystick_restart_required": bool(joystick_restart_required),
            "drive_changed": bool(drive_changed),
            "dio_changed": bool(dio_changed),
            "safety_changed": bool(safety_changed),
            "tracker_changed": bool(tracker_changed),
            "sim_changed": bool(sim_changed),
            "sim_enabled": bool(self.cfg.app.simulated_telemetry),
            "apply_mode": apply_mode,
            "live_applied_sections": list(live_applied_sections),
            "subsystem_restarts": list(subsystem_restarts),
            "app_restart_required": False,
            "app_restart_reasons": [],
            "config_saved": True,
        }

    def _create_settings_dialog(self) -> SettingsDialog:
        dialog = SettingsDialog(self.cfg, self.structs, self.joystick, self)
        dialog.settings_applied.connect(self._on_settings_applied)
        dialog.load_config_requested.connect(self._load_config_from_file)
        dialog.save_config_as_requested.connect(self._save_config_as_file)
        dialog.set_td_reserved_panel_ids(_td_reserved_panel_ids())
        # LIVE labels read the TD IMU adapter lazily (it is created after this dialog).
        dialog.set_td_live_provider(
            lambda: describe_live(self.cfg.td_reference, getattr(self, "_td_imu", None))
        )
        td_manager = getattr(self, "_td_manager", None)
        if td_manager is not None:
            dialog.set_td_status(td_manager.status())
        return dialog

    def _show_settings_dialog(self) -> None:
        self._settings.show()
        self._settings.raise_()
        self._settings.activateWindow()

    def _rebuild_settings_dialog(self, *, visible: bool = False, current_tab_index: int = 0) -> None:
        old_dialog = self._settings
        self._settings = self._create_settings_dialog()
        try:
            self._settings._tabs.setCurrentIndex(max(0, int(current_tab_index)))
        except Exception:
            pass
        if visible:
            self._show_settings_dialog()
        if old_dialog is not None:
            old_dialog.close()
            old_dialog.deleteLater()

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
        self._reload_config_from_disk()

    def _process_scheduled_config_reload(self) -> None:
        if self._config_reload_in_progress:
            self._config_reload_pending = True
            self._config_reload_timer.start()
            return
        current_mtime_ns = self._config_file_mtime_ns()
        if current_mtime_ns <= 0 or current_mtime_ns == self._config_last_mtime_ns:
            self._config_reload_pending = False
            self._refresh_config_watch()
            return
        self._reload_config_from_disk()

    def _reload_config_from_disk(self) -> None:
        if self._config_reload_in_progress:
            self._config_reload_pending = True
            return
        self._config_reload_in_progress = True
        try:
            reloaded = AppConfig.load(str(self._config_path))
            settings_visible = bool(self._settings.isVisible())
            settings_tab_index = int(getattr(self._settings._tabs, "currentIndex", lambda: 0)())
            info = self._build_reload_apply_info(reloaded, apply_mode="external")

            if self.tracker_transport is not None:
                self.tracker_transport.reload_config(self.cfg.tracker_telemetry, self.cfg.transport)
            if self.camera_transport is not None:
                self.camera_transport.reload_config(self.cfg.camera_telemetry, self.cfg.transport)
            if self.imu_transport is not None:
                self.imu_transport.reload_config(self.cfg.imu_telemetry, self.cfg.transport)
            self.panel_io.reload_config(self.cfg.panel_io)

            self._config_last_mtime_ns = self._config_file_mtime_ns()
            self._refresh_config_watch()
            self._rebuild_settings_dialog(visible=settings_visible, current_tab_index=settings_tab_index)
            self._on_settings_applied(info)
            detail = f"Reloaded configuration from {self._config_path.name}"
            self._set_command_status("CONFIG RELOADED", good=True, tooltip=detail)
            log.info("%s", detail)
        except Exception:
            log.exception("Config hot reload failed: %s", self._config_path)
        finally:
            pending_reload = self._config_reload_pending
            self._config_reload_pending = False
            self._config_reload_in_progress = False
            if pending_reload:
                self._config_reload_timer.start()

    def _load_config_from_file(self) -> None:
        path, _selected = QFileDialog.getOpenFileName(
            self,
            "Load Configuration",
            str(self._config_path.parent),
            "INI Files (*.ini);;All Files (*)",
        )
        if not path:
            return
        try:
            imported_cfg = AppConfig.load(path)
        except Exception as exc:
            QMessageBox.warning(self, "Load Config Failed", str(exc) or f"Failed to load configuration from:\n{path}")
            return

        settings_visible = bool(self._settings.isVisible())
        settings_tab_index = int(getattr(self._settings._tabs, "currentIndex", lambda: 0)())
        prev_transport = self._transport_reload_signature(self.cfg)
        prev_joystick = self._joystick_reload_signature(self.cfg)
        prev_panel_io = self._panel_io_reload_signature(self.cfg)
        prev_tracker = self._tracker_rx_reload_signature(self.cfg.tracker_telemetry, self.cfg.transport)
        prev_camera = self._tracker_rx_reload_signature(self.cfg.camera_telemetry, self.cfg.transport)
        prev_imu = self._tracker_rx_reload_signature(self.cfg.imu_telemetry, self.cfg.transport)
        prev_status = self._wcs_status_reload_signature(self.cfg)
        prev_sim = bool(self.cfg.app.simulated_telemetry)
        prev_command_tcp = (
            bool(self.cfg.command_tcp.enabled),
            str(self.cfg.command_tcp.lcu_ip),
            int(self.cfg.command_tcp.lcu_port),
            str(self.cfg.command_tcp.bind_ip),
            int(self.cfg.command_tcp.connect_timeout_ms),
            int(self.cfg.command_tcp.reconnect_delay_ms),
        )
        prev_telemetry_paths = (
            str(self.cfg.telemetry.pan_axis_state_path),
            str(self.cfg.telemetry.pan_fault_status_path),
            str(self.cfg.telemetry.tilt_axis_state_path),
            str(self.cfg.telemetry.tilt_fault_status_path),
            str(self.cfg.telemetry.pan_actual_deg_path),
            str(self.cfg.telemetry.tilt_actual_deg_path),
            bool(self.cfg.telemetry.allow_target_pos_as_actual_feedback),
        )
        prev_dio = (
            int(self.cfg.dio.pan_limit_min_di),
            int(self.cfg.dio.pan_limit_max_di),
            int(self.cfg.dio.tilt_limit_min_di),
            int(self.cfg.dio.tilt_limit_max_di),
        )
        prev_safety = tuple(str(v) for v in self.cfg.safety.critical_fault_fields)
        prev_ui = (int(self.cfg.ui.font_point_size), str(self.cfg.ui.theme))
        prev_drive = (
            float(self.cfg.drive_pan.min_deg),
            float(self.cfg.drive_pan.max_deg),
            float(self.cfg.drive_pan.step_deg),
            float(getattr(self.cfg.drive_pan, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_pan.velocity),
            float(self.cfg.drive_pan.accel),
            float(self.cfg.drive_pan.decel),
            float(self.cfg.home_pan.velocity),
            float(self.cfg.home_pan.accel),
            float(self.cfg.drive_tilt.min_deg),
            float(self.cfg.drive_tilt.max_deg),
            float(self.cfg.drive_tilt.step_deg),
            float(getattr(self.cfg.drive_tilt, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_tilt.velocity),
            float(self.cfg.drive_tilt.accel),
            float(self.cfg.drive_tilt.decel),
            float(self.cfg.home_tilt.velocity),
            float(self.cfg.home_tilt.accel),
        )
        prev_tracker_settings = self._settings._tracking_tuning_signature(self.cfg)

        try:
            imported_cfg.save(str(self._config_path))
        except Exception as exc:
            QMessageBox.warning(
                self,
                "Load Config Failed",
                str(exc) or f"Failed to save imported configuration to:\n{self._config_path}",
            )
            return

        self.cfg.__dict__.update(deepcopy(imported_cfg.__dict__))
        if self.tracker_transport is not None:
            self.tracker_transport.reload_config(self.cfg.tracker_telemetry, self.cfg.transport)
        if self.camera_transport is not None:
            self.camera_transport.reload_config(self.cfg.camera_telemetry, self.cfg.transport)
        if self.imu_transport is not None:
            self.imu_transport.reload_config(self.cfg.imu_telemetry, self.cfg.transport)
        self.panel_io.reload_config(self.cfg.panel_io)
        self._config_last_mtime_ns = self._config_file_mtime_ns()
        self._refresh_config_watch()
        self._rebuild_settings_dialog(visible=settings_visible, current_tab_index=settings_tab_index)

        command_tcp_restart_required = prev_command_tcp != (
            bool(self.cfg.command_tcp.enabled),
            str(self.cfg.command_tcp.lcu_ip),
            int(self.cfg.command_tcp.lcu_port),
            str(self.cfg.command_tcp.bind_ip),
            int(self.cfg.command_tcp.connect_timeout_ms),
            int(self.cfg.command_tcp.reconnect_delay_ms),
        )
        telemetry_path_restart_required = prev_telemetry_paths != (
            str(self.cfg.telemetry.pan_axis_state_path),
            str(self.cfg.telemetry.pan_fault_status_path),
            str(self.cfg.telemetry.tilt_axis_state_path),
            str(self.cfg.telemetry.tilt_fault_status_path),
            str(self.cfg.telemetry.pan_actual_deg_path),
            str(self.cfg.telemetry.tilt_actual_deg_path),
            bool(self.cfg.telemetry.allow_target_pos_as_actual_feedback),
        )
        dio_changed = prev_dio != (
            int(self.cfg.dio.pan_limit_min_di),
            int(self.cfg.dio.pan_limit_max_di),
            int(self.cfg.dio.tilt_limit_min_di),
            int(self.cfg.dio.tilt_limit_max_di),
        )
        safety_changed = prev_safety != tuple(str(v) for v in self.cfg.safety.critical_fault_fields)
        ui_changed = prev_ui != (int(self.cfg.ui.font_point_size), str(self.cfg.ui.theme))
        drive_changed = prev_drive != (
            float(self.cfg.drive_pan.min_deg),
            float(self.cfg.drive_pan.max_deg),
            float(self.cfg.drive_pan.step_deg),
            float(getattr(self.cfg.drive_pan, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_pan.velocity),
            float(self.cfg.drive_pan.accel),
            float(self.cfg.drive_pan.decel),
            float(self.cfg.home_pan.velocity),
            float(self.cfg.home_pan.accel),
            float(self.cfg.drive_tilt.min_deg),
            float(self.cfg.drive_tilt.max_deg),
            float(self.cfg.drive_tilt.step_deg),
            float(getattr(self.cfg.drive_tilt, "zero_offset_deg", 0.0)),
            float(self.cfg.drive_tilt.velocity),
            float(self.cfg.drive_tilt.accel),
            float(self.cfg.drive_tilt.decel),
            float(self.cfg.home_tilt.velocity),
            float(self.cfg.home_tilt.accel),
        )
        tracker_changed = prev_tracker_settings != self._settings._tracking_tuning_signature(self.cfg)
        live_applied_sections: list[str] = []
        subsystem_restarts: list[str] = []
        if ui_changed:
            live_applied_sections.append("UI theme and font")
        if drive_changed:
            live_applied_sections.append("Drive limits and motion")
        if dio_changed:
            live_applied_sections.append("Digital I/O limit mapping")
        if safety_changed:
            live_applied_sections.append("Safety fault gating")
        if telemetry_path_restart_required:
            live_applied_sections.append("Telemetry field paths")
        if tracker_changed:
            live_applied_sections.append("Tracker telemetry settings")
        if prev_sim != bool(self.cfg.app.simulated_telemetry):
            subsystem_restarts.append("Telemetry source")
        if prev_transport != self._transport_reload_signature(self.cfg):
            subsystem_restarts.append("Main telemetry receiver")
        if command_tcp_restart_required:
            subsystem_restarts.append("Command TCP transport")
        if prev_tracker != self._tracker_rx_reload_signature(self.cfg.tracker_telemetry, self.cfg.transport):
            subsystem_restarts.append("Tracker telemetry receiver")
        if prev_camera != self._tracker_rx_reload_signature(self.cfg.camera_telemetry, self.cfg.transport):
            subsystem_restarts.append("Camera telemetry receiver")
        if prev_imu != self._tracker_rx_reload_signature(self.cfg.imu_telemetry, self.cfg.transport):
            subsystem_restarts.append("IMU telemetry receiver")
        if prev_panel_io != self._panel_io_reload_signature(self.cfg):
            subsystem_restarts.append("Panel I/O receiver")
        if prev_status != self._wcs_status_reload_signature(self.cfg):
            subsystem_restarts.append("WCS status multicast publisher")
        if prev_joystick != self._joystick_reload_signature(self.cfg):
            subsystem_restarts.append("Joystick controller")

        imported_name = Path(path).name
        self._on_settings_applied(
            {
                "config_file_reload": True,
                "transport_restart_required": prev_transport != self._transport_reload_signature(self.cfg),
                "command_tcp_restart_required": bool(command_tcp_restart_required),
                "telemetry_path_restart_required": bool(telemetry_path_restart_required),
                "tracker_transport_restart_required": prev_tracker
                != self._tracker_rx_reload_signature(self.cfg.tracker_telemetry, self.cfg.transport),
                "camera_transport_restart_required": prev_camera
                != self._tracker_rx_reload_signature(self.cfg.camera_telemetry, self.cfg.transport),
                "imu_transport_restart_required": prev_imu
                != self._tracker_rx_reload_signature(self.cfg.imu_telemetry, self.cfg.transport),
                "panel_io_restart_required": prev_panel_io != self._panel_io_reload_signature(self.cfg),
                "wcs_status_restart_required": prev_status != self._wcs_status_reload_signature(self.cfg),
                "ui_changed": bool(ui_changed),
                "joystick_restart_required": prev_joystick != self._joystick_reload_signature(self.cfg),
                "drive_changed": bool(drive_changed),
                "dio_changed": bool(dio_changed),
                "safety_changed": bool(safety_changed),
                "tracker_changed": bool(tracker_changed),
                "sim_changed": prev_sim != bool(self.cfg.app.simulated_telemetry),
                "sim_enabled": bool(self.cfg.app.simulated_telemetry),
                "apply_mode": "import",
                "live_applied_sections": list(live_applied_sections),
                "subsystem_restarts": list(subsystem_restarts),
                "app_restart_required": True,
                "app_restart_reasons": [f"Imported configuration '{imported_name}'"],
                "config_saved": True,
            }
        )

    def _save_config_as_file(self) -> None:
        default_path = self._config_path.with_name(f"{self._config_path.stem}.copy.ini")
        path, _selected = QFileDialog.getSaveFileName(
            self,
            "Save Configuration As",
            str(default_path),
            "INI Files (*.ini);;Config Files (*.cfg *.conf *.in);;All Files (*)",
        )
        if not path:
            return
        try:
            self.cfg.save(path)
        except Exception as exc:
            QMessageBox.warning(self, "Save Config Failed", str(exc) or f"Failed to save configuration to:\n{path}")
            return
        detail = f"Configuration saved to {Path(path).name}"
        self._set_command_status("CONFIG SAVED", good=True, tooltip=detail)
        try:
            self.event_log.info(detail)
        except Exception:
            pass
        QMessageBox.information(self._settings if self._settings.isVisible() else self, "Configuration Saved", detail)

    def on_control_tick(self) -> None:
        self.model.tick()
        self._maybe_resync_js_target_from_telemetry("PAN", self.model.pan)
        self._maybe_resync_js_target_from_telemetry("TILT", self.model.tilt)
        self._enforce_jog_limits()
        self._flush_pending_joystick_position()

    def _on_settings_applied(self, info: object) -> None:
        d = info if isinstance(info, dict) else {}
        if bool(d.get("config_saved")):
            self._config_last_mtime_ns = self._config_file_mtime_ns()
            self._config_reload_pending = False
            self._config_reload_timer.stop()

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
        try:
            self._tracking.update_config(self.cfg)
            self._restart_tracker_control_timer()
        except Exception:
            pass
        try:
            self._apply_command_dispatch_config(self.cfg)
        except Exception:
            pass
        if bool(d.get("config_file_reload")):
            try:
                self._tracker.reset_motion_state("TUNING UPDATED")
            except Exception:
                pass
        self._tracking.reset()
        self._drive_profile = DriveCommandProfiler(enabled=False, report_interval_sec=5.0, sample_window=300, motion_threshold_deg=0.03)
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
        # Target Designator: reconfigures only its own receiver/publisher when changed.
        td_manager = getattr(self, "_td_manager", None)
        if td_manager is not None:
            try:
                td_manager.apply_config(self.cfg)
            except Exception:
                log.exception("TD apply_config failed")

        self._log_settings_apply(d)
        if str(d.get("apply_mode") or "") in ("manual", "import"):
            self._show_settings_apply_summary(d)
        self._refresh()

    def _log_settings_apply(self, info: dict[str, Any]) -> None:
        mode = str(info.get("apply_mode") or "manual").strip() or "manual"
        live_applied = [str(item) for item in info.get("live_applied_sections", []) if str(item).strip()]
        subsystem_restarts = [str(item) for item in info.get("subsystem_restarts", []) if str(item).strip()]
        restart_reasons = [str(item) for item in info.get("app_restart_reasons", []) if str(item).strip()]
        summary_parts = [f"mode={mode}"]
        if live_applied:
            summary_parts.append("live=" + ", ".join(live_applied))
        if subsystem_restarts:
            summary_parts.append("subsystem_restarts=" + ", ".join(subsystem_restarts))
        if bool(info.get("app_restart_required")):
            summary_parts.append("app_restart_required=" + ", ".join(restart_reasons or ["unspecified"]))
        if bool(info.get("sim_changed")):
            summary_parts.append(
                "telemetry_mode=" + ("simulated" if bool(info.get("sim_enabled")) else "live")
            )
        if not bool(info.get("config_saved", True)):
            summary_parts.append("config_saved=no")
        message = "SETTINGS APPLY: " + "; ".join(summary_parts)
        log.info(message)
        try:
            self.event_log.info(message)
        except Exception:
            pass

    def _show_settings_apply_summary(self, info: dict[str, Any]) -> None:
        dialog_parent = self._settings if self._settings.isVisible() else self
        live_applied = [str(item) for item in info.get("live_applied_sections", []) if str(item).strip()]
        subsystem_restarts = [str(item) for item in info.get("subsystem_restarts", []) if str(item).strip()]
        restart_reasons = [str(item) for item in info.get("app_restart_reasons", []) if str(item).strip()]
        lines = []
        if live_applied:
            lines.append("Applied live:")
            lines.extend(f"- {item}" for item in live_applied)
        if subsystem_restarts:
            if lines:
                lines.append("")
            lines.append("Restarted automatically:")
            lines.extend(f"- {item}" for item in subsystem_restarts)
        if bool(info.get("app_restart_required")):
            if lines:
                lines.append("")
            lines.append("Full application restart required:")
            lines.extend(f"- {item}" for item in restart_reasons)
            lines.append("")
            lines.append("Restart now?")
            answer = QMessageBox.question(
                dialog_parent,
                "Restart Required",
                "\n".join(lines),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.Yes,
            )
            if answer == QMessageBox.StandardButton.Yes:
                self._restart_application()
            self._restore_settings_focus()
            return

        if not lines:
            lines.append("No runtime restart was required.")
        else:
            lines.append("")
            lines.append("No full application restart required.")
        QMessageBox.information(dialog_parent, "Settings Applied", "\n".join(lines))
        self._restore_settings_focus()

    def _restore_settings_focus(self) -> None:
        if not self._settings.isVisible():
            return
        self._settings.raise_()
        self._settings.activateWindow()

    def _restart_application(self) -> None:
        program = sys.executable
        args = list(sys.argv[1:] if getattr(sys, "frozen", False) else sys.argv)
        if not QProcess.startDetached(program, args, str(Path.cwd())):
            QMessageBox.warning(self, "Restart Failed", "Could not relaunch the application automatically.")
            return
        QApplication.instance().quit()

    # ------------------------------------------------------------------
    # Target Designator (TD) integration
    # ------------------------------------------------------------------
    def _init_target_designator(self) -> None:
        self._td_review_dialog: Optional[TdReviewDialog] = None
        # Read-only IMU view for TD: a SECOND slot on the existing IMU receiver signal.
        # No socket is opened and the existing model connection is untouched.
        self._td_imu = TdImuAdapter()
        if self.imu_transport is not None:
            self.imu_transport.telemetry_received.connect(self._td_imu.on_telemetry)
        self._td_manager = TdManager(
            self.cfg,
            send_move=self._td_send_move,
            feedback_getter=self._td_drive_feedback,
            interlock_getter=self._td_interlock_failures,
            persist_td_on=self._td_persist_on,
            reserved_panel_ids=_td_reserved_panel_ids(),
            imu=self._td_imu,
            parent=self,
        )
        queued = Qt.ConnectionType.QueuedConnection
        self._td_manager.review_requested.connect(self._td_on_review_requested, queued)
        self._td_manager.review_updated.connect(self._td_on_review_updated, queued)
        self._td_manager.review_closed.connect(self._td_on_review_closed, queued)
        self._td_manager.status_changed.connect(self._td_on_status_changed, queued)
        self._td_manager.operator_message.connect(self._td_on_operator_message, queued)

    def start_target_designator(self) -> None:
        """Start TD services (no-op when [target_designator] feature_enabled = false)."""
        try:
            self._td_manager.start()
        except Exception:
            log.exception("TD start failed")
        self._td_on_status_changed(self._td_manager.status())

    def stop_target_designator(self) -> None:
        """Stop the TD receiver/heartbeat, close its sockets and any open popup."""
        self._td_close_review_dialog()
        try:
            self._td_manager.stop()
        except Exception:
            log.exception("TD stop failed")

    def _td_send_move(self, request: MoveRequest) -> tuple[bool, str]:
        """
        The single TD drive output: one MoveToPositionDeg per axis (PAN + TILT), built by
        the existing CommandBuilder and sent via _send_dual_position_command, i.e. the
        same _tag_tx/_send_command_guarded/transport path used by PARK. motion_source=TD.
        """
        plans: dict[str, dict] = {}
        for axis_name, target, velocity, accel, decel in (
            ("PAN", request.pan_deg, request.pan_velocity, request.pan_accel, request.pan_decel),
            ("TILT", request.tilt_deg, request.tilt_velocity, request.tilt_accel, request.tilt_decel),
        ):
            axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
            gate = self.safety_gate.gate(axis_state, "MOVE")
            if not gate.allowed:
                return False, f"{axis_name}: {gate.reason}"
            config_error = self._axis_motion_config_error(axis_name)
            if config_error:
                return False, config_error
            drive = self._drive_cfg(axis_name)
            if not float(drive.min_deg) <= float(target) <= float(drive.max_deg):
                return False, f"{axis_name} target {float(target):+.2f} outside drive limits"
            req = self.command_builder.cmd_move_to_position_deg(
                axis_name,
                self._ui_deg_to_lcs_deg(axis_name, float(target)),
                deg_per_s_to_mm_per_s(float(velocity)),
                deg_per_s2_to_mm_per_s2(float(accel)),
                deg_per_s2_to_mm_per_s2(float(decel)),
                motion_source=MOTION_SOURCE_TD,
            )
            plans[axis_name] = {
                "axis": axis_name,
                "axis_state": axis_state,
                "target_ui_deg": float(target),
                "body": dict(req.body),
            }
        if not self._send_dual_position_command("MOVE", plans["PAN"], plans["TILT"]):
            return False, "guarded command path refused the move (see Command/Panel status)"
        detail = f"TD MOVE {request.target_id}: PAN {request.pan_deg:+.2f} TILT {request.tilt_deg:+.2f}"
        self._set_command_status(detail, good=True, tooltip=detail)
        self._refresh()
        return True, detail

    def _td_drive_feedback(self) -> DriveFeedback:
        pan, tilt = self.model.pan, self.model.tilt
        valid = (
            pan.actual_deg is not None
            and tilt.actual_deg is not None
            and not bool(pan.comms.stale)
            and not bool(tilt.comms.stale)
        )
        return DriveFeedback(
            pan_deg=None if pan.actual_deg is None else float(pan.actual_deg),
            tilt_deg=None if tilt.actual_deg is None else float(tilt.actual_deg),
            valid=bool(valid),
        )

    def _td_interlock_failures(self) -> list[str]:
        failures: list[str] = []
        if not self._lcs_connected():
            failures.append("LCS link not connected")
        panel_ready, panel_desc = self._panel_command_ready()
        if not panel_ready:
            failures.append(f"push-button panel not connected ({panel_desc})")
        for axis_name, axis_state in (("PAN", self.model.pan), ("TILT", self.model.tilt)):
            gate = self.safety_gate.gate(axis_state, "MOVE")
            if not gate.allowed:
                failures.append(f"{axis_name} {gate.reason}")
            config_error = self._axis_motion_config_error(axis_name)
            if config_error:
                failures.append(config_error)
        if bool(getattr(self._tracker, "enabled", False)):
            failures.append("auto-tracker slew is ON")
        if self._manual_tracker_override_active():
            failures.append("joystick is actively slewing")
        if any(int(v or 0) != 0 for v in self._jog_dir.values()):
            failures.append("manual jog active")
        return failures

    def _td_persist_on(self, on: bool) -> None:
        update_ini_keys(str(self._config_path), "target_designator", {"td_on": "true" if on else "false"})
        # Our own write must not trigger a full config hot-reload.
        self._config_last_mtime_ns = self._config_file_mtime_ns()

    def _td_close_review_dialog(self) -> None:
        dlg = getattr(self, "_td_review_dialog", None)
        self._td_review_dialog = None
        if dlg is not None:
            try:
                dlg.close_review()
            except RuntimeError:
                pass

    def _td_on_review_requested(self, review: ReviewInfo) -> None:
        # Exactly one review popup at a time.
        self._td_close_review_dialog()
        if self._td_manager.active_review is None or self._td_manager.active_review.review_id != review.review_id:
            return
        dlg = TdReviewDialog(self.cfg, review, self)
        dlg.accept_requested.connect(self._td_on_accept_clicked)
        dlg.reject_requested.connect(self._td_on_reject_clicked)
        self._td_review_dialog = dlg
        dlg.adjustSize()
        geo = self.geometry()
        dlg.move(geo.center().x() - dlg.width() // 2, geo.center().y() - dlg.height() // 2)
        dlg.show()
        dlg.raise_()
        dlg.activateWindow()

    def _td_on_review_updated(self, review: ReviewInfo) -> None:
        dlg = self._td_review_dialog
        if dlg is not None and dlg.review_id == review.review_id and dlg.session_id == review.session_id:
            dlg.update_review(review)

    def _td_on_review_closed(self, session_id: int, review_id: int, reason: str) -> None:
        dlg = self._td_review_dialog
        if dlg is not None and dlg.review_id == int(review_id) and dlg.session_id == int(session_id):
            self._td_close_review_dialog()

    def _td_on_accept_clicked(self, session_id: int, review_id: int) -> None:
        self._td_manager.accept(int(session_id), int(review_id))

    def _td_on_reject_clicked(self, session_id: int, review_id: int) -> None:
        self._td_manager.reject(int(session_id), int(review_id))

    def _td_on_operator_message(self, level: str, text: str) -> None:
        level = str(level or "INFO").upper()
        if level == "ERROR":
            self.event_log.error(text)
            self._set_command_status(text, good=False, tooltip=text)
        elif level == "WARN":
            self.event_log.warn(text)
            self._set_command_status(text, good=False, tooltip=text)
        else:
            self.event_log.info(text)

    def _td_on_status_changed(self, status: TdStatus) -> None:
        if status is None:
            return
        self._status_td.setVisible(bool(status.feature_enabled))
        mode_short = "CENT" if str(status.mode).upper().startswith("CENT") else "AUTO"
        text = f"{'ON' if status.td_on else 'OFF'} {mode_short}"
        if status.config_errors:
            text = "CFG ERR"
        tone = "error" if (status.config_errors or status.state == "ERROR") else ("good" if status.td_on else "neutral")
        tooltip = (
            f"Target Designator: {'ON' if status.td_on else 'OFF'} | mode {status.mode} | state {status.state}\n"
            f"Receiver: {status.receiver_description}\n"
            f"Review open: {status.active_review} | drive busy: {status.drive_busy} | cached: {status.cached_targets}"
        )
        if status.panel_conflict:
            tooltip += f"\nPanel conflict: {status.panel_conflict}"
        if status.config_errors:
            tooltip += "\n" + "\n".join(status.config_errors)
        self._status_td.set_status(text, tone=tone, tooltip=tooltip)
        try:
            self._settings.set_td_status(status)
        except Exception:
            pass

    def wcs_status_snapshot(self) -> dict:
        panel = self.panel_io.snapshot()
        js_connected, js_desc = self.joystick.status()
        latency = self._update_tracker_latency_metrics()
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
            "latency": {
                "tracker_sample_age_ms": latency.get("sample_age_ms"),
                "tracker_reported_age_ms": latency.get("tracker_reported_age_ms"),
                "tracker_transport_age_ms": latency.get("tracker_transport_age_ms"),
                "pan_ack_latency_ms": self._tracker_latency_metrics["PAN"].get("ack_latency_ms"),
                "pan_feedback_latency_ms": self._tracker_latency_metrics["PAN"].get("feedback_latency_ms"),
                "pan_feedback_state": self._tracker_latency_metrics["PAN"].get("feedback_state"),
                "tilt_ack_latency_ms": self._tracker_latency_metrics["TILT"].get("ack_latency_ms"),
                "tilt_feedback_latency_ms": self._tracker_latency_metrics["TILT"].get("feedback_latency_ms"),
                "tilt_feedback_state": self._tracker_latency_metrics["TILT"].get("feedback_state"),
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

    def _tracker_available_for_status(self) -> tuple[bool, str]:
        tracker = self.model.tracker
        if bool(getattr(tracker, "stale", True)):
            return False, "Tracker telemetry is stale."
        if getattr(tracker, "tracker_valid", None) is False:
            return False, "Tracker reported target invalid."
        tracker_status = str(
            getattr(tracker, "tracker_state", None) or getattr(tracker, "tracker_status", None) or ""
        ).upper().strip()
        tracker_status = tracker_status.replace("-", "_").replace(" ", "_")
        if tracker_status in _TRACKER_INVALID_STATUSES:
            return False, f"Tracker state is {tracker_status}."
        enable_mode = getattr(tracker, "tracker_enable_mode", None)
        try:
            if enable_mode is not None and int(enable_mode) == 0:
                return False, "Tracker enable mode is OFF."
        except Exception:
            pass
        if getattr(tracker, "tracker_pan_offset_deg", None) is None or getattr(tracker, "tracker_tilt_offset_deg", None) is None:
            return False, "Tracker angular offsets are missing."
        return True, "Tracker reports a valid target."

    def _refresh_tracker_status_bar(self) -> None:
        tracker_available, availability_reason = self._tracker_available_for_status()
        tracker_enabled = bool(self._tracker.enabled)
        tracker_active = tracker_enabled or str(self._last_command_status_text or "").upper().strip() in {
            "TRACK NA",
            "TRACK AVL",
            "SLEW ON",
            "TRACK HOLD",
            "TRACKER SLEW ON",
        }
        if not tracker_active:
            return
        if tracker_available and tracker_enabled:
            text = "SLEW ON"
            good = True
            tooltip = "Tracker available and slew enabled. Mount is allowed to follow the target."
        elif tracker_available:
            text = "TRACK AVL"
            good = True
            tooltip = "Tracker available, but slew is off. Mount will not move until tracker slew is enabled."
        else:
            text = "TRACK NA"
            good = False
            tooltip = f"Tracker not available. Slew is blocked. {availability_reason}"
        self._set_command_status(text, good=good, tooltip=tooltip)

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


def _fmt_timestamp_us(value: int | None) -> str:
    if value is None:
        return "-"
    try:
        dt = datetime.fromtimestamp(float(value) / 1_000_000.0)
    except Exception:
        return str(value)
    return dt.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def _fmt_latency_us(value: int | None) -> str:
    if value is None:
        return "-"
    try:
        return f"{float(value) / 1000.0:.1f} ms"
    except Exception:
        return str(value)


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


def _quantize_step(value: float, step: float) -> float:
    step_abs = abs(float(step))
    if step_abs <= 1e-9:
        return float(value)
    return round(float(value) / step_abs) * step_abs







