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
from datetime import datetime
import json
import logging
import time
from typing import Any, Optional

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QCloseEvent
from PyQt6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QStackedWidget,
    QStatusBar,
    QSplitter,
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
from wcs_hmi.controller.tracker import TRACK_CAM_ID_TO_CAMERA, TrackerController
from wcs_hmi.model.drive_state import DriveStateModel
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.multicast import MulticastTransport
from wcs_hmi.axis_calibration import ui_deg_to_physical_deg
from wcs_hmi.ui.drive_panel import DrivePanel, UiCommand
from wcs_hmi.ui.drive_health_dialog import DriveHealthDialog
from wcs_hmi.ui.bite_panel import BitePanel
from wcs_hmi.ui.settings_dialog import SettingsDialog
from wcs_hmi.ui.styles import build_stylesheet
from wcs_hmi.ui.widgets import LedIndicator, NetworkGraph, StatusBadge, StatusField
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
        structs: TelemetryStructs,
        model: DriveStateModel,
        safety_gate: SafetyGate,
        command_builder: CommandBuilder,
        transport: MulticastTransport,
        joystick: JoystickController,
        panel_io: PanelIoController,
        event_log: EventLog,
    ) -> None:
        super().__init__()
        self.cfg = cfg
        self.structs = structs
        self.model = model
        self.safety_gate = safety_gate
        self.command_builder = command_builder
        self.transport = transport
        self.joystick = joystick
        self.panel_io = panel_io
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
        self._last_js_sent: dict[str, tuple[str, int]] = {}  # axis -> (last_kind, ms)
        self._event_entries: deque[Event] = deque(maxlen=39)
        self._last_graph_ms: int = 0
        self._prev_graph_stats = None
        self._tracker_last_sent_target_deg: dict[str, Optional[float]] = {"PAN": None, "TILT": None}
        self._tracker_last_motion_body: dict[str, Optional[dict[str, Any]]] = {"PAN": None, "TILT": None}
        self._last_tracker_cmd_debug: dict[str, Any] = {}
        self._last_tracker_update_log_key: Optional[tuple[Any, ...]] = None
        self._last_tracker_update_log_repeat: int = 0
        self._tracker_target_arrival_tol_deg: float = 1.0
        self._tracker_disable_arrival_tolerance: bool = False
        self._tracker_target_deadband_deg: float = 0.05
        self._tracker_max_command_delta_deg: float = 0.03
        self._tracker_min_command_interval_ms: int = 60
        self._tracker_feedback_max_age_ms: int = 150
        self._tracker_require_feedback_after_command: bool = True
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
        self._last_tx_kind: Optional[str] = None
        self._last_tx_axis: Optional[str] = None
        self._last_tx_ms: int = 0
        self._last_control_tick_ms: int = 0
        self._control_timer_interval_ms: int = 0
        self._pending_track_debug: dict[str, dict[str, Any]] = {}
        self._last_tracker_gate_debug: dict[str, Any] = {}
        self._apply_tracker_gate_settings_from_config()
        self._panel_sync_timer.start()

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
        lay.addWidget(self._event_box())
        page.setLayout(lay)
        return page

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
        self._page_stack.setCurrentIndex(index)
        for name, btn in self._page_buttons.items():
            btn.setChecked(name == page_name)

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
        self._update_clock_label()
        self._update_net_graph()

    def on_control_tick(self) -> None:
        now_ms = int(time.time() * 1000)
        tick_interval_ms = None if not self._last_control_tick_ms else max(0, now_ms - int(self._last_control_tick_ms))
        self._last_control_tick_ms = now_ms
        if isinstance(getattr(self, "_last_tracker_gate_debug", None), dict):
            self._last_tracker_gate_debug["control_tick_interval_ms"] = tick_interval_ms
            self._last_tracker_gate_debug["control_timer_interval_ms"] = int(getattr(self, "_control_timer_interval_ms", 0) or 0)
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
            self._status_tracker_mode = "OFF"
            self._status_slew_source = "NONE"
            self._hold_tracker_position("TRACKER SLEW DISABLED")
            log.info("Tracker slew disabled")
        else:
            self._tracker.reset_motion_state("TRACKER SLEW ENABLED")
            self._status_tracker_mode = "WAITING"
            self._status_slew_source = "TRACKER"
            self._set_command_status("TRACKER SLEW ON", good=True)
            log.info("Tracker slew enabled")

    def _run_tracker_slew(self) -> None:
        if self._manual_tracker_override_active():
            self._pause_tracker_for_manual_override("MANUAL OVERRIDE")
            return
        if not self._motion_feedback_fresh(self.model.pan) or not self._motion_feedback_fresh(self.model.tilt):
            self._tracker.reset_motion_state("FEEDBACK STALE")
            self._reset_tracker_motion_source()
            self._reset_tracker_target_gate()
            return
        now_ms = int(time.time() * 1000)
        cmd = self._tracker.update(
            now_ms=now_ms,
            tracker_state=self.model.tracker,
            pan_actual_deg=self.model.pan.actual_deg,
            tilt_actual_deg=self.model.tilt.actual_deg,
            pan_drive_cfg=self.cfg.drive_pan,
            tilt_drive_cfg=self.cfg.drive_tilt,
        )
        self._last_tracker_cmd_debug = dict(cmd.debug) if isinstance(cmd.debug, dict) else {}
        self._log_tracker_update_summary(cmd)
        if cmd.hold_position:
            if not cmd.enabled:
                self._status_tracker_mode = "OFF"
                self._status_slew_source = "NONE"
            else:
                self._status_tracker_mode = "HOLDING"
                self._status_slew_source = "HOLD"
            self._reset_tracker_motion_source()
            self._reset_tracker_target_gate()
            self._hold_tracker_position(cmd.reason)
            self._log_tracker_shape_debug(cmd.debug, command_sent=False, reason=cmd.reason)
            return
        if not cmd.enabled or not cmd.track_valid:
            self._status_tracker_mode = _tracker_reason_to_mode(self._tracker.last_reason, enabled=self._tracker.enabled)
            if self._status_tracker_mode == "WAITING":
                self._status_slew_source = "TRACKER"
            elif not self._tracker.enabled:
                self._status_slew_source = "NONE"
            self._reset_tracker_motion_source()
            self._reset_tracker_target_gate()
            self._log_tracker_shape_debug(cmd.debug, command_sent=False, reason=cmd.reason)
            return
        tracker_send_ok = self._send_tracker_targets(cmd.pan_target_deg, cmd.tilt_target_deg)
        if not tracker_send_ok:
            self._status_tracker_mode = "BLOCKED"
            self._status_slew_source = "HOLD"
            self._reset_tracker_motion_source()
            self._hold_tracker_position(self._tracker_tx_blocked_reason())
            self._log_tracker_shape_debug(cmd.debug, command_sent=False, reason="TRACKER TX BLOCKED")
            return
        self._status_tracker_mode = "TRACKING"
        self._status_slew_source = "TRACKER"
        self._log_tracker_shape_debug(cmd.debug, command_sent=True, reason="")

    def _hold_tracker_position(self, reason: str) -> None:
        """Mark tracker hold locally without transmitting a hold command.

        Position drives hold the last commanded target when WCS stops issuing new
        tracker targets. Sending repeated hold commands adds Modbus load without
        improving behavior, so this method only updates display state and status.
        """
        self._reset_tracker_target_gate()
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

    def _send_tracker_targets(self, pan_target_deg: Optional[float], tilt_target_deg: Optional[float]) -> bool:
        if pan_target_deg is None or tilt_target_deg is None:
            self._last_tracker_gate_debug = {}
            log.info("Tracker send skipped: missing target pan=%s tilt=%s", pan_target_deg, tilt_target_deg)
            return True
        pan_plan = self._prepare_tracker_target("PAN", pan_target_deg)
        tilt_plan = self._prepare_tracker_target("TILT", tilt_target_deg)
        if not pan_plan or not tilt_plan:
            self._last_tracker_gate_debug = {}
            log.info("Tracker send skipped: plan unavailable pan=%s tilt=%s", bool(pan_plan), bool(tilt_plan))
            return True
        self._last_tracker_gate_debug = self._tracker_gate_debug_snapshot(pan_plan, tilt_plan)
        if pan_plan["should_send"] and tilt_plan["should_send"]:
            return self._send_tracker_targets_combined(pan_plan, tilt_plan)
        if not pan_plan["should_send"] and not tilt_plan["should_send"]:
            log.info(
                "Tracker send suppressed: pan=%s tilt=%s",
                pan_plan.get("suppress_reason"),
                tilt_plan.get("suppress_reason"),
            )
            return True
        if pan_plan["should_send"] != tilt_plan["should_send"]:
            active_plan = pan_plan if pan_plan["should_send"] else tilt_plan
            suppressed_plan = tilt_plan if pan_plan["should_send"] else pan_plan
            suppressed_reason = str(suppressed_plan.get("suppress_reason") or "").upper().strip()
            if suppressed_reason in ("DEADBAND", "ZERO_DELTA", "COMMAND_DELTA"):
                return self._send_tracker_target_single(active_plan)
            log.info(
                "Tracker single-axis send skipped: active=%s suppressed=%s reason=%s",
                active_plan.get("axis"),
                suppressed_plan.get("axis"),
                suppressed_reason,
            )
            return True
        return self._send_tracker_targets_combined(pan_plan, tilt_plan)

    def _log_tracker_update_summary(self, cmd) -> None:
        debug = cmd.debug if isinstance(cmd.debug, dict) else {}
        log_key = (
            bool(cmd.enabled),
            bool(cmd.track_valid),
            bool(cmd.hold_position),
            str(cmd.reason),
            None if cmd.pan_target_deg is None else round(float(cmd.pan_target_deg), 3),
            None if cmd.tilt_target_deg is None else round(float(cmd.tilt_target_deg), 3),
            debug.get("tracker_elapsed_update_ms"),
            debug.get("tracker_wait_shortfall_ms"),
        )
        repeated_idle = (
            log_key == self._last_tracker_update_log_key
            and not bool(cmd.enabled)
            and not bool(cmd.track_valid)
            and not bool(cmd.hold_position)
        )
        if repeated_idle:
            self._last_tracker_update_log_repeat += 1
            return
        if self._last_tracker_update_log_repeat > 0 and self._last_tracker_update_log_key is not None:
            prev_reason = self._last_tracker_update_log_key[3]
            log.info(
                "Tracker update repeated %s times: enabled=%s track_valid=%s hold=%s reason=%s",
                self._last_tracker_update_log_repeat,
                self._last_tracker_update_log_key[0],
                self._last_tracker_update_log_key[1],
                self._last_tracker_update_log_key[2],
                prev_reason,
            )
        self._last_tracker_update_log_key = log_key
        self._last_tracker_update_log_repeat = 0
        log.info(
            "Tracker update: enabled=%s track_valid=%s hold=%s reason=%s pan_target=%s tilt_target=%s "
            "tick_ms=%s timer_ms=%s elapsed_ms=%s shortfall_ms=%s",
            cmd.enabled,
            cmd.track_valid,
            cmd.hold_position,
            cmd.reason,
            cmd.pan_target_deg,
            cmd.tilt_target_deg,
            self._last_tracker_gate_debug.get("control_tick_interval_ms"),
            self._last_tracker_gate_debug.get("control_timer_interval_ms"),
            debug.get("tracker_elapsed_update_ms"),
            debug.get("tracker_wait_shortfall_ms"),
        )

    def _tracker_gate_debug_snapshot(self, pan_plan: dict, tilt_plan: dict) -> dict[str, Any]:
        prior = dict(self._last_tracker_gate_debug) if isinstance(getattr(self, "_last_tracker_gate_debug", None), dict) else {}
        return {
            "control_tick_interval_ms": prior.get("control_tick_interval_ms"),
            "control_timer_interval_ms": prior.get("control_timer_interval_ms"),
            "feedback_age_ms": {
                "PAN": pan_plan.get("feedback_age_ms"),
                "TILT": tilt_plan.get("feedback_age_ms"),
            },
            "command_interval_ms": {
                "PAN": pan_plan.get("command_interval_ms"),
                "TILT": tilt_plan.get("command_interval_ms"),
            },
            "actual_deg": {
                "PAN": pan_plan.get("actual_deg"),
                "TILT": tilt_plan.get("actual_deg"),
            },
            "commanded_deg": {
                "PAN": pan_plan.get("commanded_deg"),
                "TILT": tilt_plan.get("commanded_deg"),
            },
            "target_deg": {
                "PAN": pan_plan.get("target_ui_deg"),
                "TILT": tilt_plan.get("target_ui_deg"),
            },
            "delta_to_actual_deg": {
                "PAN": pan_plan.get("delta_to_actual_deg"),
                "TILT": tilt_plan.get("delta_to_actual_deg"),
            },
            "delta_to_command_deg": {
                "PAN": pan_plan.get("delta_to_command_deg"),
                "TILT": tilt_plan.get("delta_to_command_deg"),
            },
            "should_send": {
                "PAN": bool(pan_plan.get("should_send")),
                "TILT": bool(tilt_plan.get("should_send")),
            },
            "skip_reason": {
                "PAN": pan_plan.get("suppress_reason"),
                "TILT": tilt_plan.get("suppress_reason"),
            },
            "gate_flags": {
                "PAN": dict(pan_plan.get("gate_flags") or {}),
                "TILT": dict(tilt_plan.get("gate_flags") or {}),
            },
            "gate_thresholds": {
                "PAN": dict(pan_plan.get("gate_thresholds") or {}),
                "TILT": dict(pan_plan.get("gate_thresholds") or {}),
            },
        }

    def _tracker_plan_delta_deg(self, plan: dict) -> float:
        axis_state = plan.get("axis_state")
        target_ui_deg = plan.get("target_ui_deg")
        if axis_state is None or target_ui_deg is None:
            return 0.0
        actual_deg = getattr(axis_state, "actual_deg", None)
        commanded_deg = getattr(axis_state, "commanded_deg", None)
        reference_deg = actual_deg if actual_deg is not None else commanded_deg
        if reference_deg is None:
            return 0.0
        try:
            return abs(float(target_ui_deg) - float(reference_deg))
        except Exception:
            return 0.0

    def _prepare_tracker_target(self, axis: str, target_ui_deg: Optional[float]) -> Optional[dict]:
        axis = str(axis or "").upper().strip()
        if axis not in ("PAN", "TILT") or target_ui_deg is None:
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
        drive = self._drive_cfg(axis)
        target_ui_deg = max(float(drive.min_deg), min(float(drive.max_deg), float(target_ui_deg)))
        actual_deg = axis_state.actual_deg
        speed_pct = float(self._tracker.allowed_speed_pct()) / 100.0
        accel_pct = float(self._tracker.allowed_accel_pct()) / 100.0
        v_deg_s = float(drive.velocity) * speed_pct
        a_deg_s2 = float(drive.accel) * accel_pct
        d_deg_s2 = float(drive.decel) * accel_pct
        try:
            current_target = None if axis_state.commanded_deg is None else float(axis_state.commanded_deg)
        except Exception:
            current_target = None
        if v_deg_s <= 0.0 or a_deg_s2 <= 0.0 or d_deg_s2 <= 0.0:
            log.info("Tracker %s plan blocked: invalid motion params v=%s a=%s d=%s", axis, v_deg_s, a_deg_s2, d_deg_s2)
            return None
        should_send = True
        suppress_reason = ""
        motion_target_ui_deg = float(target_ui_deg)
        feedback_age_ms = self._feedback_age_ms(axis_state)
        command_interval_ms = self._command_interval_ms(axis_state)
        delta_to_actual_deg = None if actual_deg is None else abs(float(target_ui_deg) - float(actual_deg))
        command_delta_ref = current_target
        if command_delta_ref is None:
            command_delta_ref = self._tracker_last_sent_target_deg.get(axis)
        delta_to_command_deg = None if command_delta_ref is None else abs(float(target_ui_deg) - float(command_delta_ref))
        tracker_debug = (
            dict(self._last_tracker_cmd_debug)
            if isinstance(getattr(self, "_last_tracker_cmd_debug", None), dict)
            else {}
        )
        raw_tracker_error_deg = tracker_debug.get(f"{axis.lower()}_raw_error_deg")
        tracker_error_near_center = bool(
            raw_tracker_error_deg is not None
            and abs(float(raw_tracker_error_deg)) <= float(self._tracker_target_deadband_deg)
        )
        stabilize_force_send = bool(
            tracker_debug.get(f"{axis.lower()}_tracker_deadband_hold")
            or tracker_debug.get(f"{axis.lower()}_tracker_zero_cross_reset")
        )
        gate_flags = {
            "target_ready": bool(self._tracker_target_ready(axis, axis_state)),
            "min_interval_ok": command_interval_ms is None or command_interval_ms >= int(self._tracker_min_command_interval_ms),
            "inside_deadband": bool(
                delta_to_actual_deg is not None and delta_to_actual_deg <= float(self._tracker_target_deadband_deg)
            ),
            "tracker_error_near_center": tracker_error_near_center,
            "inside_command_delta": bool(
                delta_to_command_deg is not None and delta_to_command_deg < float(self._tracker_max_command_delta_deg)
            ),
            "stabilize_force_send": stabilize_force_send,
        }
        if not gate_flags["target_ready"]:
            should_send = False
            suppress_reason = "WAIT_FEEDBACK"
        elif command_interval_ms is not None and command_interval_ms < int(self._tracker_min_command_interval_ms):
            should_send = False
            suppress_reason = "MIN_INTERVAL"
        if (
            not stabilize_force_send
            and tracker_error_near_center
            and actual_deg is not None
            and delta_to_actual_deg is not None
            and delta_to_actual_deg <= float(self._tracker_target_deadband_deg)
        ):
            should_send = False
            suppress_reason = "ZERO_DELTA" if delta_to_actual_deg <= 1e-6 else "DEADBAND"
        if (
            not stabilize_force_send
            and command_delta_ref is not None
            and delta_to_command_deg is not None
            and delta_to_command_deg < float(self._tracker_max_command_delta_deg)
        ):
            should_send = False
            if not suppress_reason:
                suppress_reason = "COMMAND_DELTA"
        if stabilize_force_send:
            enough_time = command_interval_ms is None or command_interval_ms >= int(
                max(0, int(getattr(self.cfg.tracker_control, "update_period_ms", 0)))
            )
            enough_delta = (
                delta_to_command_deg is not None
                and delta_to_command_deg > float(self._tracker_target_deadband_deg)
            )
            if enough_time or enough_delta:
                if suppress_reason in ("DEADBAND", "ZERO_DELTA", "COMMAND_DELTA", "MIN_INTERVAL"):
                    log.debug(
                        "Tracker stabilize send forced axis=%s reason=%s deadband_hold=%s zero_cross_reset=%s",
                        axis,
                        suppress_reason,
                        tracker_debug.get(f"{axis.lower()}_tracker_deadband_hold"),
                        tracker_debug.get(f"{axis.lower()}_tracker_zero_cross_reset"),
                    )
                should_send = True
                suppress_reason = ""

        try:
            # Tracker targets must already be shaped here. Some downstream CAN move
            # paths may ignore velocity/acceleration fields, so the absolute target
            # stream itself is the primary protection against tracker-induced shake.
            motion_body = self.command_builder.cmd_home(
                axis,
                target_deg=self._ui_deg_to_lcs_deg(axis, float(motion_target_ui_deg)),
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
            "target_ui_deg": float(motion_target_ui_deg),
            "body": motion_body,
            "should_send": bool(should_send),
            "suppress_reason": suppress_reason,
            "actual_deg": actual_deg,
            "commanded_deg": current_target,
            "delta_to_actual_deg": delta_to_actual_deg,
            "delta_to_command_deg": delta_to_command_deg,
            "feedback_age_ms": feedback_age_ms,
            "command_interval_ms": command_interval_ms,
            "gate_flags": gate_flags,
            "stabilize_force_send": stabilize_force_send,
            "gate_thresholds": {
                "target_deadband_deg": float(self._tracker_target_deadband_deg),
                "max_command_delta_deg": float(self._tracker_max_command_delta_deg),
                "min_command_interval_ms": int(self._tracker_min_command_interval_ms),
                "feedback_max_age_ms": int(self._tracker_feedback_max_age_ms),
            },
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
        self._tracker_last_sent_target_deg[axis] = float(plan["target_ui_deg"])
        self._tracker.note_command_sent(
            float(plan["target_ui_deg"]) if axis == "PAN" else None,
            float(plan["target_ui_deg"]) if axis == "TILT" else None,
        )
        return True

    def _send_tracker_targets_combined(self, pan_plan: dict, tilt_plan: dict) -> bool:
        ordered_plans = sorted(
            (pan_plan, tilt_plan),
            key=lambda plan: self._tracker_plan_delta_deg(plan),
            reverse=True,
        )
        axis_bodies: dict[str, dict] = {}
        for plan in ordered_plans:
            axis_bodies[str(plan["axis"]).lower()] = dict(plan["body"])
        pan_body = axis_bodies["pan"]
        tilt_body = axis_bodies["tilt"]
        # Per-axis combined motion payloads must not carry nested motion_source fields.
        # The combined request sets motion_source at the top level instead.
        pan_body.pop("motion_source", None)
        tilt_body.pop("motion_source", None)
        try:
            req = self.command_builder.cmd_motion_per_axis(
                "MoveToPositionDeg",
                pan=pan_body,
                tilt=tilt_body,
                motion_source=MOTION_SOURCE_TRACKING,
            )
            payload = self.command_builder.build(req)
        except Exception:
            log.exception("Tracker combined command build failed")
            return False
        self._tag_tx(payload, "TRACK", "BOTH")
        if not self._send_command_guarded(payload, blocked_reason="BOTH TRACK blocked: push button panel not connected"):
            return False
        self._log_track_tx_debug(payload)
        now_ms = int(time.time() * 1000)
        self._tracker_motion_active = True
        for plan in (pan_plan, tilt_plan):
            axis = str(plan["axis"])
            axis_state = plan["axis_state"]
            self._tracker_last_motion_body[axis] = dict(plan["body"])
            axis_state.commanded_deg = float(plan["target_ui_deg"])
            axis_state.commanded_set_ms = now_ms
            self._tracker_last_sent_target_deg[axis] = float(plan["target_ui_deg"])
        self._tracker.note_command_sent(float(pan_plan["target_ui_deg"]), float(tilt_plan["target_ui_deg"]))
        return True

    def _reset_tracker_target_gate(self) -> None:
        self._tracker_last_sent_target_deg["PAN"] = None
        self._tracker_last_sent_target_deg["TILT"] = None

    def _apply_tracker_gate_settings_from_config(self) -> None:
        tc = getattr(self.cfg, "tracker_control", None)
        self._tracker_target_arrival_tol_deg = max(0.0, float(getattr(tc, "target_arrival_tol_deg", 1.0)))
        self._tracker_disable_arrival_tolerance = bool(getattr(tc, "disable_arrival_tolerance", False))
        self._tracker_target_deadband_deg = max(0.0, float(getattr(tc, "target_deadband_deg", 0.15)))
        self._tracker_max_command_delta_deg = max(0.0, float(getattr(tc, "max_command_delta_deg", 0.03)))
        self._tracker_min_command_interval_ms = max(
            0, int(getattr(tc, "tracker_min_command_interval_ms", self._tracker_min_command_interval_ms))
        )
        self._tracker_feedback_max_age_ms = max(
            0, int(getattr(tc, "tracker_feedback_max_age_ms", self._tracker_feedback_max_age_ms))
        )
        self._tracker_require_feedback_after_command = bool(
            getattr(tc, "tracker_require_feedback_after_command", self._tracker_require_feedback_after_command)
        )

    def _feedback_age_ms(self, axis_state) -> Optional[int]:
        last_rx_ms = getattr(getattr(axis_state, "comms", None), "last_rx_time_ms", None)
        if last_rx_ms is None:
            return None
        return max(0, int(time.time() * 1000) - int(last_rx_ms))

    def _command_interval_ms(self, axis_state) -> Optional[int]:
        last_cmd_ms = getattr(axis_state, "commanded_set_ms", None)
        if last_cmd_ms is None:
            return None
        return max(0, int(time.time() * 1000) - int(last_cmd_ms))

    def _tracker_target_ready(self, axis: str, axis_state) -> bool:
        if not self._motion_feedback_fresh(axis_state):
            return False
        if axis_state.actual_deg is None:
            return False
        feedback_age_ms = self._feedback_age_ms(axis_state)
        if feedback_age_ms is None:
            return False
        if feedback_age_ms > int(self._tracker_feedback_max_age_ms):
            return False
        last_cmd_ms = getattr(axis_state, "commanded_set_ms", None)
        if last_cmd_ms is None:
            return True
        if not bool(self._tracker_require_feedback_after_command):
            return True
        last_rx_ms = getattr(getattr(axis_state, "comms", None), "last_rx_time_ms", None)
        if last_rx_ms is None:
            return False
        if int(last_rx_ms) > int(last_cmd_ms):
            return True

        last_target = self._tracker_last_sent_target_deg.get(str(axis or "").upper().strip())
        if (
            not bool(self._tracker_disable_arrival_tolerance)
            and last_target is not None
            and abs(float(axis_state.actual_deg) - float(last_target)) <= float(self._tracker_target_arrival_tol_deg)
        ):
            return True

        # Fresh in-window feedback is sufficient once the minimum tracker command
        # interval has elapsed. Requiring a strictly newer RX timestamp here causes
        # visible stop-start motion whenever feedback packet timing jitters.
        command_interval_ms = self._command_interval_ms(axis_state)
        return bool(
            command_interval_ms is not None
            and command_interval_ms >= int(self._tracker_min_command_interval_ms)
        )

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
                vel = axis_state.velocity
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
                req = self.command_builder.cmd_motion_per_axis(
                    "MoveToPositionDeg",
                    pan=pan_motion,
                    tilt=tilt_motion,
                    motion_source=MOTION_SOURCE_NORMAL,
                )
                payload = self.command_builder.build(req)
                self._tag_tx(payload, kind, "BOTH")
                if not self._send_command_guarded(payload, blocked_reason=f"BOTH {kind} blocked: push button panel not connected"):
                    return False
                now_ms = int(time.time() * 1000)
                for axis_name, body in (("PAN", pan_motion), ("TILT", tilt_motion)):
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
        self._reset_tracker_motion_source()
        self._reset_tracker_target_gate()
        self._status_tracker_mode = "WAITING"
        self._status_slew_source = "MANUAL"

    def _reset_tracker_for_manual_command(self, reason: str) -> None:
        if not bool(getattr(self._tracker, "enabled", False)):
            return
        self._tracker.reset_motion_state(reason)
        self._reset_tracker_motion_source()
        self._reset_tracker_target_gate()
        self._status_tracker_mode = "WAITING"

    def _log_tracker_shape_debug(self, debug: Optional[dict], *, command_sent: bool, reason: str) -> None:
        if not isinstance(debug, dict):
            return
        snap = dict(debug)
        if isinstance(getattr(self, "_last_tracker_gate_debug", None), dict):
            snap.update(self._last_tracker_gate_debug)
        snap["command_sent"] = bool(command_sent)
        if reason:
            snap["reason_if_not_sent"] = str(reason)
        log.debug(
            "Tracker shape: ts=%s dt=%.3f tracker_valid=%s tracker_status=%s tracker_age_ms=%s "
            "pan_actual=%s tilt_actual=%s pan_raw=%s tilt_raw=%s pan_filt=%s tilt_filt=%s "
            "pan_target=%s tilt_target=%s pan_last_cmd=%s tilt_last_cmd=%s feedback_age_ms=%s "
            "command_interval_ms=%s sent=%s reason=%s tick_ms=%s timer_ms=%s "
            "tracker_elapsed_ms=%s tracker_wait_shortfall_ms=%s actual_deg=%s commanded_deg=%s "
            "target_deg=%s delta_to_actual_deg=%s delta_to_command_deg=%s gate_flags=%s gate_thresholds=%s",
            snap.get("timestamp_ms"),
            float(snap.get("dt", 0.0) or 0.0),
            snap.get("tracker_valid"),
            snap.get("tracker_status"),
            snap.get("tracker_age_ms"),
            snap.get("pan_actual_deg"),
            snap.get("tilt_actual_deg"),
            snap.get("pan_raw_error_deg"),
            snap.get("tilt_raw_error_deg"),
            snap.get("pan_filtered_error_deg"),
            snap.get("tilt_filtered_error_deg"),
            snap.get("pan_target_deg"),
            snap.get("tilt_target_deg"),
            snap.get("pan_last_cmd_deg"),
            snap.get("tilt_last_cmd_deg"),
            snap.get("feedback_age_ms"),
            snap.get("command_interval_ms"),
            snap.get("command_sent"),
            snap.get("reason_if_not_sent", ""),
            snap.get("control_tick_interval_ms"),
            snap.get("control_timer_interval_ms"),
            snap.get("tracker_elapsed_update_ms"),
            snap.get("tracker_wait_shortfall_ms"),
            snap.get("actual_deg"),
            snap.get("commanded_deg"),
            snap.get("target_deg"),
            snap.get("delta_to_actual_deg"),
            snap.get("delta_to_command_deg"),
            snap.get("gate_flags"),
            snap.get("gate_thresholds"),
        )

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

    def _sync_joystick_target_to_known_position(self, axis: str, target_deg: Optional[float]) -> None:
        axis_name = str(axis or "").upper().strip()
        if axis_name not in ("PAN", "TILT"):
            return
        target = None if target_deg is None else float(target_deg)
        self._js_target_deg[axis_name] = target
        self._js_last_sent_target_deg[axis_name] = target
        self._js_last_update_s[axis_name] = None
        self._js_last_nonzero[axis_name] = False
        self._js_motion_active[axis_name] = False
        self._js_last_motion_body[axis_name] = None
        self._js_need_resync_from_tel[axis_name] = target is None
        self._js_pending_pos_plans.pop(axis_name, None)
        if not self._js_pending_pos_plans:
            self._js_pending_pos_deadline_ms = 0
        self._jog_dir[axis_name] = 0
        self._set_joystick_preview_target(axis_name, target)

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
            log.info("Command guard blocked: reason=%s payload_meta=%s", detail, payload.get("meta"))
            return False
        meta = payload.get("meta") if isinstance(payload.get("meta"), dict) else {}
        log.debug(
            "Command guard pass: kind=%s axis=%s tx_age_ms=%s panel=%s",
            meta.get("pri_kind"),
            meta.get("axis"),
            max(0, int(time.time() * 1000) - int(self._last_tx_ms or 0)) if self._last_tx_ms else None,
            panel_desc,
        )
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
        self._panel_pan.set_tracker_target_deg(self.model.tracker.pan_deg if tracker_live else None)
        self._panel_tilt.set_tracker_target_deg(self.model.tracker.tilt_deg if tracker_live else None)
        self._bite_panel.update_from(self.model.pan, self.model.tilt)
        self._drive_health_dialog.update_from(self.model.pan, self.model.tilt)

        self._refresh_net_status()
        self._refresh_bite_badges()
        self._refresh_safety()
        self._refresh_system_pages()

    def _on_axis_feedback_changed(self, axis: str) -> None:
        axis_name = str(axis or "").upper().strip()
        self._refresh_lock_feedback(axis_name)
        if axis_name == "PAN":
            self._panel_pan.update_live_feedback(self.model.pan)
        elif axis_name == "TILT":
            self._panel_tilt.update_live_feedback(self.model.tilt)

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
            delta = float(target) - float(base)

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
            self._sync_joystick_target_to_known_position(cmd.axis, target)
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
            self._sync_joystick_target_to_known_position(cmd.axis, 0.0)
        if cmd.kind == "MOVE" and cmd.target_deg is not None:
            axis_state.commanded_deg = float(cmd.target_deg)
            axis_state.commanded_set_ms = int(time.time() * 1000)
            self._sync_joystick_target_to_known_position(cmd.axis, cmd.target_deg)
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
        drive = self._drive_cfg(axis)
        ui_target_deg = float(ui_deg)
        drive_target_deg = ui_deg_to_physical_deg(ui_target_deg, zero_offset_deg=drive.zero_offset_deg)
        log.info(f"CMD {axis} ui_rel_deg={ui_target_deg:.2f} drive_abs_deg={drive_target_deg:.2f}")
        return float(drive_target_deg)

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

    def _send_dual_position_command(self, kind: str, pan_plan: dict, tilt_plan: dict, *, blocked_reason: str) -> bool:
        try:
            req = self.command_builder.cmd_motion_per_axis(
                "MoveToPositionDeg",
                pan=dict(pan_plan["body"]),
                tilt=dict(tilt_plan["body"]),
                motion_source=MOTION_SOURCE_NORMAL,
            )
            payload = self.command_builder.build(req)
        except Exception:
            return False
        self._tag_tx(payload, kind, "BOTH")
        if not self._send_command_guarded(payload, blocked_reason=blocked_reason):
            return False
        now_ms = int(time.time() * 1000)
        for plan in (pan_plan, tilt_plan):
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
                blocked_reason="PARK blocked: push button panel not connected",
            ):
                return
        except Exception as e:
            detail = f"PARK failed: {e}"
            self._set_command_status(detail, good=False, tooltip=detail)
            return

        self._panel_park_active = True
        self._sync_joystick_target_to_known_position("PAN", 0.0)
        self._sync_joystick_target_to_known_position("TILT", 0.0)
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
        self._reset_tracker_motion_source()
        self._reset_tracker_target_gate()

        # ESTOP is an unconditional local emergency latch and bypasses normal
        # safety gates. TX may still be blocked by the panel interlock, so the
        # command status reports TX outcome separately to avoid false positives.
        for axis_name in estop_axes:
            axis_state = self.model.pan if axis_name == "PAN" else self.model.tilt
            axis_state.estop_active = True

        try:
            payload = self.command_builder.build(self.command_builder.cmd_estop(axis))
            self._tag_tx(payload, "ESTOP", axis)
        except Exception as e:
            detail = f"ESTOP TX FAILED: {e}"
            self._set_command_status("ESTOP TX FAILED", good=False, tooltip=detail)
            self._set_safety_status("ESTOP LOCAL ONLY", good=False, tooltip=detail)
            self._refresh()
            return

        if self._send_command_guarded(payload, blocked_reason="ESTOP TX blocked: push button panel not connected"):
            detail = f"ESTOP SENT ({axis})"
            self._set_command_status("ESTOP SENT", good=False, tooltip=detail)
            self._set_safety_status("ESTOP ACTIVE", good=False, tooltip=detail)
        else:
            detail = f"ESTOP TX BLOCKED ({axis}); local emergency latch is active but LCS TX was not accepted."
            self._set_command_status("ESTOP TX BLOCKED", good=False, tooltip=detail)
            self._set_safety_status("ESTOP LOCAL ONLY", good=False, tooltip=detail)
        self._refresh()

    def _on_estop_pressed(self) -> None:
        self._issue_estop("BOTH")

    def _on_event_added(self, ev: Event) -> None:
        self._event_entries.appendleft(ev)
        self._refresh_event_view()

    def _log_track_tx_debug(self, payload: dict) -> None:
        meta = payload.get("meta") if isinstance(payload.get("meta"), dict) else {}
        if str(meta.get("pri_kind") or "").upper().strip() != "TRACK":
            return
        body = payload.get("body") if isinstance(payload.get("body"), dict) else {}
        tx_ms = int(time.time() * 1000)
        msg = f"TRACK TX JSON: {json.dumps(payload, ensure_ascii=False, sort_keys=True)}"
        self.event_log.info(msg)
        log.info(msg)
        for axis in ("PAN", "TILT"):
            axis_key = axis.lower()
            axis_body = body.get(axis_key)
            if not isinstance(axis_body, dict):
                axis_body = body if str(body.get("axis") or "").upper().strip() == axis else None
            if not isinstance(axis_body, dict):
                continue
            self._pending_track_debug[axis] = {
                "tx_ms": tx_ms,
                "payload": payload,
                "target_deg": axis_body.get("target_deg"),
                "velocity": axis_body.get("velocity"),
                "accel": axis_body.get("accel"),
                "decel": axis_body.get("decel"),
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
            ack_latency_ms = max(0, int(rx_ms) - int(pending.get("tx_ms", 0)))
            msg = (
                f"{axis} TRACK ACK {kind}: seq={seq if seq is not None else '-'} "
                f"ack_latency_ms={ack_latency_ms} "
                f"actual_deg={actual if actual is not None else '-'} "
                f"target_deg={target if target is not None else '-'} "
                f"tx_target_deg={pending.get('target_deg', '-')} "
                f"tx_velocity={pending.get('velocity', '-')} "
                f"tx_accel={pending.get('accel', '-')} "
                f"tx_decel={pending.get('decel', '-')} "
                f"json={json.dumps(rx_payload, ensure_ascii=False, sort_keys=True)}"
            )
            self.event_log.info(msg)
            log.info(msg)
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

        drive = self._drive_cfg(axis)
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
                blocked_reason="BOTH POS_JOG blocked: push button panel not connected",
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
            self._apply_tracker_gate_settings_from_config()
        except Exception:
            pass
        self._reset_tracker_motion_source()
        self._reset_tracker_target_gate()

        # Transport settings: restart multicast RX if needed (no app restart).
        if not bool(self.cfg.app.simulated_telemetry) and bool(d.get("transport_restart_required")):
            try:
                self.transport.stop()
                self.transport.start()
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

        if bool(d.get("sim_changed")):
            detail = "Simulated telemetry mode change will apply after restart"
            self._set_system_status("RESTART REQUIRED", good=False, tooltip=detail)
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
    m = {
        "EnableDrive": "ENABLE",
        "DisableDrive": "DISABLE",
        "Halt": "HALT",
        "ResetDrive": "RESET",
        "EStop": "ESTOP",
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


def _panel_default_state(panel_id: int, name: str) -> PanelElementState:
    return PanelElementState(id=int(panel_id), name=str(name), value=0)


