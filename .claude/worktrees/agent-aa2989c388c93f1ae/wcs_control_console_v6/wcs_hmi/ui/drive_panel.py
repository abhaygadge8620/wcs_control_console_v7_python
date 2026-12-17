from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import (
    QDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from wcs_hmi.config import AppConfig, DriveSection
from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.ui.widgets import ActionButton, BearingGauge, LedIndicator


@dataclass(frozen=True)
class UiCommand:
    kind: str  # ENABLE|DISABLE|HALT|ESTOP|RESET|HOME|STEP_PLUS|STEP_MINUS|MOVE|JOG_PLUS|JOG_MINUS|LOCK|UNLOCK
    axis: str  # PAN|TILT
    target_deg: Optional[float] = None


class DrivePanel(QGroupBox):
    command_requested = pyqtSignal(object)  # UiCommand

    def __init__(self, axis: str, cfg: AppConfig, drive_cfg: DriveSection) -> None:
        super().__init__(axis)
        self.axis = axis
        self._cfg = cfg
        self._drive_cfg = drive_cfg
        self._command_enabled: dict[str, bool] = {}
        self._display_enabled_state: bool = False
        self._pending_enabled_state: Optional[bool] = None
        self._pending_enabled_since_s: Optional[float] = None
        self._locked_state: Optional[bool] = None
        self._lock_state_text: str = "UNKNOWN"
        self._preview_commanded_deg: Optional[float] = None
        self._last_commanded_deg: Optional[float] = None
        self._last_actual_deg: Optional[float] = None

        self._bearing = BearingGauge(axis)
        self._bearing.set_range(drive_cfg.min_deg, drive_cfg.max_deg)
        self._motion_box = QFrame()
        self._motion_box.setStyleSheet("QFrame { background: #0d1722; border: 1px solid #243140; border-radius: 8px; }")
        motion_box_lay = QGridLayout()
        motion_box_lay.setContentsMargins(10, 8, 10, 8)
        motion_box_lay.setHorizontalSpacing(16)
        motion_box_lay.setVerticalSpacing(4)
        self._velocity_label = _make_metric_value_label()
        self._accel_label = _make_metric_value_label()
        motion_box_lay.addWidget(_make_metric_title_label("VELOCITY"), 0, 0)
        motion_box_lay.addWidget(self._velocity_label, 0, 1)
        motion_box_lay.addWidget(_make_metric_title_label("ACCEL"), 1, 0)
        motion_box_lay.addWidget(self._accel_label, 1, 1)
        self._motion_box.setLayout(motion_box_lay)
        self._set_motion_values(None, None)

        self._btn_reset_main = ActionButton("RESET")
        self._btn_reset_main.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="RESET", axis=self.axis)))
        self._btn_estop_main = ActionButton("ESTOP")
        self._btn_estop_main.setObjectName("danger")
        self._btn_estop_main.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="ESTOP", axis=self.axis)))
        self._btn_advanced = QPushButton("Advanced Controls")
        self._btn_advanced.clicked.connect(self._open_advanced_dialog)

        self._target_min = float(drive_cfg.min_deg)
        self._target_max = float(drive_cfg.max_deg)
        self._target_scale = 10
        self._target_deg: float = 0.0
        self._updating_target = False
        self._user_touched_target = False
        self._target_initialized = False

        self._slider_target = QSlider(Qt.Orientation.Horizontal)
        self._slider_target.setRange(0, max(1, int(round((self._target_max - self._target_min) * self._target_scale))))
        self._slider_target.setSingleStep(max(1, int(round(float(drive_cfg.step_deg) * self._target_scale))))
        self._slider_target.setPageStep(max(1, int(round(float(drive_cfg.step_deg) * self._target_scale * 5))))
        self._slider_target.valueChanged.connect(self._on_target_slider)
        self._slider_target.setStyleSheet(
            """
            QSlider::groove:horizontal { height: 10px; background: #111827; border: 1px solid #1f2937; border-radius: 5px; }
            QSlider::sub-page:horizontal { background: #2d89ef; border-radius: 5px; }
            QSlider::handle:horizontal { width: 30px; height: 30px; margin: -12px 0; border-radius: 15px; background: #e5e7eb; border: 2px solid #0b0f14; }
            """
        )

        self._lbl_min = QLabel(_fmt_deg(self._target_min))
        self._lbl_min.setObjectName("mono")
        self._lbl_min.setMinimumWidth(74)
        self._lbl_min.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self._lbl_min.setStyleSheet("background: transparent;")

        self._lbl_max = QLabel(_fmt_deg(self._target_max))
        self._lbl_max.setObjectName("mono")
        self._lbl_max.setMinimumWidth(74)
        self._lbl_max.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        self._lbl_max.setStyleSheet("background: transparent;")

        self._lbl_target = QLabel("-")
        self._lbl_target.setObjectName("mono")
        self._lbl_target.setMinimumWidth(88)
        self._lbl_target.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.set_target_deg(self._target_min)

        self._btn_move = ActionButton("MOVE")
        self._btn_move.clicked.connect(self._on_move)

        self._btn_step_p = ActionButton("+STEP")
        self._btn_step_m = ActionButton("-STEP")
        self._btn_step_p.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="STEP_PLUS", axis=self.axis)))
        self._btn_step_m.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="STEP_MINUS", axis=self.axis)))

        self._btn_jog_p = ActionButton("JOG +")
        self._btn_jog_m = ActionButton("JOG -")
        self._btn_jog_p.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="JOG_PLUS", axis=self.axis)))
        self._btn_jog_m.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="JOG_MINUS", axis=self.axis)))

        self._btn_enable = ActionButton("ENABLE")
        self._btn_disable = ActionButton("DISABLE")
        self._btn_halt = ActionButton("HALT")
        self._btn_reset = ActionButton("RESET")
        self._btn_home = ActionButton("HOME")
        self._btn_lock = ActionButton("LOCK")
        self._btn_unlock = ActionButton("UNLOCK")

        self._btn_enable.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="ENABLE", axis=self.axis)))
        self._btn_disable.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="DISABLE", axis=self.axis)))
        self._btn_halt.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="HALT", axis=self.axis)))
        self._btn_reset.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="RESET", axis=self.axis)))
        self._btn_home.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="HOME", axis=self.axis)))
        self._btn_lock.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="LOCK", axis=self.axis)))
        self._btn_unlock.clicked.connect(lambda: self.command_requested.emit(UiCommand(kind="UNLOCK", axis=self.axis)))

        self._led_lim_min = LedIndicator(diameter=14)
        self._led_lim_max = LedIndicator(diameter=14)
        self._advanced_dialog = self._build_advanced_dialog()

        lay = QVBoxLayout()
        lay.setSpacing(10)
        lay.addWidget(self._bearing)
        lay.addWidget(self._motion_box)

        primary = QGridLayout()
        primary.setHorizontalSpacing(10)
        primary.setVerticalSpacing(10)
        primary.setColumnStretch(0, 1)
        primary.setColumnStretch(1, 1)
        primary.addWidget(self._btn_estop_main, 0, 0)
        primary.addWidget(self._btn_reset_main, 0, 1)
        lay.addLayout(primary)
        adv_row = QHBoxLayout()
        adv_row.addStretch(1)
        adv_row.addWidget(self._btn_advanced, 0)
        lay.addLayout(adv_row)
        lay.setStretch(0, 5)
        lay.setStretch(1, 0)
        lay.setStretch(2, 0)
        lay.setStretch(3, 0)
        self.setLayout(lay)

        self._sync_primary_buttons()

    def _build_advanced_dialog(self) -> QDialog:
        dlg = QDialog(self)
        dlg.setWindowTitle(f"{self.axis} Advanced Controls")
        dlg.setModal(True)
        dlg.resize(680, 420)
        btn_close = QPushButton("Close")
        btn_close.setMinimumWidth(220)
        btn_close.setMinimumHeight(44)
        close_font = QFont(btn_close.font())
        close_font.setBold(True)
        close_font.setPointSize(max(close_font.pointSize(), int(self._cfg.ui.font_point_size)))
        btn_close.setFont(close_font)
        btn_close.clicked.connect(dlg.close)

        move_row = QHBoxLayout()
        move_row.addWidget(self._lbl_min, 0)
        move_row.addWidget(self._slider_target, 1)
        move_row.addWidget(self._lbl_max, 0)
        move_row.addWidget(self._lbl_target, 0)
        move_row.addWidget(self._btn_move)

        motion_row = QHBoxLayout()
        motion_row.addWidget(self._btn_step_m)
        motion_row.addWidget(self._btn_step_p)
        motion_row.addSpacing(12)
        motion_row.addWidget(self._btn_jog_m)
        motion_row.addWidget(self._btn_jog_p)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.addWidget(self._btn_enable, 0, 0)
        grid.addWidget(self._btn_disable, 0, 1)
        grid.addWidget(self._btn_halt, 1, 0)
        grid.addWidget(self._btn_reset, 1, 1)
        grid.addWidget(self._btn_home, 2, 0, 1, 2)
        grid.addWidget(self._btn_lock, 3, 0)
        grid.addWidget(self._btn_unlock, 3, 1)

        limits = QGridLayout()
        limits.setHorizontalSpacing(10)
        limits.setVerticalSpacing(6)
        limits.addWidget(_make_mono_label("LIMIT MIN"), 0, 0)
        limits.addWidget(self._led_lim_min, 0, 1)
        limits.addWidget(_make_mono_label("LIMIT MAX"), 0, 2)
        limits.addWidget(self._led_lim_max, 0, 3)
        lim_box = QWidget()
        lim_box.setLayout(limits)

        close_row = QHBoxLayout()
        close_row.addStretch(1)
        close_row.addWidget(btn_close)
        close_row.addStretch(1)

        lay = QVBoxLayout()
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(10)
        lay.addLayout(move_row)
        lay.addLayout(motion_row)
        lay.addLayout(grid)
        lay.addWidget(lim_box)
        lay.addStretch(1)
        lay.addLayout(close_row)
        dlg.setLayout(lay)
        return dlg

    def update_from(self, state: DriveState) -> None:
        self.set_limit_switches(state.limit_min_active, state.limit_max_active)

        connected = not bool(state.comms.stale)
        self._bearing.set_connected(connected)

        if not connected:
            self._bearing.set_angles(None, None)
            self._bearing.set_lock_status("UNKNOWN", False)
            self._set_motion_values(None, None)
            self._display_enabled_state = False
            self._pending_enabled_state = None
            self._pending_enabled_since_s = None
            self._locked_state = None
            self._lock_state_text = "UNKNOWN"
            self._last_commanded_deg = None
            self._last_actual_deg = None
            self._sync_primary_buttons()
            self._refresh_state_highlights()
            return

        self._last_commanded_deg = None if state.commanded_deg is None else float(state.commanded_deg)
        self._last_actual_deg = None if state.actual_deg is None else float(state.actual_deg)
        shown_commanded = self._preview_commanded_deg if self._preview_commanded_deg is not None else self._last_commanded_deg
        self._bearing.set_angles(shown_commanded, self._last_actual_deg)
        velocity = getattr(state, "feedback_velocity_deg_s", getattr(state, "measured_velocity_deg_s", None))
        accel = getattr(state, "feedback_accel_deg_s2", getattr(state, "measured_accel_deg_s2", None))
        self._set_motion_values(velocity, accel)
        self._display_enabled_state = self._stable_enabled_state(bool(state.enabled))
        self._locked_state = state.locked
        self._lock_state_text = str(state.lock_state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
        self._bearing.set_lock_status(
            self._lock_state_text,
            bool(state.lock_state_valid),
            sensor_a=state.lock_sensor_a,
            sensor_b=state.lock_sensor_b,
        )
        self._sync_primary_buttons()
        self._refresh_state_highlights()

        if not self._user_touched_target and not self._target_initialized:
            seed = state.actual_deg if state.actual_deg is not None else state.commanded_deg
            if seed is not None:
                self.set_target_deg(float(seed))
                self._target_initialized = True

    def update_live_feedback(self, state: DriveState) -> None:
        connected = not bool(state.comms.stale)
        self._bearing.set_connected(connected)
        if not connected:
            self._last_actual_deg = None
            self._bearing.set_angles(self._preview_commanded_deg if self._preview_commanded_deg is not None else self._last_commanded_deg, None)
            self._set_motion_values(None, None)
            return

        self._last_actual_deg = None if state.actual_deg is None else float(state.actual_deg)
        shown_commanded = self._preview_commanded_deg if self._preview_commanded_deg is not None else self._last_commanded_deg
        self._bearing.set_angles(shown_commanded, self._last_actual_deg)
        velocity = getattr(state, "feedback_velocity_deg_s", getattr(state, "measured_velocity_deg_s", None))
        accel = getattr(state, "feedback_accel_deg_s2", getattr(state, "measured_accel_deg_s2", None))
        self._set_motion_values(velocity, accel)
        self._locked_state = state.locked
        self._lock_state_text = str(state.lock_state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
        self._bearing.set_lock_status(
            self._lock_state_text,
            bool(state.lock_state_valid),
            sensor_a=state.lock_sensor_a,
            sensor_b=state.lock_sensor_b,
        )
        self._refresh_state_highlights()

    def set_tracker_target_deg(self, target_deg: float | None) -> None:
        self._bearing.set_tracker_angle(target_deg)

    def set_preview_target_deg(self, target_deg: float | None) -> None:
        self._preview_commanded_deg = None if target_deg is None else float(target_deg)
        shown_commanded = self._preview_commanded_deg if self._preview_commanded_deg is not None else self._last_commanded_deg
        self._bearing.set_angles(shown_commanded, self._last_actual_deg)

    def set_joystick_state(self, raw_value: float, filtered_value: float, deadband: float) -> None:
        self._bearing.set_joystick_state(raw_value, filtered_value, deadband)

    def _stable_enabled_state(self, observed: bool) -> bool:
        observed = bool(observed)
        if observed == self._display_enabled_state:
            self._pending_enabled_state = None
            self._pending_enabled_since_s = None
            return self._display_enabled_state

        now_s = float(time.monotonic())
        if self._pending_enabled_state != observed:
            self._pending_enabled_state = observed
            self._pending_enabled_since_s = now_s
            return self._display_enabled_state

        if self._pending_enabled_since_s is not None and (now_s - float(self._pending_enabled_since_s)) >= 0.6:
            self._display_enabled_state = observed
            self._pending_enabled_state = None
            self._pending_enabled_since_s = None

        return self._display_enabled_state

    def apply_drive_cfg(self, drive_cfg: DriveSection) -> None:
        self._drive_cfg = drive_cfg
        self._target_min = float(drive_cfg.min_deg)
        self._target_max = float(drive_cfg.max_deg)
        self._bearing.set_range(self._target_min, self._target_max)
        self._lbl_min.setText(_fmt_deg(self._target_min))
        self._lbl_max.setText(_fmt_deg(self._target_max))
        self._slider_target.setRange(0, max(1, int(round((self._target_max - self._target_min) * self._target_scale))))
        self._slider_target.setSingleStep(max(1, int(round(float(drive_cfg.step_deg) * self._target_scale))))
        self._slider_target.setPageStep(max(1, int(round(float(drive_cfg.step_deg) * self._target_scale * 5))))
        self.set_target_deg(self._target_deg)

    def target_deg(self) -> float:
        return float(self._target_deg)

    def set_target_deg(self, deg: float) -> None:
        d = max(self._target_min, min(self._target_max, float(deg)))
        self._target_deg = d
        self._lbl_target.setText(_fmt_deg(self._target_deg))
        try:
            pos = int(round((self._target_deg - self._target_min) * self._target_scale))
        except Exception:
            pos = 0
        pos = max(int(self._slider_target.minimum()), min(int(self._slider_target.maximum()), int(pos)))
        self._updating_target = True
        try:
            self._slider_target.setValue(pos)
        finally:
            self._updating_target = False

    def _on_target_slider(self, v: int) -> None:
        if self._updating_target:
            return
        self._user_touched_target = True
        d = self._target_min + (float(int(v)) / float(self._target_scale))
        self._target_deg = max(self._target_min, min(self._target_max, d))
        self._lbl_target.setText(_fmt_deg(self._target_deg))

    def set_limit_switches(self, limit_min: Optional[bool], limit_max: Optional[bool]) -> None:
        self._bearing.set_limit_switches(limit_min, limit_max)
        self._led_lim_min.set_on(bool(limit_min), color_on="#f1c40f")
        self._led_lim_max.set_on(bool(limit_max), color_on="#f1c40f")

    def bind_button_flash(self, command_name: str) -> None:
        mapping = {
            "ResetDrive": self._btn_reset_main,
            "EStop": self._btn_estop_main,
            "MoveToPositionDeg": self._btn_move,
            "JogFwd": self._btn_jog_p,
            "JogRev": self._btn_jog_m,
        }
        btn = mapping.get(command_name)
        if btn:
            btn.flash_green()

    def _on_move(self) -> None:
        self.command_requested.emit(UiCommand(kind="MOVE", axis=self.axis, target_deg=float(self.target_deg())))

    def _open_advanced_dialog(self) -> None:
        self._advanced_dialog.exec()

    def _sync_primary_buttons(self) -> None:
        self._btn_reset_main.setEnabled(self._command_enabled.get("RESET", True))
        self._btn_estop_main.setEnabled(self._command_enabled.get("ESTOP", True))
        self._apply_primary_style(self._btn_reset_main, False)
        self._btn_estop_main.style().unpolish(self._btn_estop_main)
        self._btn_estop_main.style().polish(self._btn_estop_main)

    def _apply_primary_style(self, button: QPushButton, active: bool) -> None:
        button.setObjectName("ok" if active else "")
        button.style().unpolish(button)
        button.style().polish(button)

    def _refresh_state_highlights(self) -> None:
        self._btn_enable.setObjectName("ok" if self._display_enabled_state else "")
        self._btn_disable.setObjectName("ok" if not self._display_enabled_state else "")
        if self._lock_state_text == "LOCKED":
            self._btn_lock.setObjectName("danger")
            self._btn_unlock.setObjectName("")
        elif self._lock_state_text == "UNLOCKED":
            self._btn_lock.setObjectName("")
            self._btn_unlock.setObjectName("ok")
        elif self._lock_state_text == "INTERMEDIATE":
            self._btn_lock.setObjectName("warn")
            self._btn_unlock.setObjectName("warn")
        else:
            self._btn_lock.setObjectName("")
            self._btn_unlock.setObjectName("")
        for button in (
            self._btn_enable,
            self._btn_disable,
            self._btn_lock,
            self._btn_unlock,
        ):
            button.style().unpolish(button)
            button.style().polish(button)

    def set_command_enabled(self, kind: str, enabled: bool, danger: bool = False) -> None:
        self._command_enabled[str(kind)] = bool(enabled)

        btn_map: dict[str, QPushButton] = {
            "ESTOP": self._btn_estop_main,
            "ENABLE": self._btn_enable,
            "DISABLE": self._btn_disable,
            "HALT": self._btn_halt,
            "RESET": self._btn_reset,
            "HOME": self._btn_home,
            "LOCK": self._btn_lock,
            "UNLOCK": self._btn_unlock,
            "STEP_PLUS": self._btn_step_p,
            "STEP_MINUS": self._btn_step_m,
            "MOVE": self._btn_move,
            "JOG_PLUS": self._btn_jog_p,
            "JOG_MINUS": self._btn_jog_m,
        }
        button = btn_map.get(kind)
        if button is not None:
            button.setEnabled(bool(enabled))
            if danger:
                button.setObjectName("danger")
            elif kind not in ("LOCK", "UNLOCK") and button.objectName() == "danger" and button is not self._btn_estop_main:
                button.setObjectName("")
            button.style().unpolish(button)
            button.style().polish(button)

        self._sync_primary_buttons()

    def _set_motion_values(self, velocity_deg_s: Optional[float], accel_deg_s2: Optional[float]) -> None:
        self._velocity_label.setText(_fmt_motion_value(velocity_deg_s, "deg/s"))
        self._accel_label.setText(_fmt_motion_value(accel_deg_s2, "deg/s^2"))


def _fmt_deg(v: Optional[float]) -> str:
    if v is None:
        return "-"
    return f"{float(v):+.1f}\N{DEGREE SIGN}"


def _make_mono_label(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("mono")
    return label


def _make_metric_title_label(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("mono")
    label.setStyleSheet("color: #7dd3fc; background: transparent;")
    return label


def _make_metric_value_label() -> QLabel:
    label = QLabel("NA")
    label.setObjectName("mono")
    label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
    label.setStyleSheet("color: #e5e7eb; background: transparent; font-weight: 700;")
    return label


def _fmt_motion_value(v: Optional[float], units: str) -> str:
    if v is None:
        return f"NA {units}"
    return f"{float(v):+7.2f} {units}"
