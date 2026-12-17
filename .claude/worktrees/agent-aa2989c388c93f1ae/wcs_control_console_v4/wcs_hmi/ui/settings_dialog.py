"""
@file       settings_dialog.py
@brief      Operator settings dialog for configuring transports, controls, and tracker tuning.
@details    This module defines the non-modal Qt settings dialog used to inspect and
            edit persisted application configuration at runtime. It exposes transport,
            joystick, drive, UI, and tracker IMM settings and emits a summary of what
            changed so the main window can selectively restart or refresh subsystems.
@author
@date
@version
"""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
    QDoubleSpinBox,
    QMessageBox,
)

from wcs_hmi.config import AppConfig
from wcs_hmi.controller.joystick import JoystickController
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.ui.numeric_keypad import install_touch_numeric_input


class SettingsDialog(QDialog):
    """
    @class      SettingsDialog
    @brief      Live-edit configuration dialog for the operator console.
    @details    The dialog owns widgets for every editable configuration section and
                writes changes back into the shared AppConfig instance on Apply. It
                also supports joystick button learning and emits change flags so the
                caller can decide which subsystems must be restarted.
    """
    settings_applied = pyqtSignal(object)  # dict of change flags

    def __init__(self, cfg: AppConfig, structs: TelemetryStructs, joystick: JoystickController) -> None:
        super().__init__()
        self.setWindowTitle("Settings")
        self.setModal(False)
        self._cfg = cfg
        self._structs = structs
        self._joystick = joystick
        self._learn_active = False

        self._joystick.button_pressed.connect(self._on_joystick_button_pressed)

        tabs = QTabWidget()
        tabs.addTab(self._transport_tab(), "Transport")
        tabs.addTab(self._joystick_tab(), "Joystick")
        tabs.addTab(self._joystick_control_tab(), "Joystick Control")
        tabs.addTab(self._tracker_tab(), "Tracker")
        tabs.addTab(self._limits_tab(), "Drive Limits & Motion")
        tabs.addTab(self._ui_tab(), "UI")

        self._btn_apply = QPushButton("Apply")
        self._btn_close = QPushButton("Close")
        self._btn_apply.clicked.connect(self.apply)
        self._btn_close.clicked.connect(self.close)

        btns = QHBoxLayout()
        btns.addStretch(1)
        btns.addWidget(self._btn_apply)
        btns.addWidget(self._btn_close)

        lay = QVBoxLayout()
        lay.addWidget(tabs)
        lay.addLayout(btns)
        self.setLayout(lay)
        self.resize(980, 700)
        self._set_numeric_field_metadata()
        install_touch_numeric_input(self)

    def _transport_tab(self) -> QWidget:
        w = QWidget()
        form = QFormLayout()

        self._group = QLineEdit(self._cfg.transport.group_addr)
        self._port = QSpinBox()
        self._port.setRange(1, 65535)
        self._port.setValue(self._cfg.transport.port)
        self._iface = QLineEdit(self._cfg.transport.iface)
        self._stale = QSpinBox()
        self._stale.setRange(50, 10_000)
        self._stale.setValue(self._cfg.transport.staleness_ms)
        self._recvbuf = QSpinBox()
        self._recvbuf.setRange(8_192, 8_388_608)
        self._recvbuf.setValue(self._cfg.transport.recvbuf_bytes)
        self._drop_stale = QCheckBox("Drop stale")
        self._drop_stale.setChecked(self._cfg.transport.drop_stale)
        self._drop_ooo = QCheckBox("Drop out-of-order")
        self._drop_ooo.setChecked(self._cfg.transport.drop_out_of_order)

        self._telemetry_topics = QLineEdit(",".join(str(v) for v in self._cfg.topics.telemetry_topic_ids))

        self._sim = QCheckBox("Simulated Telemetry Mode (requires restart)")
        self._sim.setChecked(self._cfg.app.simulated_telemetry)

        form.addRow("Multicast group", self._group)
        form.addRow("Port", self._port)
        form.addRow("Interface (optional)", self._iface)
        form.addRow("staleness_ms", self._stale)
        form.addRow("recvbuf_bytes", self._recvbuf)
        form.addRow("", self._drop_stale)
        form.addRow("", self._drop_ooo)
        form.addRow("Telemetry topic_ids", self._telemetry_topics)
        form.addRow("", self._sim)

        grp = QGroupBox("Transport")
        grp.setLayout(form)

        lay = QVBoxLayout()
        lay.addWidget(grp)
        lay.addStretch(1)
        w.setLayout(lay)
        return w

    def _joystick_tab(self) -> QWidget:
        w = QWidget()
        form = QFormLayout()
        self._js_enabled = QCheckBox("Enable joystick")
        self._js_enabled.setChecked(self._cfg.joystick.enabled)
        self._js_type = QComboBox()
        self._js_type.addItems(["APEM", "HID", "MULTICAST_UDP"])
        self._js_type.setCurrentText(str(getattr(self._cfg.joystick, "joystick_type", "APEM") or "APEM").upper())
        self._js_type.currentTextChanged.connect(self._update_joystick_backend_ui)
        self._js_poll = QSpinBox()
        self._js_poll.setRange(5, 200)
        self._js_poll.setValue(self._cfg.joystick.poll_hz)
        self._js_idx = QSpinBox()
        self._js_idx.setRange(0, 8)
        self._js_idx.setValue(self._cfg.joystick.device_index)
        self._js_mc_group = QLineEdit(getattr(self._cfg.joystick, "multicast_group_addr", "239.255.2.2"))
        self._js_mc_port = QSpinBox()
        self._js_mc_port.setRange(1, 65535)
        self._js_mc_port.setValue(int(getattr(self._cfg.joystick, "multicast_port", 50101)))
        self._js_mc_iface = QLineEdit(getattr(self._cfg.joystick, "multicast_iface", ""))
        self._js_mc_stale = QSpinBox()
        self._js_mc_stale.setRange(100, 10000)
        self._js_mc_stale.setValue(int(getattr(self._cfg.joystick, "multicast_staleness_ms", 1000)))

        self._js_pan_axis = QSpinBox()
        self._js_pan_axis.setRange(0, 16)
        self._js_pan_axis.setValue(self._cfg.joystick_pan.axis_index)
        self._js_pan_inv = QCheckBox("Invert")
        self._js_pan_inv.setChecked(self._cfg.joystick_pan.invert)

        self._js_tilt_axis = QSpinBox()
        self._js_tilt_axis.setRange(0, 16)
        self._js_tilt_axis.setValue(self._cfg.joystick_tilt.axis_index)
        self._js_tilt_inv = QCheckBox("Invert")
        self._js_tilt_inv.setChecked(self._cfg.joystick_tilt.invert)

        form.addRow("", self._js_enabled)
        form.addRow("backend", self._js_type)
        form.addRow("poll_hz", self._js_poll)
        form.addRow("device_index", self._js_idx)
        form.addRow("multicast_group_addr", self._js_mc_group)
        form.addRow("multicast_port", self._js_mc_port)
        form.addRow("multicast_iface", self._js_mc_iface)
        form.addRow("multicast_staleness_ms", self._js_mc_stale)
        form.addRow(QLabel("PAN axis index"), self._js_pan_axis)
        form.addRow("", self._js_pan_inv)
        form.addRow(QLabel("TILT axis index"), self._js_tilt_axis)
        form.addRow("", self._js_tilt_inv)

        grp = QGroupBox("Joystick")
        grp.setLayout(form)

        map_box = QGroupBox("Button Mapping (learn + assign)")
        map_form = QFormLayout()
        self._map_btn_idx = QLineEdit("")
        self._map_btn_idx.setReadOnly(True)
        self._map_cmd = QComboBox()
        self._map_cmd.addItems([c.get("name", "") for c in self._structs.accepted_commands() if c.get("name")])
        self._map_axis = QComboBox()
        self._map_axis.addItems(["PAN", "TILT", "BOTH"])
        self._btn_learn = QPushButton("Learn Button")
        self._btn_add = QPushButton("Add/Update Mapping")
        self._btn_learn.clicked.connect(self._start_learn)
        self._btn_add.clicked.connect(self._add_mapping)

        self._mappings = QLineEdit("")
        self._mappings.setReadOnly(True)
        self._refresh_mapping_summary()

        map_form.addRow("Learned index", self._map_btn_idx)
        map_form.addRow("Command", self._map_cmd)
        map_form.addRow("Axis", self._map_axis)
        map_form.addRow("", self._btn_learn)
        map_form.addRow("", self._btn_add)
        map_form.addRow("Current", self._mappings)
        map_box.setLayout(map_form)

        lay = QVBoxLayout()
        lay.addWidget(grp)
        lay.addWidget(map_box)
        lay.addStretch(1)
        w.setLayout(lay)
        self._update_joystick_backend_ui()
        return w

    def _set_numeric_field_metadata(self) -> None:
        self._group.setToolTip("Multicast group")
        self._group.setProperty("touch_input_mode", "ip")
        self._iface.setToolTip("Interface address")
        self._iface.setProperty("touch_input_mode", "ip")
        self._telemetry_topics.setToolTip("Telemetry topic ids")
        self._telemetry_topics.setProperty("touch_input_mode", "numeric_list")
        self._js_mc_group.setToolTip("Joystick multicast group")
        self._js_mc_group.setProperty("touch_input_mode", "ip")
        self._js_mc_iface.setToolTip("Joystick multicast interface")
        self._js_mc_iface.setProperty("touch_input_mode", "ip")
        labels = [
            (self._port, "Port"),
            (self._stale, "Staleness ms"),
            (self._recvbuf, "Receive buffer bytes"),
            (self._js_poll, "Joystick poll hz"),
            (self._js_idx, "Joystick device index"),
            (self._js_mc_port, "Joystick multicast port"),
            (self._js_mc_stale, "Joystick multicast staleness ms"),
            (self._js_pan_axis, "Pan axis index"),
            (self._js_tilt_axis, "Tilt axis index"),
            (self._js_pan_dead, "Pan deadband"),
            (self._js_pan_vel, "Pan joystick velocity"),
            (self._js_pan_acc, "Pan joystick accel"),
            (self._js_pan_dec, "Pan joystick decel"),
            (self._js_tilt_dead, "Tilt deadband"),
            (self._js_tilt_vel, "Tilt joystick velocity"),
            (self._js_tilt_acc, "Tilt joystick accel"),
            (self._js_tilt_dec, "Tilt joystick decel"),
            (self._trk_update_ms, "Tracker update period ms"),
            (self._trk_max_speed_pct, "Tracker max speed"),
            (self._trk_max_accel_pct, "Tracker max accel"),
            (self._trk_arrival_tol_deg, "Tracker target arrival tolerance"),
            (self._trk_deadband_deg, "Tracker target deadband"),
            (self._pan_min, "Pan min degrees"),
            (self._pan_max, "Pan max degrees"),
            (self._pan_step, "Pan step degrees"),
            (self._pan_zero, "Pan zero offset"),
            (self._pan_vel, "Pan velocity"),
            (self._pan_acc, "Pan accel"),
            (self._pan_dec, "Pan decel"),
            (self._pan_home_vel, "Pan home velocity"),
            (self._pan_home_acc, "Pan home accel"),
            (self._tilt_min, "Tilt min degrees"),
            (self._tilt_max, "Tilt max degrees"),
            (self._tilt_step, "Tilt step degrees"),
            (self._tilt_zero, "Tilt zero offset"),
            (self._tilt_vel, "Tilt velocity"),
            (self._tilt_acc, "Tilt accel"),
            (self._tilt_dec, "Tilt decel"),
            (self._tilt_home_vel, "Tilt home velocity"),
            (self._tilt_home_acc, "Tilt home accel"),
            (self._font, "Font point size"),
        ]
        for widget, label in labels:
            widget.setToolTip(label)

    def _joystick_control_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout()
        note = QLabel(
            "Joystick motion uses position control only. Position range still comes from Drive Limits & Motion, "
            "but joystick velocity, acceleration, and deceleration are configured separately per axis here."
        )
        note.setWordWrap(True)
        lay.addWidget(note)
        lay.addWidget(self._build_joystick_axis_control_box("PAN"))
        lay.addWidget(self._build_joystick_axis_control_box("TILT"))
        lay.addStretch(1)
        w.setLayout(lay)
        return w

    def _build_joystick_axis_control_box(self, axis: str) -> QGroupBox:
        is_pan = axis == "PAN"
        pos_cfg = self._cfg.joystick_pan if is_pan else self._cfg.joystick_tilt

        box = QGroupBox(axis)
        pos_form = QFormLayout()
        pos_dead = QDoubleSpinBox()
        pos_dead.setRange(0.0, 0.5)
        pos_dead.setSingleStep(0.01)
        pos_dead.setValue(float(pos_cfg.deadband))
        pos_vel = QDoubleSpinBox()
        pos_vel.setRange(0.1, 10000.0)
        pos_vel.setValue(float(getattr(pos_cfg, "velocity", 10.0)))
        pos_acc = QDoubleSpinBox()
        pos_acc.setRange(0.1, 10000.0)
        pos_acc.setValue(float(getattr(pos_cfg, "accel", 50.0)))
        pos_dec = QDoubleSpinBox()
        pos_dec.setRange(0.1, 10000.0)
        pos_dec.setValue(float(getattr(pos_cfg, "decel", 50.0)))
        pos_form.addRow("Deadband", pos_dead)
        pos_form.addRow("Velocity (deg/s)", pos_vel)
        pos_form.addRow("Acceleration (deg/s^2)", pos_acc)
        pos_form.addRow("Deceleration (deg/s^2)", pos_dec)
        pos_form.addRow("Position range", QLabel("Uses drive min_deg / max_deg from Drive Limits & Motion"))
        box.setLayout(pos_form)

        setattr(self, f"_js_{axis.lower()}_dead", pos_dead)
        setattr(self, f"_js_{axis.lower()}_vel", pos_vel)
        setattr(self, f"_js_{axis.lower()}_acc", pos_acc)
        setattr(self, f"_js_{axis.lower()}_dec", pos_dec)
        return box

    def _limits_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout()

        note = QLabel(
            "Note: velocity/accel/decel are entered in deg/s and deg/s^2. "
            "They are sent to LCS in angular units: velocity in deg/s and accel/decel in deg/s^2."
        )
        note.setWordWrap(True)
        grid.addWidget(note, 1, 0, 1, 2)

        def add_drive(col: int, title: str, drive):
            box = QGroupBox(title)
            form = QFormLayout()
            min_deg = QDoubleSpinBox(); min_deg.setRange(-10000, 10000); min_deg.setValue(drive.min_deg)
            max_deg = QDoubleSpinBox(); max_deg.setRange(-10000, 10000); max_deg.setValue(drive.max_deg)
            step = QDoubleSpinBox(); step.setRange(0.01, 1000); step.setValue(drive.step_deg)
            zero = QDoubleSpinBox(); zero.setRange(-10000, 10000); zero.setDecimals(3); zero.setValue(getattr(drive, "zero_offset_deg", 0.0))
            vel = QDoubleSpinBox(); vel.setRange(0.1, 10000); vel.setValue(drive.velocity)
            acc = QDoubleSpinBox(); acc.setRange(0.1, 10000); acc.setValue(drive.accel)
            dec = QDoubleSpinBox(); dec.setRange(0.1, 10000); dec.setValue(drive.decel)
            form.addRow("min_deg (deg)", min_deg)
            form.addRow("max_deg (deg)", max_deg)
            form.addRow("step_deg (deg)", step)
            form.addRow("zero_offset_deg (deg)", zero)
            form.addRow("velocity (deg/s)", vel)
            form.addRow("accel (deg/s^2)", acc)
            form.addRow("decel (deg/s^2)", dec)
            box.setLayout(form)
            grid.addWidget(box, 0, col)
            return min_deg, max_deg, step, zero, vel, acc, dec

        (
            self._pan_min,
            self._pan_max,
            self._pan_step,
            self._pan_zero,
            self._pan_vel,
            self._pan_acc,
            self._pan_dec,
        ) = add_drive(0, "PAN", self._cfg.drive_pan)
        (
            self._tilt_min,
            self._tilt_max,
            self._tilt_step,
            self._tilt_zero,
            self._tilt_vel,
            self._tilt_acc,
            self._tilt_dec,
        ) = add_drive(1, "TILT", self._cfg.drive_tilt)

        def add_home(col: int, title: str, home_cfg):
            box = QGroupBox(f"{title} Home Motion")
            form = QFormLayout()
            vel = QDoubleSpinBox(); vel.setRange(0.1, 10000); vel.setValue(float(home_cfg.velocity))
            acc = QDoubleSpinBox(); acc.setRange(0.1, 10000); acc.setValue(float(home_cfg.accel))
            form.addRow("velocity (deg/s)", vel)
            form.addRow("accel (deg/s^2)", acc)
            box.setLayout(form)
            grid.addWidget(box, 2, col)
            return vel, acc

        self._pan_home_vel, self._pan_home_acc = add_home(0, "PAN", self._cfg.home_pan)
        self._tilt_home_vel, self._tilt_home_acc = add_home(1, "TILT", self._cfg.home_tilt)

        w.setLayout(grid)
        return w

    def _tracker_tab(self) -> QWidget:
        w = QWidget()
        form = QFormLayout()
        trk = self._cfg.tracker_control

        self._trk_update_ms = QSpinBox()
        self._trk_update_ms.setRange(20, 2000)
        self._trk_update_ms.setSuffix(" ms")
        self._trk_update_ms.setToolTip("Tracker slew update interval in milliseconds. Lower values respond faster but can increase command activity.")
        self._trk_update_ms.setValue(int(trk.update_period_ms))
        self._trk_max_speed_pct = QDoubleSpinBox()
        self._trk_max_speed_pct.setRange(1.0, 100.0)
        self._trk_max_speed_pct.setSuffix(" %")
        self._trk_max_speed_pct.setToolTip("Tracker-commanded speed limit as a percentage of the configured drive speed.")
        self._trk_max_speed_pct.setValue(float(trk.max_speed_pct))
        self._trk_max_accel_pct = QDoubleSpinBox()
        self._trk_max_accel_pct.setRange(1.0, 100.0)
        self._trk_max_accel_pct.setSuffix(" %")
        self._trk_max_accel_pct.setToolTip("Tracker-commanded acceleration and deceleration limit as a percentage of the configured drive limit.")
        self._trk_max_accel_pct.setValue(float(trk.max_accel_pct))
        self._trk_gain_pct = QDoubleSpinBox()
        self._trk_gain_pct.setRange(0.0, 100.0)
        self._trk_gain_pct.setSuffix(" %")
        self._trk_gain_pct.setToolTip("Apply only a fraction of the measured tracker angular error each update.")
        self._trk_gain_pct.setValue(float(getattr(trk, "command_gain_pct", 35.0)))
        self._trk_step_deg = QDoubleSpinBox()
        self._trk_step_deg.setRange(0.001, 5.0)
        self._trk_step_deg.setDecimals(3)
        self._trk_step_deg.setSuffix(" deg")
        self._trk_step_deg.setToolTip("Maximum shaped tracker target change allowed per tracker update.")
        self._trk_step_deg.setValue(float(getattr(trk, "max_position_step_deg", 0.08)))
        self._trk_cmd_delta_deg = QDoubleSpinBox()
        self._trk_cmd_delta_deg.setRange(0.0, 5.0)
        self._trk_cmd_delta_deg.setDecimals(3)
        self._trk_cmd_delta_deg.setSuffix(" deg")
        self._trk_cmd_delta_deg.setToolTip("Do not transmit a new tracker command unless the shaped target moved by at least this amount.")
        self._trk_cmd_delta_deg.setValue(float(getattr(trk, "max_command_delta_deg", 0.03)))
        self._trk_arrival_tol_deg = QDoubleSpinBox()
        self._trk_arrival_tol_deg.setRange(0.01, 10.0)
        self._trk_arrival_tol_deg.setDecimals(3)
        self._trk_arrival_tol_deg.setSuffix(" deg")
        self._trk_arrival_tol_deg.setToolTip("Send the next tracker target only after drive feedback is within this angle of the last tracker target sent.")
        self._trk_arrival_tol_deg.setValue(float(getattr(trk, "target_arrival_tol_deg", 1.0)))
        self._trk_disable_arrival_tol = QCheckBox("Disable arrival tolerance gate")
        self._trk_disable_arrival_tol.setToolTip(
            "Testing only. Keep issuing tracker commands at the configured update period without waiting for the previous target to be reached."
        )
        self._trk_disable_arrival_tol.setChecked(bool(getattr(trk, "disable_arrival_tolerance", False)))
        self._trk_deadband_deg = QDoubleSpinBox()
        self._trk_deadband_deg.setRange(0.0, 5.0)
        self._trk_deadband_deg.setDecimals(3)
        self._trk_deadband_deg.setSuffix(" deg")
        self._trk_deadband_deg.setToolTip("Do not send a tracker slew command when the tracked target is already within this angle of the current drive position.")
        self._trk_deadband_deg.setValue(float(getattr(trk, "target_deadband_deg", 0.15)))
        self._trk_hold_band_deg = QDoubleSpinBox()
        self._trk_hold_band_deg.setRange(0.0, 5.0)
        self._trk_hold_band_deg.setDecimals(3)
        self._trk_hold_band_deg.setSuffix(" deg")
        self._trk_hold_band_deg.setToolTip("Hysteresis band used to suppress chatter and sign flips near tracker center.")
        self._trk_hold_band_deg.setValue(float(getattr(trk, "target_hold_band_deg", 0.25)))
        self._trk_lowpass_alpha = QDoubleSpinBox()
        self._trk_lowpass_alpha.setRange(0.01, 1.0)
        self._trk_lowpass_alpha.setDecimals(2)
        self._trk_lowpass_alpha.setSingleStep(0.01)
        self._trk_lowpass_alpha.setToolTip("Low-pass filter coefficient for tracker angular error. Lower is smoother, higher is more responsive.")
        self._trk_lowpass_alpha.setValue(float(getattr(trk, "lowpass_alpha", 0.20)))
        self._trk_pan_invert = QCheckBox("Invert PAN tracker target")
        self._trk_pan_invert.setToolTip("Apply sign inversion only to tracker-driven PAN slew targets.")
        self._trk_pan_invert.setChecked(bool(getattr(trk, "tracker_pan_invert", False)))
        self._trk_tilt_invert = QCheckBox("Invert TILT tracker target")
        self._trk_tilt_invert.setToolTip("Apply sign inversion only to tracker-driven TILT slew targets.")
        self._trk_tilt_invert.setChecked(bool(getattr(trk, "tracker_tilt_invert", False)))

        form.addRow("Update period (ms)", self._trk_update_ms)
        form.addRow("Max speed (% of drive limit)", self._trk_max_speed_pct)
        form.addRow("Max acceleration (% of drive limit)", self._trk_max_accel_pct)
        form.addRow("Command gain", self._trk_gain_pct)
        form.addRow("Max target step", self._trk_step_deg)
        form.addRow("Min command delta", self._trk_cmd_delta_deg)
        form.addRow("Arrival tolerance", self._trk_arrival_tol_deg)
        form.addRow("", self._trk_disable_arrival_tol)
        form.addRow("Near-target deadband", self._trk_deadband_deg)
        form.addRow("Hold band", self._trk_hold_band_deg)
        form.addRow("Low-pass alpha", self._trk_lowpass_alpha)
        form.addRow("", self._trk_pan_invert)
        form.addRow("", self._trk_tilt_invert)

        note = QLabel(
            "Tracker slewing uses a shaped target integrator driven by tracker angular offsets from multicast. "
            "This panel exposes tracker-only rate limits, deadband/hysteresis, low-pass filtering, and tracker-only invert settings. "
            "Button 6 toggles tracker-based mount slewing at runtime."
        )
        note.setWordWrap(True)

        grp = QGroupBox("Tracker Slew Tuning")
        grp.setLayout(form)
        lay = QVBoxLayout()
        lay.addWidget(note)
        lay.addWidget(grp)
        lay.addStretch(1)
        w.setLayout(lay)
        return w

    def _ui_tab(self) -> QWidget:
        w = QWidget()
        form = QFormLayout()
        self._font = QSpinBox()
        self._font.setRange(10, 40)
        self._font.setValue(self._cfg.ui.font_point_size)
        self._theme = QComboBox()
        self._theme.addItems(["night", "day"])
        self._theme.setCurrentText(self._cfg.ui.theme)
        form.addRow("Font size (pt)", self._font)
        form.addRow("Theme", self._theme)
        grp = QGroupBox("UI")
        grp.setLayout(form)
        lay = QVBoxLayout()
        lay.addWidget(grp)
        lay.addStretch(1)
        w.setLayout(lay)
        return w

    def apply(self) -> None:
        prev_sim = bool(self._cfg.app.simulated_telemetry)
        prev_transport = (
            str(self._cfg.transport.group_addr),
            int(self._cfg.transport.port),
            str(self._cfg.transport.iface),
            int(self._cfg.transport.recvbuf_bytes),
        )
        prev_ui = (int(self._cfg.ui.font_point_size), str(self._cfg.ui.theme))
        prev_js = (
            bool(self._cfg.joystick.enabled),
            str(getattr(self._cfg.joystick, "joystick_type", "APEM") or "APEM").upper(),
            int(self._cfg.joystick.poll_hz),
            int(self._cfg.joystick.device_index),
            str(getattr(self._cfg.joystick, "multicast_group_addr", "")),
            int(getattr(self._cfg.joystick, "multicast_port", 0)),
            str(getattr(self._cfg.joystick, "multicast_iface", "")),
            int(getattr(self._cfg.joystick, "multicast_staleness_ms", 0)),
            float(getattr(self._cfg.joystick_pan, "deadband", 0.0)),
            float(getattr(self._cfg.joystick_pan, "velocity", self._cfg.drive_pan.velocity)),
            float(getattr(self._cfg.joystick_pan, "accel", self._cfg.drive_pan.accel)),
            float(getattr(self._cfg.joystick_pan, "decel", self._cfg.drive_pan.decel)),
            float(getattr(self._cfg.joystick_tilt, "deadband", 0.0)),
            float(getattr(self._cfg.joystick_tilt, "velocity", self._cfg.drive_tilt.velocity)),
            float(getattr(self._cfg.joystick_tilt, "accel", self._cfg.drive_tilt.accel)),
            float(getattr(self._cfg.joystick_tilt, "decel", self._cfg.drive_tilt.decel)),
        )
        prev_drive = (
            float(self._cfg.drive_pan.min_deg),
            float(self._cfg.drive_pan.max_deg),
            float(self._cfg.drive_pan.step_deg),
            float(getattr(self._cfg.drive_pan, "zero_offset_deg", 0.0)),
            float(self._cfg.drive_pan.velocity),
            float(self._cfg.drive_pan.accel),
            float(self._cfg.drive_pan.decel),
            float(self._cfg.home_pan.velocity),
            float(self._cfg.home_pan.accel),
            float(self._cfg.drive_tilt.min_deg),
            float(self._cfg.drive_tilt.max_deg),
            float(self._cfg.drive_tilt.step_deg),
            float(getattr(self._cfg.drive_tilt, "zero_offset_deg", 0.0)),
            float(self._cfg.drive_tilt.velocity),
            float(self._cfg.drive_tilt.accel),
            float(self._cfg.drive_tilt.decel),
            float(self._cfg.home_tilt.velocity),
            float(self._cfg.home_tilt.accel),
        )
        prev_tracker = (
            int(self._cfg.tracker_control.update_period_ms),
            float(self._cfg.tracker_control.max_speed_pct),
            float(self._cfg.tracker_control.max_accel_pct),
            float(getattr(self._cfg.tracker_control, "command_gain_pct", 35.0)),
            float(getattr(self._cfg.tracker_control, "max_position_step_deg", 0.08)),
            float(getattr(self._cfg.tracker_control, "max_command_delta_deg", 0.03)),
            float(getattr(self._cfg.tracker_control, "target_arrival_tol_deg", 1.0)),
            bool(getattr(self._cfg.tracker_control, "disable_arrival_tolerance", False)),
            float(getattr(self._cfg.tracker_control, "target_deadband_deg", 0.15)),
            float(getattr(self._cfg.tracker_control, "target_hold_band_deg", 0.25)),
            float(getattr(self._cfg.tracker_control, "lowpass_alpha", 0.20)),
            bool(getattr(self._cfg.tracker_control, "tracker_pan_invert", False)),
            bool(getattr(self._cfg.tracker_control, "tracker_tilt_invert", False)),
        )

        pan_min = float(self._pan_min.value())
        pan_max = float(self._pan_max.value())
        tilt_min = float(self._tilt_min.value())
        tilt_max = float(self._tilt_max.value())
        invalid_axes: list[str] = []
        if pan_min > pan_max:
            invalid_axes.append(f"PAN min_deg ({pan_min:.3f}) must be <= max_deg ({pan_max:.3f})")
        if tilt_min > tilt_max:
            invalid_axes.append(f"TILT min_deg ({tilt_min:.3f}) must be <= max_deg ({tilt_max:.3f})")
        if invalid_axes:
            QMessageBox.warning(self, "Invalid Drive Limits", "\n".join(invalid_axes))
            return

        candidate = deepcopy(self._cfg)
        self._apply_widget_values(candidate, pan_min=pan_min, pan_max=pan_max, tilt_min=tilt_min, tilt_max=tilt_max)

        transport_restart_required = prev_transport != (
            str(candidate.transport.group_addr),
            int(candidate.transport.port),
            str(candidate.transport.iface),
            int(candidate.transport.recvbuf_bytes),
        )
        ui_changed = prev_ui != (int(candidate.ui.font_point_size), str(candidate.ui.theme))
        joystick_restart_required = prev_js != (
            bool(candidate.joystick.enabled),
            str(getattr(candidate.joystick, "joystick_type", "APEM") or "APEM").upper(),
            int(candidate.joystick.poll_hz),
            int(candidate.joystick.device_index),
            str(getattr(candidate.joystick, "multicast_group_addr", "")),
            int(getattr(candidate.joystick, "multicast_port", 0)),
            str(getattr(candidate.joystick, "multicast_iface", "")),
            int(getattr(candidate.joystick, "multicast_staleness_ms", 0)),
            float(getattr(candidate.joystick_pan, "deadband", 0.0)),
            float(getattr(candidate.joystick_pan, "velocity", candidate.drive_pan.velocity)),
            float(getattr(candidate.joystick_pan, "accel", candidate.drive_pan.accel)),
            float(getattr(candidate.joystick_pan, "decel", candidate.drive_pan.decel)),
            float(getattr(candidate.joystick_tilt, "deadband", 0.0)),
            float(getattr(candidate.joystick_tilt, "velocity", candidate.drive_tilt.velocity)),
            float(getattr(candidate.joystick_tilt, "accel", candidate.drive_tilt.accel)),
            float(getattr(candidate.joystick_tilt, "decel", candidate.drive_tilt.decel)),
        )
        drive_changed = prev_drive != (
            float(candidate.drive_pan.min_deg),
            float(candidate.drive_pan.max_deg),
            float(candidate.drive_pan.step_deg),
            float(getattr(candidate.drive_pan, "zero_offset_deg", 0.0)),
            float(candidate.drive_pan.velocity),
            float(candidate.drive_pan.accel),
            float(candidate.drive_pan.decel),
            float(candidate.home_pan.velocity),
            float(candidate.home_pan.accel),
            float(candidate.drive_tilt.min_deg),
            float(candidate.drive_tilt.max_deg),
            float(candidate.drive_tilt.step_deg),
            float(getattr(candidate.drive_tilt, "zero_offset_deg", 0.0)),
            float(candidate.drive_tilt.velocity),
            float(candidate.drive_tilt.accel),
            float(candidate.drive_tilt.decel),
            float(candidate.home_tilt.velocity),
            float(candidate.home_tilt.accel),
        )
        tracker_changed = prev_tracker != (
            int(candidate.tracker_control.update_period_ms),
            float(candidate.tracker_control.max_speed_pct),
            float(candidate.tracker_control.max_accel_pct),
            float(getattr(candidate.tracker_control, "command_gain_pct", 35.0)),
            float(getattr(candidate.tracker_control, "max_position_step_deg", 0.08)),
            float(getattr(candidate.tracker_control, "max_command_delta_deg", 0.03)),
            float(getattr(candidate.tracker_control, "target_arrival_tol_deg", 1.0)),
            bool(getattr(candidate.tracker_control, "disable_arrival_tolerance", False)),
            float(getattr(candidate.tracker_control, "target_deadband_deg", 0.15)),
            float(getattr(candidate.tracker_control, "target_hold_band_deg", 0.25)),
            float(getattr(candidate.tracker_control, "lowpass_alpha", 0.20)),
            bool(getattr(candidate.tracker_control, "tracker_pan_invert", False)),
            bool(getattr(candidate.tracker_control, "tracker_tilt_invert", False)),
        )
        sim_changed = prev_sim != bool(candidate.app.simulated_telemetry)

        # Persist immediately so joystick tuning survives crashes/restarts (app also saves on clean exit).
        try:
            base_dir = Path(__file__).resolve().parents[2]
            candidate.save(str(base_dir / "config.ini"))
        except Exception as exc:
            QMessageBox.warning(self, "Settings Not Applied", str(exc) or "Failed to save configuration.")
            return

        self._cfg.__dict__.clear()
        self._cfg.__dict__.update(deepcopy(candidate.__dict__))
        self._refresh_mapping_summary()

        self.settings_applied.emit(
            {
                "transport_restart_required": bool(transport_restart_required),
                "ui_changed": bool(ui_changed),
                "joystick_restart_required": bool(joystick_restart_required),
                "drive_changed": bool(drive_changed),
                "tracker_changed": bool(tracker_changed),
                "sim_changed": bool(sim_changed),
                "sim_enabled": bool(candidate.app.simulated_telemetry),
                "config_saved": True,
            }
        )

    def _apply_widget_values(
        self, cfg: AppConfig, *, pan_min: float, pan_max: float, tilt_min: float, tilt_max: float
    ) -> None:
        cfg.transport.group_addr = self._group.text().strip() or cfg.transport.group_addr
        cfg.transport.port = int(self._port.value())
        cfg.transport.iface = self._iface.text().strip()
        cfg.transport.staleness_ms = int(self._stale.value())
        cfg.transport.recvbuf_bytes = int(self._recvbuf.value())
        cfg.transport.drop_stale = bool(self._drop_stale.isChecked())
        cfg.transport.drop_out_of_order = bool(self._drop_ooo.isChecked())
        cfg.app.simulated_telemetry = bool(self._sim.isChecked())

        ids = []
        for p in self._telemetry_topics.text().split(","):
            p = p.strip()
            if not p:
                continue
            try:
                ids.append(int(p, 0))
            except ValueError:
                continue
        if ids:
            cfg.topics.telemetry_topic_ids = ids

        cfg.joystick.enabled = bool(self._js_enabled.isChecked())
        cfg.joystick.joystick_type = self._js_type.currentText().strip().upper() or "APEM"
        cfg.joystick.poll_hz = int(self._js_poll.value())
        cfg.joystick.device_index = int(self._js_idx.value())
        cfg.joystick.multicast_group_addr = self._js_mc_group.text().strip() or "239.255.2.2"
        cfg.joystick.multicast_port = int(self._js_mc_port.value())
        cfg.joystick.multicast_iface = self._js_mc_iface.text().strip()
        cfg.joystick.multicast_staleness_ms = int(self._js_mc_stale.value())
        cfg.joystick_pan.axis_index = int(self._js_pan_axis.value())
        cfg.joystick_pan.invert = bool(self._js_pan_inv.isChecked())
        cfg.joystick_pan.deadband = float(self._js_pan_dead.value())
        cfg.joystick_pan.velocity = float(self._js_pan_vel.value())
        cfg.joystick_pan.accel = float(self._js_pan_acc.value())
        cfg.joystick_pan.decel = float(self._js_pan_dec.value())
        cfg.joystick_tilt.axis_index = int(self._js_tilt_axis.value())
        cfg.joystick_tilt.invert = bool(self._js_tilt_inv.isChecked())
        cfg.joystick_tilt.deadband = float(self._js_tilt_dead.value())
        cfg.joystick_tilt.velocity = float(self._js_tilt_vel.value())
        cfg.joystick_tilt.accel = float(self._js_tilt_acc.value())
        cfg.joystick_tilt.decel = float(self._js_tilt_dec.value())

        cfg.drive_pan.min_deg = pan_min
        cfg.drive_pan.max_deg = pan_max
        cfg.drive_pan.step_deg = float(self._pan_step.value())
        cfg.drive_pan.zero_offset_deg = float(self._pan_zero.value())
        cfg.drive_pan.velocity = float(self._pan_vel.value())
        cfg.drive_pan.accel = float(self._pan_acc.value())
        cfg.drive_pan.decel = float(self._pan_dec.value())
        cfg.home_pan.velocity = float(self._pan_home_vel.value())
        cfg.home_pan.accel = float(self._pan_home_acc.value())

        cfg.drive_tilt.min_deg = tilt_min
        cfg.drive_tilt.max_deg = tilt_max
        cfg.drive_tilt.step_deg = float(self._tilt_step.value())
        cfg.drive_tilt.zero_offset_deg = float(self._tilt_zero.value())
        cfg.drive_tilt.velocity = float(self._tilt_vel.value())
        cfg.drive_tilt.accel = float(self._tilt_acc.value())
        cfg.drive_tilt.decel = float(self._tilt_dec.value())
        cfg.home_tilt.velocity = float(self._tilt_home_vel.value())
        cfg.home_tilt.accel = float(self._tilt_home_acc.value())

        cfg.tracker_control.update_period_ms = int(self._trk_update_ms.value())
        cfg.tracker_control.max_speed_pct = float(self._trk_max_speed_pct.value())
        cfg.tracker_control.max_accel_pct = float(self._trk_max_accel_pct.value())
        cfg.tracker_control.command_gain_pct = float(self._trk_gain_pct.value())
        cfg.tracker_control.max_position_step_deg = float(self._trk_step_deg.value())
        cfg.tracker_control.max_command_delta_deg = float(self._trk_cmd_delta_deg.value())
        cfg.tracker_control.target_arrival_tol_deg = float(self._trk_arrival_tol_deg.value())
        cfg.tracker_control.disable_arrival_tolerance = bool(self._trk_disable_arrival_tol.isChecked())
        cfg.tracker_control.target_deadband_deg = float(self._trk_deadband_deg.value())
        cfg.tracker_control.target_hold_band_deg = float(self._trk_hold_band_deg.value())
        cfg.tracker_control.lowpass_alpha = float(self._trk_lowpass_alpha.value())
        cfg.tracker_control.tracker_pan_invert = bool(self._trk_pan_invert.isChecked())
        cfg.tracker_control.tracker_tilt_invert = bool(self._trk_tilt_invert.isChecked())

        cfg.ui.font_point_size = int(self._font.value())
        cfg.ui.theme = self._theme.currentText()

    def _start_learn(self) -> None:
        self._learn_active = True
        self._map_btn_idx.setText("Press a joystick button…")

    def _on_joystick_button_pressed(self, idx: int) -> None:
        if not self._learn_active:
            return
        self._learn_active = False
        self._map_btn_idx.setText(str(int(idx)))

    def _add_mapping(self) -> None:
        try:
            idx = int(self._map_btn_idx.text().strip(), 0)
        except Exception:
            return
        cmd = self._map_cmd.currentText().strip()
        axis = self._map_axis.currentText().strip().upper()
        if not cmd or axis not in ("PAN", "TILT", "BOTH"):
            return
        self._cfg.joystick_buttons[idx] = f"{cmd}:{axis}"
        self._refresh_mapping_summary()

    def _refresh_mapping_summary(self) -> None:
        if not self._cfg.joystick_buttons:
            self._mappings.setText("(none)")
            return
        parts = [f"{k}={v}" for k, v in sorted(self._cfg.joystick_buttons.items())]
        self._mappings.setText("; ".join(parts))

    def _update_joystick_backend_ui(self) -> None:
        backend = self._js_type.currentText().strip().upper()
        is_hid = backend == "HID"
        is_multicast = backend == "MULTICAST_UDP"
        self._js_idx.setEnabled(is_hid)
        self._js_idx.setToolTip("" if is_hid else "Only HID backend uses pygame device index.")
        self._js_mc_group.setEnabled(is_multicast)
        self._js_mc_port.setEnabled(is_multicast)
        self._js_mc_iface.setEnabled(is_multicast)
        self._js_mc_stale.setEnabled(is_multicast)

