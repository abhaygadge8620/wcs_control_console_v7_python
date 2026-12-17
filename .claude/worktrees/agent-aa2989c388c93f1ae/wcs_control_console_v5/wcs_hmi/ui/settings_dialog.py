"""
@file       settings_dialog.py
@brief      Operator settings dialog for configuring transports, controls, and tracker tuning.
@details    This module defines the non-modal Qt settings dialog used to inspect and
            edit persisted application configuration at runtime. It exposes transport,
            joystick, drive, and UI settings and emits a summary of what changed so
            the main window can selectively restart or refresh subsystems.
@author
@date
@version
"""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

from PyQt6.QtCore import QTimer, pyqtSignal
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
    QScrollArea,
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
        self._live_apply_enabled = False
        self._live_apply_guard = False
        self._live_apply_delay_ms = 150
        self._live_tuning_widgets: list[QWidget] = []
        self._live_apply_timer = QTimer(self)
        self._live_apply_timer.setSingleShot(True)
        self._live_apply_timer.timeout.connect(self._flush_pending_live_apply)

        self._joystick.button_pressed.connect(self._on_joystick_button_pressed)

        tabs = QTabWidget()
        tabs.addTab(self._transport_tab(), "Transport")
        tabs.addTab(self._joystick_tab(), "Joystick")
        tabs.addTab(self._joystick_control_tab(), "Joystick Control")
        tabs.addTab(self._limits_tab(), "Drive Limits & Motion")
        tabs.addTab(self._tracker_tab(), "Tracker")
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
        self.resize(1220, 780)
        self.setMaximumSize(1260, 780)
        self._set_numeric_field_metadata()
        self._wire_live_tuning_controls()
        self._live_apply_enabled = True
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

        self._sim = QCheckBox("Simulated Telemetry Mode")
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
        self._map_cmd.addItems(self._joystick_mapping_command_options())
        self._map_axis = QComboBox()
        self._map_axis.addItems(["PAN", "TILT", "BOTH"])
        self._map_cmd.currentTextChanged.connect(self._sync_joystick_mapping_axis_ui)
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
        self._sync_joystick_mapping_axis_ui(self._map_cmd.currentText())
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
        self._tracker_group.setToolTip("Tracker multicast group")
        self._tracker_group.setProperty("touch_input_mode", "ip")
        self._tracker_iface.setToolTip("Tracker multicast interface")
        self._tracker_iface.setProperty("touch_input_mode", "ip")
        labels = [
            (self._port, "Port"),
            (self._stale, "Staleness ms"),
            (self._recvbuf, "Receive buffer bytes"),
            (self._js_poll, "Joystick poll hz"),
            (self._js_idx, "Joystick device index"),
            (self._js_mc_port, "Joystick multicast port"),
            (self._js_mc_stale, "Joystick multicast staleness ms"),
            (self._tracker_port, "Tracker multicast port"),
            (self._tracker_stale, "Tracker multicast staleness ms"),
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
            (self._trk_dead_pan, "Tracker pan deadband"),
            (self._trk_dead_tilt, "Tracker tilt deadband"),
            (self._trk_release_pan, "Tracker pan release deadband"),
            (self._trk_release_tilt, "Tracker tilt release deadband"),
            (self._trk_min_cmd_delta, "Tracker min command delta"),
            (self._trk_min_fb_delta, "Tracker min feedback delta"),
            (self._trk_feedback_timeout, "Tracker feedback timeout"),
            (self._trk_max_step_pan, "Tracker pan max step"),
            (self._trk_max_step_tilt, "Tracker tilt max step"),
            (self._trk_max_rate_pan, "Tracker pan max rate"),
            (self._trk_max_rate_tilt, "Tracker tilt max rate"),
            (self._trk_ff_pan, "Tracker pan feed-forward gain"),
            (self._trk_ff_tilt, "Tracker tilt feed-forward gain"),
            (self._trk_vel_alpha, "Tracker velocity filter alpha"),
            (self._trk_err_alpha, "Tracker error filter alpha"),
            (self._trk_lookahead_ms, "Tracker lookahead ms"),
            (self._tracking_pan_error_sign, "Tracking pan error sign"),
            (self._tracking_tilt_error_sign, "Tracking tilt error sign"),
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
            "Note: velocity/accel/decel are entered in deg/s and deg/s^2 and are sent unchanged."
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
        lay = QVBoxLayout()
        note = QLabel(
            "These controls tune the live tracking controller. Changes hot-apply after a short idle delay, "
            "persist to config.ini, and reset accumulated estimator/integral/trajectory state so each change "
            "starts from a clean controller state."
        )
        note.setWordWrap(True)
        lay.addWidget(note)

        def add_float(value: float, *, minimum: float, maximum: float, step: float = 0.01) -> QDoubleSpinBox:
            spin = QDoubleSpinBox()
            spin.setRange(minimum, maximum)
            spin.setDecimals(3)
            spin.setSingleStep(step)
            spin.setValue(float(value))
            return spin

        def add_int(value: int, *, minimum: int, maximum: int, step: int = 1) -> QSpinBox:
            spin = QSpinBox()
            spin.setRange(minimum, maximum)
            spin.setSingleStep(step)
            spin.setValue(int(value))
            return spin

        tracker_transport = self._cfg.tracker_telemetry
        self._tracker_enabled = QCheckBox("Enable tracker telemetry")
        self._tracker_enabled.setChecked(bool(tracker_transport.enabled))
        self._tracker_group = QLineEdit(str(tracker_transport.group_addr))
        self._tracker_port = add_int(int(tracker_transport.port), minimum=1, maximum=65535)
        self._tracker_iface = QLineEdit(str(tracker_transport.iface))
        self._tracker_loopback = QCheckBox("Enable multicast loopback")
        self._tracker_loopback.setChecked(bool(tracker_transport.loopback))
        self._tracker_stale = add_int(int(tracker_transport.staleness_ms), minimum=1, maximum=60_000)
        telemetry_group = self._make_form_group(
            "Tracker Telemetry",
            [
                ("", self._tracker_enabled),
                ("Multicast group", self._tracker_group),
                ("Port", self._tracker_port),
                ("Interface (optional)", self._tracker_iface),
                ("", self._tracker_loopback),
                ("Staleness timeout (ms)", self._tracker_stale),
            ],
        )

        input_cfg = self._cfg.tracking_input
        self._tracking_input_is_angular_error = QCheckBox("Input is angular error in degrees")
        self._tracking_input_is_angular_error.setChecked(bool(input_cfg.input_is_angular_error_deg))
        self._tracking_require_tracker_timestamp = QCheckBox("Require tracker timestamps")
        self._tracking_require_tracker_timestamp.setChecked(bool(input_cfg.require_tracker_timestamp))
        self._tracking_require_mount_feedback = QCheckBox("Require mount feedback")
        self._tracking_require_mount_feedback.setChecked(bool(input_cfg.require_mount_feedback))
        self._tracking_stale_tracker_timeout = add_float(
            float(input_cfg.stale_tracker_timeout_sec), minimum=0.01, maximum=10.0, step=0.01
        )
        self._tracking_stale_feedback_timeout = add_float(
            float(input_cfg.stale_feedback_timeout_sec), minimum=0.01, maximum=10.0, step=0.01
        )
        self._tracking_max_usable_error = add_float(
            float(input_cfg.max_usable_camera_error_deg), minimum=0.0, maximum=180.0, step=0.1
        )
        self._tracking_pan_error_sign = add_float(
            float(input_cfg.pan_error_sign), minimum=-10.0, maximum=10.0, step=0.1
        )
        self._tracking_tilt_error_sign = add_float(
            float(input_cfg.tilt_error_sign), minimum=-10.0, maximum=10.0, step=0.1
        )
        input_group = self._make_form_group(
            "Tracking Input Gates",
            [
                ("", self._tracking_input_is_angular_error),
                ("", self._tracking_require_tracker_timestamp),
                ("", self._tracking_require_mount_feedback),
                ("Tracker stale timeout (s)", self._tracking_stale_tracker_timeout),
                ("Feedback stale timeout (s)", self._tracking_stale_feedback_timeout),
                ("Max usable camera error (deg)", self._tracking_max_usable_error),
                ("PAN error sign", self._tracking_pan_error_sign),
                ("TILT error sign", self._tracking_tilt_error_sign),
            ],
        )

        est = self._cfg.tracking_estimator
        self._tracking_filter_type = QComboBox()
        self._tracking_filter_type.addItems(["alpha_beta_gamma"])
        self._tracking_filter_type.setCurrentText(str(est.filter_type))
        self._tracking_alpha_pan = add_float(float(est.alpha_pan), minimum=0.0, maximum=1.0, step=0.01)
        self._tracking_beta_pan = add_float(float(est.beta_pan), minimum=0.0, maximum=2.0, step=0.01)
        self._tracking_gamma_pan = add_float(float(est.gamma_pan), minimum=0.0, maximum=2.0, step=0.001)
        self._tracking_alpha_tilt = add_float(float(est.alpha_tilt), minimum=0.0, maximum=1.0, step=0.01)
        self._tracking_beta_tilt = add_float(float(est.beta_tilt), minimum=0.0, maximum=2.0, step=0.01)
        self._tracking_gamma_tilt = add_float(float(est.gamma_tilt), minimum=0.0, maximum=2.0, step=0.001)
        self._tracking_estimator_max_dt = add_float(float(est.max_dt_sec), minimum=0.01, maximum=2.0, step=0.01)
        self._tracking_estimator_min_dt = add_float(float(est.min_dt_sec), minimum=0.001, maximum=1.0, step=0.001)
        self._tracking_measurement_jump = add_float(
            float(est.measurement_jump_reject_deg), minimum=0.0, maximum=90.0, step=0.1
        )
        estimator_group = self._make_form_group(
            "LOS Estimator",
            [
                ("Filter type", self._tracking_filter_type),
                ("PAN alpha", self._tracking_alpha_pan),
                ("PAN beta", self._tracking_beta_pan),
                ("PAN gamma", self._tracking_gamma_pan),
                ("TILT alpha", self._tracking_alpha_tilt),
                ("TILT beta", self._tracking_beta_tilt),
                ("TILT gamma", self._tracking_gamma_tilt),
                ("Estimator max dt (s)", self._tracking_estimator_max_dt),
                ("Estimator min dt (s)", self._tracking_estimator_min_dt),
                ("Measurement jump reject (deg)", self._tracking_measurement_jump),
            ],
        )

        latency = self._cfg.tracking_latency
        self._tracking_upstream_latency = add_float(
            float(latency.upstream_tracker_latency_sec), minimum=0.0, maximum=2.0, step=0.005
        )
        self._tracking_processing_latency = add_float(
            float(latency.processing_latency_sec), minimum=0.0, maximum=2.0, step=0.001
        )
        self._tracking_filter_latency = add_float(
            float(latency.tracker_filter_latency_sec), minimum=0.0, maximum=2.0, step=0.001
        )
        self._tracking_command_latency = add_float(
            float(latency.command_transport_latency_sec), minimum=0.0, maximum=2.0, step=0.001
        )
        self._tracking_drive_latency = add_float(
            float(latency.drive_response_latency_sec), minimum=0.0, maximum=2.0, step=0.001
        )
        self._tracking_min_lead_scale = add_float(float(latency.min_lead_scale), minimum=0.0, maximum=1.0, step=0.01)
        self._tracking_full_lead_error = add_float(
            float(latency.full_lead_error_deg), minimum=0.1, maximum=30.0, step=0.1
        )
        self._tracking_closing_lead_scale = add_float(
            float(latency.closing_lead_scale), minimum=0.0, maximum=1.0, step=0.01
        )
        latency_group = self._make_form_group(
            "Latency And Lead",
            [
                ("Upstream tracker latency (s)", self._tracking_upstream_latency),
                ("Processing latency (s)", self._tracking_processing_latency),
                ("Tracker filter latency (s)", self._tracking_filter_latency),
                ("Command transport latency (s)", self._tracking_command_latency),
                ("Drive response latency (s)", self._tracking_drive_latency),
                ("Minimum lead scale", self._tracking_min_lead_scale),
                ("Full lead error (deg)", self._tracking_full_lead_error),
                ("Closing lead scale", self._tracking_closing_lead_scale),
            ],
        )

        outer = self._cfg.tracking_outer_loop
        self._tracking_kp_pan = add_float(float(outer.kp_pan), minimum=0.0, maximum=20.0, step=0.01)
        self._tracking_kd_pan = add_float(float(outer.kd_pan), minimum=0.0, maximum=20.0, step=0.01)
        self._tracking_ki_pan = add_float(float(outer.ki_pan), minimum=0.0, maximum=20.0, step=0.001)
        self._tracking_kp_tilt = add_float(float(outer.kp_tilt), minimum=0.0, maximum=20.0, step=0.01)
        self._tracking_kd_tilt = add_float(float(outer.kd_tilt), minimum=0.0, maximum=20.0, step=0.01)
        self._tracking_ki_tilt = add_float(float(outer.ki_tilt), minimum=0.0, maximum=20.0, step=0.001)
        self._tracking_ff_rate_scale_pan = add_float(
            float(outer.ff_rate_scale_pan), minimum=0.0, maximum=2.0, step=0.01
        )
        self._tracking_ff_rate_scale_tilt = add_float(
            float(outer.ff_rate_scale_tilt), minimum=0.0, maximum=2.0, step=0.01
        )
        self._tracking_closing_ff_rate_scale = add_float(
            float(outer.closing_ff_rate_scale), minimum=0.0, maximum=2.0, step=0.01
        )
        self._tracking_reversal_ff_rate_scale = add_float(
            float(outer.reversal_ff_rate_scale), minimum=0.0, maximum=2.0, step=0.01
        )
        self._tracking_integral_limit = add_float(
            float(outer.integral_limit_deg), minimum=0.0, maximum=30.0, step=0.1
        )
        self._tracking_disable_integral_on_saturation = QCheckBox("Drop integral when trajectory saturates")
        self._tracking_disable_integral_on_saturation.setChecked(bool(outer.disable_integral_on_saturation))
        outer_group = self._make_form_group(
            "Outer Loop",
            [
                ("PAN kp", self._tracking_kp_pan),
                ("PAN kd", self._tracking_kd_pan),
                ("PAN ki", self._tracking_ki_pan),
                ("TILT kp", self._tracking_kp_tilt),
                ("TILT kd", self._tracking_kd_tilt),
                ("TILT ki", self._tracking_ki_tilt),
                ("PAN feed-forward rate scale", self._tracking_ff_rate_scale_pan),
                ("TILT feed-forward rate scale", self._tracking_ff_rate_scale_tilt),
                ("Closing feed-forward scale", self._tracking_closing_ff_rate_scale),
                ("Reversal feed-forward scale", self._tracking_reversal_ff_rate_scale),
                ("Integral limit (deg)", self._tracking_integral_limit),
                ("", self._tracking_disable_integral_on_saturation),
            ],
        )

        traj = self._cfg.tracking_trajectory
        self._tracking_max_pan_rate = add_float(float(traj.max_pan_rate_deg_s), minimum=0.01, maximum=1000.0, step=0.1)
        self._tracking_max_pan_accel = add_float(
            float(traj.max_pan_accel_deg_s2), minimum=0.01, maximum=5000.0, step=0.1
        )
        self._tracking_max_pan_jerk = add_float(
            float(traj.max_pan_jerk_deg_s3), minimum=0.01, maximum=20000.0, step=1.0
        )
        self._tracking_max_tilt_rate = add_float(float(traj.max_tilt_rate_deg_s), minimum=0.01, maximum=1000.0, step=0.1)
        self._tracking_max_tilt_accel = add_float(
            float(traj.max_tilt_accel_deg_s2), minimum=0.01, maximum=5000.0, step=0.1
        )
        self._tracking_max_tilt_jerk = add_float(
            float(traj.max_tilt_jerk_deg_s3), minimum=0.01, maximum=20000.0, step=1.0
        )
        self._tracking_max_following_error = add_float(
            float(traj.max_following_error_deg), minimum=0.01, maximum=30.0, step=0.1
        )
        self._tracking_command_period = add_float(
            float(traj.command_period_sec), minimum=0.001, maximum=1.0, step=0.001
        )
        trajectory_group = self._make_form_group(
            "Trajectory Limits",
            [
                ("Max PAN rate (deg/s)", self._tracking_max_pan_rate),
                ("Max PAN accel (deg/s^2)", self._tracking_max_pan_accel),
                ("Max PAN jerk (deg/s^3)", self._tracking_max_pan_jerk),
                ("Max TILT rate (deg/s)", self._tracking_max_tilt_rate),
                ("Max TILT accel (deg/s^2)", self._tracking_max_tilt_accel),
                ("Max TILT jerk (deg/s^3)", self._tracking_max_tilt_jerk),
                ("Max following error (deg)", self._tracking_max_following_error),
                ("Command period (s)", self._tracking_command_period),
            ],
        )

        friction = self._cfg.tracking_friction
        self._tracking_friction_enabled = QCheckBox("Enable friction compensation")
        self._tracking_friction_enabled.setChecked(bool(friction.enable_friction_compensation))
        self._tracking_friction_pan_bias = add_float(
            float(friction.pan_friction_rate_bias_deg_s), minimum=0.0, maximum=20.0, step=0.01
        )
        self._tracking_friction_tilt_bias = add_float(
            float(friction.tilt_friction_rate_bias_deg_s), minimum=0.0, maximum=20.0, step=0.01
        )
        self._tracking_friction_threshold = add_float(
            float(friction.friction_enable_threshold_deg_s), minimum=0.0, maximum=20.0, step=0.01
        )
        self._tracking_friction_hysteresis = add_float(
            float(friction.friction_hysteresis_deg_s), minimum=0.0, maximum=20.0, step=0.01
        )
        friction_group = self._make_form_group(
            "Low Speed Friction Compensation",
            [
                ("", self._tracking_friction_enabled),
                ("PAN friction bias (deg/s)", self._tracking_friction_pan_bias),
                ("TILT friction bias (deg/s)", self._tracking_friction_tilt_bias),
                ("Enable threshold (deg/s)", self._tracking_friction_threshold),
                ("Hysteresis band (deg/s)", self._tracking_friction_hysteresis),
            ],
        )

        loss = self._cfg.tracking_loss
        self._tracking_confidence_min = add_float(float(loss.confidence_min), minimum=0.0, maximum=1.0, step=0.01)
        self._tracking_prediction_hold = add_float(
            float(loss.prediction_hold_time_sec), minimum=0.0, maximum=10.0, step=0.01
        )
        self._tracking_lost_rate_decay = add_float(
            float(loss.lost_rate_decay_time_sec), minimum=0.01, maximum=20.0, step=0.01
        )
        self._tracking_reacquire_blend = add_float(
            float(loss.reacquire_blend_time_sec), minimum=0.0, maximum=10.0, step=0.01
        )
        self._tracking_divergence_error = add_float(
            float(loss.divergence_error_deg), minimum=0.0, maximum=90.0, step=0.1
        )
        self._tracking_divergence_growth = add_float(
            float(loss.divergence_growth_deg), minimum=0.0, maximum=30.0, step=0.01
        )
        self._tracking_divergence_cycles = add_int(int(loss.divergence_cycles), minimum=1, maximum=100)
        loss_group = self._make_form_group(
            "Loss And Divergence Handling",
            [
                ("Minimum confidence", self._tracking_confidence_min),
                ("Prediction hold time (s)", self._tracking_prediction_hold),
                ("Lost-rate decay time (s)", self._tracking_lost_rate_decay),
                ("Reacquire blend time (s)", self._tracking_reacquire_blend),
                ("Divergence error threshold (deg)", self._tracking_divergence_error),
                ("Divergence growth threshold (deg)", self._tracking_divergence_growth),
                ("Divergence cycles", self._tracking_divergence_cycles),
            ],
        )

        cfg = self._cfg.tracker_control
        self._trk_dead_pan = add_float(float(cfg.deadband_pan_deg), minimum=0.0, maximum=100.0)
        self._trk_dead_tilt = add_float(float(cfg.deadband_tilt_deg), minimum=0.0, maximum=100.0)
        self._trk_release_pan = add_float(float(cfg.release_deadband_pan_deg), minimum=0.0, maximum=100.0)
        self._trk_release_tilt = add_float(float(cfg.release_deadband_tilt_deg), minimum=0.0, maximum=100.0)
        self._trk_min_cmd_delta = add_float(float(cfg.min_command_delta_deg), minimum=0.0, maximum=100.0)
        self._trk_min_fb_delta = add_float(float(cfg.min_feedback_delta_deg), minimum=0.0, maximum=100.0)
        self._trk_feedback_timeout = add_int(int(cfg.feedback_timeout_ms), minimum=0, maximum=10_000)
        self._trk_max_step_pan = add_float(float(cfg.max_step_pan_deg), minimum=0.01, maximum=360.0)
        self._trk_max_step_tilt = add_float(float(cfg.max_step_tilt_deg), minimum=0.01, maximum=360.0)
        self._trk_max_rate_pan = add_float(float(cfg.max_rate_pan_deg_s), minimum=0.01, maximum=1000.0)
        self._trk_max_rate_tilt = add_float(float(cfg.max_rate_tilt_deg_s), minimum=0.01, maximum=1000.0)
        self._trk_ff_pan = add_float(float(cfg.ff_gain_pan), minimum=0.0, maximum=10.0)
        self._trk_ff_tilt = add_float(float(cfg.ff_gain_tilt), minimum=0.0, maximum=10.0)
        self._trk_vel_alpha = add_float(float(cfg.velocity_filter_alpha), minimum=0.0, maximum=1.0)
        self._trk_err_alpha = add_float(float(cfg.error_filter_alpha), minimum=0.0, maximum=1.0)
        self._trk_lookahead_ms = add_int(int(cfg.prediction_lookahead_ms), minimum=0, maximum=5_000)
        self._trk_require_fb_advance = QCheckBox("Require fresh drive feedback before next target")
        self._trk_require_fb_advance.setChecked(bool(cfg.require_feedback_advance))
        legacy_group = self._make_form_group(
            "Legacy Tracker Service",
            [
                ("PAN deadband (deg)", self._trk_dead_pan),
                ("TILT deadband (deg)", self._trk_dead_tilt),
                ("PAN release deadband (deg)", self._trk_release_pan),
                ("TILT release deadband (deg)", self._trk_release_tilt),
                ("Min command delta (deg)", self._trk_min_cmd_delta),
                ("Min feedback delta (deg)", self._trk_min_fb_delta),
                ("Feedback timeout (ms)", self._trk_feedback_timeout),
                ("PAN max step (deg)", self._trk_max_step_pan),
                ("TILT max step (deg)", self._trk_max_step_tilt),
                ("PAN max rate (deg/s)", self._trk_max_rate_pan),
                ("TILT max rate (deg/s)", self._trk_max_rate_tilt),
                ("PAN feed-forward gain", self._trk_ff_pan),
                ("TILT feed-forward gain", self._trk_ff_tilt),
                ("Velocity filter alpha", self._trk_vel_alpha),
                ("Error filter alpha", self._trk_err_alpha),
                ("Prediction lookahead (ms)", self._trk_lookahead_ms),
                ("", self._trk_require_fb_advance),
            ],
        )

        tracker_tabs = QTabWidget()
        tracker_tabs.addTab(self._make_scroll_page([telemetry_group]), "Telemetry")
        tracker_tabs.addTab(self._make_scroll_page([input_group]), "Input")
        tracker_tabs.addTab(self._make_scroll_page([estimator_group]), "Estimator")
        tracker_tabs.addTab(self._make_scroll_page([latency_group]), "Latency")
        tracker_tabs.addTab(self._make_scroll_page([outer_group]), "Outer Loop")
        tracker_tabs.addTab(self._make_scroll_page([trajectory_group]), "Trajectory")
        tracker_tabs.addTab(self._make_scroll_page([friction_group]), "Friction")
        tracker_tabs.addTab(self._make_scroll_page([loss_group]), "Loss")
        tracker_tabs.addTab(self._make_scroll_page([legacy_group]), "Legacy")
        lay.addWidget(tracker_tabs, 1)
        w.setLayout(lay)
        self._set_tracker_tooltips()
        return w

    def _make_form_group(self, title: str, rows: list[tuple[str, QWidget]]) -> QGroupBox:
        grp = QGroupBox(title)
        form = QFormLayout()
        for label, widget in rows:
            form.addRow(label, widget)
        grp.setLayout(form)
        return grp

    def _make_scroll_page(self, groups: list[QWidget]) -> QWidget:
        content = QWidget()
        body = QVBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(10)
        for group in groups:
            body.addWidget(group)
        body.addStretch(1)
        content.setLayout(body)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        scroll.setWidget(content)

        page = QWidget()
        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(scroll)
        page.setLayout(layout)
        return page

    def _set_tracker_tooltips(self) -> None:
        tooltips = {
            self._tracker_enabled: (
                "Enable or disable the tracker telemetry receiver. Disable it when you want the tracker stack present but "
                "quiet during bench work."
            ),
            self._tracker_group: "Multicast group used for tracker telemetry packets.",
            self._tracker_port: "UDP port used for tracker telemetry packets.",
            self._tracker_iface: "Optional local interface/IP for tracker multicast join.",
            self._tracker_loopback: "Receive this host's multicast tracker traffic as well as remote traffic.",
            self._tracker_stale: "Tracker telemetry is treated as stale after this many milliseconds.",
            self._tracking_input_is_angular_error: (
                "Interpret incoming tracker offsets as already converted angular error in degrees."
            ),
            self._tracking_require_tracker_timestamp: (
                "Reject tracker data that does not carry a timestamp. Useful when stale ordering is a real problem."
            ),
            self._tracking_require_mount_feedback: (
                "Block tracking updates unless mount feedback is present. Safer, but it can halt tracking during telemetry outages."
            ),
            self._tracking_stale_tracker_timeout: (
                "Maximum age of tracker data before the controller treats the target as stale. Lower values make the "
                "system safer and less likely to chase old detections, but can cause frequent hold transitions on a slow link."
            ),
            self._tracking_stale_feedback_timeout: (
                "Maximum age of mount feedback before control updates are blocked. Lower values prevent command buildup on "
                "stale telemetry, but can pause tracking if encoder packets arrive irregularly."
            ),
            self._tracking_max_usable_error: (
                "Reject tracker measurements beyond this camera error. Use it to stop wild slews from bad detections. "
                "Set to zero to disable the guard; set too low and valid off-center targets will be ignored."
            ),
            self._tracking_pan_error_sign: "Sign correction applied to tracker PAN error before the controller uses it.",
            self._tracking_tilt_error_sign: "Sign correction applied to tracker TILT error before the controller uses it.",
            self._tracking_filter_type: "Estimator implementation used for live tracking. The current runtime expects alpha_beta_gamma.",
            self._tracking_alpha_pan: (
                "PAN position trust in the LOS estimator. Higher alpha follows measured target angle faster, "
                "but passes more noise and can excite oscillation at low speed."
            ),
            self._tracking_beta_pan: (
                "PAN velocity correction gain in the LOS estimator. Higher beta improves response to real motion, "
                "but increases rate estimate noise and can make feed-forward too aggressive."
            ),
            self._tracking_gamma_pan: (
                "PAN acceleration correction gain in the LOS estimator. Higher gamma improves anticipation on fast maneuvers, "
                "but makes the estimate sensitive to jitter and sign flips."
            ),
            self._tracking_alpha_tilt: (
                "TILT position trust in the LOS estimator. Raise it for a sluggish vertical response; lower it if tilt is noisy or hunts."
            ),
            self._tracking_beta_tilt: (
                "TILT velocity correction gain. Higher values tighten response to vertical motion, but can amplify telemetry noise."
            ),
            self._tracking_gamma_tilt: (
                "TILT acceleration correction gain. Useful for fast pitch motion, but too much causes twitchy lead and overshoot."
            ),
            self._tracking_estimator_max_dt: (
                "Largest estimator time step accepted before prediction is clamped. This limits damage from delayed packets; "
                "too small can under-predict during real dropouts."
            ),
            self._tracking_estimator_min_dt: (
                "Smallest estimator time step used in calculations. Raises numerical damping when packets arrive very quickly; "
                "too large can overdamp the estimate."
            ),
            self._tracking_measurement_jump: (
                "Reject a tracker LOS measurement that jumps farther than this in one update. Increase it if real targets jump "
                "between frames; decrease it if false detections trigger sudden lurches."
            ),
            self._tracking_upstream_latency: (
                "Estimated delay from image capture to tracker message creation. Increase it if the mount consistently trails moving targets."
            ),
            self._tracking_processing_latency: (
                "Internal processing delay between telemetry receipt and command generation. Raise it if software-side lag is visible."
            ),
            self._tracking_filter_latency: (
                "Extra delay introduced by tracker-side filtering. Larger values add more lead compensation; too large causes overshoot."
            ),
            self._tracking_command_latency: (
                "Estimated delay to transport a command to the drive. Increase it if the drive responds late to each update."
            ),
            self._tracking_drive_latency: (
                "Estimated drive reaction lag after receiving a command. This is often the dominant term on crude mechanics."
            ),
            self._tracking_min_lead_scale: (
                "Minimum fraction of configured latency lead to keep even near center. Higher values reduce lag, "
                "but can create rubber-banding when the target is already settling."
            ),
            self._tracking_full_lead_error: (
                "Camera error at which full latency lead is applied. Lower values make lead engage sooner; "
                "higher values keep near-center behavior calmer."
            ),
            self._tracking_closing_lead_scale: (
                "Lead reduction factor when the target is already moving back toward center. Lower values improve settling and reduce overshoot."
            ),
            self._tracking_kp_pan: (
                "PAN proportional gain from predicted LOS error to commanded rate. Raise it for faster centering; "
                "lower it if the mount oscillates or chatters."
            ),
            self._tracking_kd_pan: (
                "PAN damping gain from rate error. Increase it to resist overshoot and oscillation; too high makes response sluggish."
            ),
            self._tracking_ki_pan: (
                "PAN integral gain to remove steady-state bias. Useful against friction or persistent offset, "
                "but too high causes slow hunting and windup."
            ),
            self._tracking_kp_tilt: (
                "TILT proportional gain. Raise it if vertical error clears too slowly; lower it if the tilt axis rings."
            ),
            self._tracking_kd_tilt: (
                "TILT damping gain. More damping improves settle quality; too much will make the axis feel sticky."
            ),
            self._tracking_ki_tilt: (
                "TILT integral gain. Use cautiously on a noisy or gravity-loaded axis because it can accumulate and then release."
            ),
            self._tracking_ff_rate_scale_pan: (
                "Base PAN feed-forward share of estimated target rate. Higher values reduce lag on moving targets, "
                "but can overdrive a noisy estimate."
            ),
            self._tracking_ff_rate_scale_tilt: (
                "Base TILT feed-forward share of estimated target rate. Increase if tilt lags real motion; decrease if tilt jitters."
            ),
            self._tracking_closing_ff_rate_scale: (
                "Feed-forward reduction while the target is already closing toward center. Lower values reduce overshoot at the end of a move."
            ),
            self._tracking_reversal_ff_rate_scale: (
                "Feed-forward reduction when the estimate hints at a reversal. Lower values make direction changes safer and less snappy."
            ),
            self._tracking_integral_limit: (
                "Maximum stored integral correction in degrees of equivalent error. Lower values limit windup; "
                "higher values better overcome persistent friction or bias."
            ),
            self._tracking_disable_integral_on_saturation: (
                "Discard integral accumulation when the trajectory limiter saturates. Usually safer on crude mechanics because "
                "it prevents hidden bias from releasing after a catch-up phase."
            ),
            self._tracking_max_pan_rate: (
                "Hard PAN rate limit inside the trajectory generator. Lower it to calm oscillation and visible aggression; "
                "raise it only when the mount still lags legitimate target motion."
            ),
            self._tracking_max_pan_accel: (
                "Hard PAN acceleration limit. Lower values smooth the drive and reduce kick against backlash; "
                "higher values improve catch-up but can excite structure and overshoot."
            ),
            self._tracking_max_pan_jerk: (
                "Hard PAN jerk limit. Lower it for gentler starts and reversals on crude mounts; higher values make command changes sharper."
            ),
            self._tracking_max_tilt_rate: (
                "Hard TILT rate limit. Keep it lower than PAN if the vertical axis is weaker or more prone to overshoot."
            ),
            self._tracking_max_tilt_accel: (
                "Hard TILT acceleration limit. Lower values help a sticky or backdriven tilt axis settle cleanly."
            ),
            self._tracking_max_tilt_jerk: (
                "Hard TILT jerk limit. This is often useful for reducing low-speed twitch near center on a rough tilt mechanism."
            ),
            self._tracking_max_following_error: (
                "Maximum allowed gap between commanded and measured mount position in the internal trajectory state. "
                "Lower values prevent internal command runaway; higher values allow more catch-up authority."
            ),
            self._tracking_command_period: (
                "Nominal controller update period used for trajectory shaping. Shorter periods can improve smoothness, "
                "but only if telemetry and command transport actually support them."
            ),
            self._tracking_friction_enabled: (
                "Enable low-speed bias to break static friction. Use this when the mount sticks near zero and then releases in bursts."
            ),
            self._tracking_friction_pan_bias: (
                "Extra PAN rate bias applied at low speed to overcome stiction. Increase until crawl motion becomes continuous, "
                "then stop before the axis starts creeping or ping-ponging through center."
            ),
            self._tracking_friction_tilt_bias: (
                "Extra TILT rate bias for low-speed motion. Useful on a gravity-loaded or rough tilt axis, but too much causes slow drift."
            ),
            self._tracking_friction_threshold: (
                "Predicted target-rate threshold below which friction compensation ramps in. Lower values make the bias act more often."
            ),
            self._tracking_friction_hysteresis: (
                "Width of the low-speed ramp band for friction compensation. Larger hysteresis softens entry/exit and reduces chatter."
            ),
            self._tracking_confidence_min: (
                "Minimum tracker confidence accepted for full tracking. Raise it to reject weak detections; lower it if valid targets are dropped."
            ),
            self._tracking_prediction_hold: (
                "How long to keep predicting target motion after tracker validity is lost. Longer hold masks brief outages, "
                "but risks drifting away on a false last estimate."
            ),
            self._tracking_lost_rate_decay: (
                "Time constant used to decay predicted target rate while track is lost. Lower values stop motion faster; "
                "higher values coast longer through short gaps."
            ),
            self._tracking_reacquire_blend: (
                "Reserved reacquire blend window. Keep this aligned with any future reacquisition smoothing strategy."
            ),
            self._tracking_divergence_error: (
                "Camera error threshold required before divergence detection can trip. Set it high enough to ignore normal transient errors."
            ),
            self._tracking_divergence_growth: (
                "Required increase in camera error before a worsening cycle counts as divergence. Lower values make protection trip sooner."
            ),
            self._tracking_divergence_cycles: (
                "Number of consecutive bad cycles required to declare divergence. Lower it for aggressive protection; "
                "raise it if valid fast maneuvers are being cut off."
            ),
            self._trk_dead_pan: (
                "Ignore small PAN tracker errors inside this band. Larger values reduce chatter and false motion, "
                "but increase pointing bias and visible lag on small target moves."
            ),
            self._trk_dead_tilt: (
                "Ignore small TILT tracker errors inside this band. Larger values improve steadiness, "
                "but reduce fine centering accuracy."
            ),
            self._trk_release_pan: (
                "PAN hysteresis threshold for leaving hold state. Higher values keep the drive steadier and reduce "
                "command chatter, but add latency before motion restarts."
            ),
            self._trk_release_tilt: (
                "TILT hysteresis threshold for leaving hold state. Higher values improve stability, "
                "but slow response to small target motion."
            ),
            self._trk_min_cmd_delta: (
                "Do not send a new target unless the commanded change exceeds this amount. Higher values reduce "
                "network/drive load and oscillation, but increase quantization error and tracking lag."
            ),
            self._trk_min_fb_delta: (
                "Minimum measured drive motion that counts as fresh feedback after a tracker command. Higher values "
                "avoid reacting to encoder noise, but delay the next update on slow or stationary moves."
            ),
            self._trk_feedback_timeout: (
                "Maximum time to wait for updated drive position after a tracker command. Lower values keep the "
                "tracker more responsive to missing feedback, but can hold too aggressively on slow telemetry."
            ),
            self._trk_max_step_pan: (
                "Maximum PAN target jump per tracker update. Lower values smooth motion and improve settle quality, "
                "but increase lag on fast targets."
            ),
            self._trk_max_step_tilt: (
                "Maximum TILT target jump per tracker update. Lower values improve smoothness, "
                "but reduce catch-up speed."
            ),
            self._trk_max_rate_pan: (
                "Maximum PAN correction rate in deg/s. Higher values improve pursuit of fast targets, "
                "but can increase overshoot and visible aggressiveness."
            ),
            self._trk_max_rate_tilt: (
                "Maximum TILT correction rate in deg/s. Higher values reduce lag on rapid vertical motion, "
                "but can reduce stability."
            ),
            self._trk_ff_pan: (
                "PAN feed-forward gain from estimated target motion. Higher values improve fast-target tracking and "
                "reduce lag, but too high causes overshoot and noise amplification."
            ),
            self._trk_ff_tilt: (
                "TILT feed-forward gain from estimated target motion. Higher values improve responsiveness, "
                "but can hurt steady-state accuracy if tracker error is noisy."
            ),
            self._trk_vel_alpha: (
                "Filter strength for estimated target angular rate. Lower values smooth noise but add latency; "
                "higher values react faster but can make commands twitchy."
            ),
            self._trk_err_alpha: (
                "Filter strength for tracker error itself. Lower values improve smoothness and noise rejection; "
                "higher values improve accuracy on abrupt target motion but may increase chatter."
            ),
            self._trk_lookahead_ms: (
                "Prediction time added from estimated target motion. Higher values help with fast moving targets by "
                "reducing lag, but too much causes overshoot on stops or direction changes."
            ),
            self._trk_require_fb_advance: (
                "Only send the next tracker target after the drive reports updated position. Improves position-loop "
                "correctness and prevents stacking commands on stale feedback, but increases latency if telemetry is slow."
            ),
        }
        for widget, tooltip in tooltips.items():
            widget.setToolTip(tooltip)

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

    def _wire_live_tuning_controls(self) -> None:
        self._live_tuning_widgets = [
            self._tracker_enabled,
            self._tracker_port,
            self._tracker_loopback,
            self._tracker_stale,
            self._tracking_input_is_angular_error,
            self._tracking_require_tracker_timestamp,
            self._tracking_require_mount_feedback,
            self._tracking_stale_tracker_timeout,
            self._tracking_stale_feedback_timeout,
            self._tracking_max_usable_error,
            self._tracking_pan_error_sign,
            self._tracking_tilt_error_sign,
            self._tracking_filter_type,
            self._tracking_alpha_pan,
            self._tracking_beta_pan,
            self._tracking_gamma_pan,
            self._tracking_alpha_tilt,
            self._tracking_beta_tilt,
            self._tracking_gamma_tilt,
            self._tracking_estimator_max_dt,
            self._tracking_estimator_min_dt,
            self._tracking_measurement_jump,
            self._tracking_upstream_latency,
            self._tracking_processing_latency,
            self._tracking_filter_latency,
            self._tracking_command_latency,
            self._tracking_drive_latency,
            self._tracking_min_lead_scale,
            self._tracking_full_lead_error,
            self._tracking_closing_lead_scale,
            self._tracking_kp_pan,
            self._tracking_kd_pan,
            self._tracking_ki_pan,
            self._tracking_kp_tilt,
            self._tracking_kd_tilt,
            self._tracking_ki_tilt,
            self._tracking_ff_rate_scale_pan,
            self._tracking_ff_rate_scale_tilt,
            self._tracking_closing_ff_rate_scale,
            self._tracking_reversal_ff_rate_scale,
            self._tracking_integral_limit,
            self._tracking_disable_integral_on_saturation,
            self._tracking_max_pan_rate,
            self._tracking_max_pan_accel,
            self._tracking_max_pan_jerk,
            self._tracking_max_tilt_rate,
            self._tracking_max_tilt_accel,
            self._tracking_max_tilt_jerk,
            self._tracking_max_following_error,
            self._tracking_command_period,
            self._tracking_friction_enabled,
            self._tracking_friction_pan_bias,
            self._tracking_friction_tilt_bias,
            self._tracking_friction_threshold,
            self._tracking_friction_hysteresis,
            self._tracking_confidence_min,
            self._tracking_prediction_hold,
            self._tracking_lost_rate_decay,
            self._tracking_reacquire_blend,
            self._tracking_divergence_error,
            self._tracking_divergence_growth,
            self._tracking_divergence_cycles,
            self._trk_dead_pan,
            self._trk_dead_tilt,
            self._trk_release_pan,
            self._trk_release_tilt,
            self._trk_min_cmd_delta,
            self._trk_min_fb_delta,
            self._trk_feedback_timeout,
            self._trk_max_step_pan,
            self._trk_max_step_tilt,
            self._trk_max_rate_pan,
            self._trk_max_rate_tilt,
            self._trk_ff_pan,
            self._trk_ff_tilt,
            self._trk_vel_alpha,
            self._trk_err_alpha,
            self._trk_lookahead_ms,
            self._trk_require_fb_advance,
        ]
        for widget in self._live_tuning_widgets:
            if isinstance(widget, QDoubleSpinBox):
                widget.valueChanged.connect(self._schedule_live_apply)
            elif isinstance(widget, QSpinBox):
                widget.valueChanged.connect(self._schedule_live_apply)
            elif isinstance(widget, QCheckBox):
                widget.toggled.connect(self._schedule_live_apply)
            elif isinstance(widget, QComboBox):
                widget.currentTextChanged.connect(self._schedule_live_apply)

    def _schedule_live_apply(self, *_args) -> None:
        if not self._live_apply_enabled or self._live_apply_guard:
            return
        self._live_apply_timer.start(self._live_apply_delay_ms)

    def _flush_pending_live_apply(self) -> None:
        if not self._live_apply_enabled or self._live_apply_guard:
            return
        self._live_apply_guard = True
        try:
            self.apply()
        finally:
            self._live_apply_guard = False

    def _tracking_tuning_signature(self, cfg: AppConfig) -> tuple:
        return (
            bool(cfg.tracker_telemetry.enabled),
            str(cfg.tracker_telemetry.group_addr),
            int(cfg.tracker_telemetry.port),
            str(cfg.tracker_telemetry.iface),
            bool(cfg.tracker_telemetry.loopback),
            int(cfg.tracker_telemetry.staleness_ms),
            bool(cfg.tracking_input.input_is_angular_error_deg),
            bool(cfg.tracking_input.require_tracker_timestamp),
            bool(cfg.tracking_input.require_mount_feedback),
            float(cfg.tracking_input.stale_tracker_timeout_sec),
            float(cfg.tracking_input.stale_feedback_timeout_sec),
            float(cfg.tracking_input.max_usable_camera_error_deg),
            float(cfg.tracking_input.pan_error_sign),
            float(cfg.tracking_input.tilt_error_sign),
            str(cfg.tracking_estimator.filter_type),
            float(cfg.tracking_estimator.alpha_pan),
            float(cfg.tracking_estimator.beta_pan),
            float(cfg.tracking_estimator.gamma_pan),
            float(cfg.tracking_estimator.alpha_tilt),
            float(cfg.tracking_estimator.beta_tilt),
            float(cfg.tracking_estimator.gamma_tilt),
            float(cfg.tracking_estimator.max_dt_sec),
            float(cfg.tracking_estimator.min_dt_sec),
            float(cfg.tracking_estimator.measurement_jump_reject_deg),
            float(cfg.tracking_latency.upstream_tracker_latency_sec),
            float(cfg.tracking_latency.processing_latency_sec),
            float(cfg.tracking_latency.tracker_filter_latency_sec),
            float(cfg.tracking_latency.command_transport_latency_sec),
            float(cfg.tracking_latency.drive_response_latency_sec),
            float(cfg.tracking_latency.min_lead_scale),
            float(cfg.tracking_latency.full_lead_error_deg),
            float(cfg.tracking_latency.closing_lead_scale),
            float(cfg.tracking_outer_loop.kp_pan),
            float(cfg.tracking_outer_loop.kd_pan),
            float(cfg.tracking_outer_loop.ki_pan),
            float(cfg.tracking_outer_loop.kp_tilt),
            float(cfg.tracking_outer_loop.kd_tilt),
            float(cfg.tracking_outer_loop.ki_tilt),
            float(cfg.tracking_outer_loop.ff_rate_scale_pan),
            float(cfg.tracking_outer_loop.ff_rate_scale_tilt),
            float(cfg.tracking_outer_loop.closing_ff_rate_scale),
            float(cfg.tracking_outer_loop.reversal_ff_rate_scale),
            float(cfg.tracking_outer_loop.integral_limit_deg),
            bool(cfg.tracking_outer_loop.disable_integral_on_saturation),
            float(cfg.tracking_trajectory.max_pan_rate_deg_s),
            float(cfg.tracking_trajectory.max_pan_accel_deg_s2),
            float(cfg.tracking_trajectory.max_pan_jerk_deg_s3),
            float(cfg.tracking_trajectory.max_tilt_rate_deg_s),
            float(cfg.tracking_trajectory.max_tilt_accel_deg_s2),
            float(cfg.tracking_trajectory.max_tilt_jerk_deg_s3),
            float(cfg.tracking_trajectory.max_following_error_deg),
            float(cfg.tracking_trajectory.command_period_sec),
            bool(cfg.tracking_friction.enable_friction_compensation),
            float(cfg.tracking_friction.pan_friction_rate_bias_deg_s),
            float(cfg.tracking_friction.tilt_friction_rate_bias_deg_s),
            float(cfg.tracking_friction.friction_enable_threshold_deg_s),
            float(cfg.tracking_friction.friction_hysteresis_deg_s),
            float(cfg.tracking_loss.confidence_min),
            float(cfg.tracking_loss.prediction_hold_time_sec),
            float(cfg.tracking_loss.lost_rate_decay_time_sec),
            float(cfg.tracking_loss.reacquire_blend_time_sec),
            float(cfg.tracking_loss.divergence_error_deg),
            float(cfg.tracking_loss.divergence_growth_deg),
            int(cfg.tracking_loss.divergence_cycles),
            float(cfg.tracker_control.deadband_pan_deg),
            float(cfg.tracker_control.deadband_tilt_deg),
            float(cfg.tracker_control.release_deadband_pan_deg),
            float(cfg.tracker_control.release_deadband_tilt_deg),
            float(cfg.tracker_control.min_command_delta_deg),
            float(cfg.tracker_control.min_feedback_delta_deg),
            int(cfg.tracker_control.feedback_timeout_ms),
            float(cfg.tracker_control.max_step_pan_deg),
            float(cfg.tracker_control.max_step_tilt_deg),
            float(cfg.tracker_control.max_rate_pan_deg_s),
            float(cfg.tracker_control.max_rate_tilt_deg_s),
            float(cfg.tracker_control.ff_gain_pan),
            float(cfg.tracker_control.ff_gain_tilt),
            float(cfg.tracker_control.velocity_filter_alpha),
            float(cfg.tracker_control.error_filter_alpha),
            int(cfg.tracker_control.prediction_lookahead_ms),
            bool(cfg.tracker_control.require_feedback_advance),
        )

    def apply(self) -> None:
        self._live_apply_timer.stop()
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
        prev_tracker = self._tracking_tuning_signature(self._cfg)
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
        tracker_changed = prev_tracker != self._tracking_tuning_signature(candidate)
        sim_changed = prev_sim != bool(candidate.app.simulated_telemetry)

        # Persist immediately so joystick tuning survives crashes/restarts (app also saves on clean exit).
        try:
            base_dir = Path(__file__).resolve().parents[2]
            candidate.save(str(base_dir / "config.ini"))
        except Exception as exc:
            QMessageBox.warning(self, "Settings Not Applied", str(exc) or "Failed to save configuration.")
            return

        # Preserve object identity for existing references without exposing
        # a transient empty config to worker threads.
        self._cfg.__dict__.update(deepcopy(candidate.__dict__))
        self._refresh_mapping_summary()

        self.settings_applied.emit(
            {
                "transport_restart_required": bool(transport_restart_required),
                "ui_changed": bool(ui_changed),
                "joystick_restart_required": bool(joystick_restart_required),
                "drive_changed": bool(drive_changed),
                "tracker_changed": bool(tracker_changed),
                "tracking_runtime_reset_required": bool(tracker_changed),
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

        cfg.tracker_telemetry.enabled = bool(self._tracker_enabled.isChecked())
        cfg.tracker_telemetry.group_addr = self._tracker_group.text().strip() or cfg.tracker_telemetry.group_addr
        cfg.tracker_telemetry.port = int(self._tracker_port.value())
        cfg.tracker_telemetry.iface = self._tracker_iface.text().strip()
        cfg.tracker_telemetry.loopback = bool(self._tracker_loopback.isChecked())
        cfg.tracker_telemetry.staleness_ms = int(self._tracker_stale.value())

        cfg.tracking_input.input_is_angular_error_deg = bool(self._tracking_input_is_angular_error.isChecked())
        cfg.tracking_input.require_tracker_timestamp = bool(self._tracking_require_tracker_timestamp.isChecked())
        cfg.tracking_input.require_mount_feedback = bool(self._tracking_require_mount_feedback.isChecked())
        cfg.tracking_input.stale_tracker_timeout_sec = float(self._tracking_stale_tracker_timeout.value())
        cfg.tracking_input.stale_feedback_timeout_sec = float(self._tracking_stale_feedback_timeout.value())
        cfg.tracking_input.max_usable_camera_error_deg = float(self._tracking_max_usable_error.value())
        cfg.tracking_input.pan_error_sign = float(self._tracking_pan_error_sign.value())
        cfg.tracking_input.tilt_error_sign = float(self._tracking_tilt_error_sign.value())

        cfg.tracking_estimator.filter_type = self._tracking_filter_type.currentText().strip() or cfg.tracking_estimator.filter_type
        cfg.tracking_estimator.alpha_pan = float(self._tracking_alpha_pan.value())
        cfg.tracking_estimator.beta_pan = float(self._tracking_beta_pan.value())
        cfg.tracking_estimator.gamma_pan = float(self._tracking_gamma_pan.value())
        cfg.tracking_estimator.alpha_tilt = float(self._tracking_alpha_tilt.value())
        cfg.tracking_estimator.beta_tilt = float(self._tracking_beta_tilt.value())
        cfg.tracking_estimator.gamma_tilt = float(self._tracking_gamma_tilt.value())
        cfg.tracking_estimator.max_dt_sec = float(self._tracking_estimator_max_dt.value())
        cfg.tracking_estimator.min_dt_sec = float(self._tracking_estimator_min_dt.value())
        cfg.tracking_estimator.measurement_jump_reject_deg = float(self._tracking_measurement_jump.value())

        cfg.tracking_latency.upstream_tracker_latency_sec = float(self._tracking_upstream_latency.value())
        cfg.tracking_latency.processing_latency_sec = float(self._tracking_processing_latency.value())
        cfg.tracking_latency.tracker_filter_latency_sec = float(self._tracking_filter_latency.value())
        cfg.tracking_latency.command_transport_latency_sec = float(self._tracking_command_latency.value())
        cfg.tracking_latency.drive_response_latency_sec = float(self._tracking_drive_latency.value())
        cfg.tracking_latency.min_lead_scale = float(self._tracking_min_lead_scale.value())
        cfg.tracking_latency.full_lead_error_deg = float(self._tracking_full_lead_error.value())
        cfg.tracking_latency.closing_lead_scale = float(self._tracking_closing_lead_scale.value())

        cfg.tracking_outer_loop.kp_pan = float(self._tracking_kp_pan.value())
        cfg.tracking_outer_loop.kd_pan = float(self._tracking_kd_pan.value())
        cfg.tracking_outer_loop.ki_pan = float(self._tracking_ki_pan.value())
        cfg.tracking_outer_loop.kp_tilt = float(self._tracking_kp_tilt.value())
        cfg.tracking_outer_loop.kd_tilt = float(self._tracking_kd_tilt.value())
        cfg.tracking_outer_loop.ki_tilt = float(self._tracking_ki_tilt.value())
        cfg.tracking_outer_loop.ff_rate_scale_pan = float(self._tracking_ff_rate_scale_pan.value())
        cfg.tracking_outer_loop.ff_rate_scale_tilt = float(self._tracking_ff_rate_scale_tilt.value())
        cfg.tracking_outer_loop.closing_ff_rate_scale = float(self._tracking_closing_ff_rate_scale.value())
        cfg.tracking_outer_loop.reversal_ff_rate_scale = float(self._tracking_reversal_ff_rate_scale.value())
        cfg.tracking_outer_loop.integral_limit_deg = float(self._tracking_integral_limit.value())
        cfg.tracking_outer_loop.disable_integral_on_saturation = bool(
            self._tracking_disable_integral_on_saturation.isChecked()
        )

        cfg.tracking_trajectory.max_pan_rate_deg_s = float(self._tracking_max_pan_rate.value())
        cfg.tracking_trajectory.max_pan_accel_deg_s2 = float(self._tracking_max_pan_accel.value())
        cfg.tracking_trajectory.max_pan_jerk_deg_s3 = float(self._tracking_max_pan_jerk.value())
        cfg.tracking_trajectory.max_tilt_rate_deg_s = float(self._tracking_max_tilt_rate.value())
        cfg.tracking_trajectory.max_tilt_accel_deg_s2 = float(self._tracking_max_tilt_accel.value())
        cfg.tracking_trajectory.max_tilt_jerk_deg_s3 = float(self._tracking_max_tilt_jerk.value())
        cfg.tracking_trajectory.max_following_error_deg = float(self._tracking_max_following_error.value())
        cfg.tracking_trajectory.command_period_sec = float(self._tracking_command_period.value())

        cfg.tracking_friction.enable_friction_compensation = bool(self._tracking_friction_enabled.isChecked())
        cfg.tracking_friction.pan_friction_rate_bias_deg_s = float(self._tracking_friction_pan_bias.value())
        cfg.tracking_friction.tilt_friction_rate_bias_deg_s = float(self._tracking_friction_tilt_bias.value())
        cfg.tracking_friction.friction_enable_threshold_deg_s = float(self._tracking_friction_threshold.value())
        cfg.tracking_friction.friction_hysteresis_deg_s = float(self._tracking_friction_hysteresis.value())

        cfg.tracking_loss.confidence_min = float(self._tracking_confidence_min.value())
        cfg.tracking_loss.prediction_hold_time_sec = float(self._tracking_prediction_hold.value())
        cfg.tracking_loss.lost_rate_decay_time_sec = float(self._tracking_lost_rate_decay.value())
        cfg.tracking_loss.reacquire_blend_time_sec = float(self._tracking_reacquire_blend.value())
        cfg.tracking_loss.divergence_error_deg = float(self._tracking_divergence_error.value())
        cfg.tracking_loss.divergence_growth_deg = float(self._tracking_divergence_growth.value())
        cfg.tracking_loss.divergence_cycles = int(self._tracking_divergence_cycles.value())

        cfg.tracker_control.deadband_pan_deg = float(self._trk_dead_pan.value())
        cfg.tracker_control.deadband_tilt_deg = float(self._trk_dead_tilt.value())
        cfg.tracker_control.release_deadband_pan_deg = float(self._trk_release_pan.value())
        cfg.tracker_control.release_deadband_tilt_deg = float(self._trk_release_tilt.value())
        cfg.tracker_control.min_command_delta_deg = float(self._trk_min_cmd_delta.value())
        cfg.tracker_control.min_feedback_delta_deg = float(self._trk_min_fb_delta.value())
        cfg.tracker_control.feedback_timeout_ms = int(self._trk_feedback_timeout.value())
        cfg.tracker_control.max_step_pan_deg = float(self._trk_max_step_pan.value())
        cfg.tracker_control.max_step_tilt_deg = float(self._trk_max_step_tilt.value())
        cfg.tracker_control.max_rate_pan_deg_s = float(self._trk_max_rate_pan.value())
        cfg.tracker_control.max_rate_tilt_deg_s = float(self._trk_max_rate_tilt.value())
        cfg.tracker_control.ff_gain_pan = float(self._trk_ff_pan.value())
        cfg.tracker_control.ff_gain_tilt = float(self._trk_ff_tilt.value())
        cfg.tracker_control.velocity_filter_alpha = float(self._trk_vel_alpha.value())
        cfg.tracker_control.error_filter_alpha = float(self._trk_err_alpha.value())
        cfg.tracker_control.prediction_lookahead_ms = int(self._trk_lookahead_ms.value())
        cfg.tracker_control.require_feedback_advance = bool(self._trk_require_fb_advance.isChecked())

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
        cmd, axis = self._normalize_joystick_mapping_selection(
            self._map_cmd.currentText().strip(),
            self._map_axis.currentText().strip().upper(),
        )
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

    def _joystick_mapping_command_options(self) -> list[str]:
        names: list[str] = []
        seen: set[str] = set()
        for item in self._structs.accepted_commands():
            name = str(item.get("name", "")).strip()
            if name and name not in seen:
                seen.add(name)
                names.append(name)
        for name in ("HOME PAN", "HOME TILT", "HOME BOTH"):
            if name not in seen:
                names.append(name)
        return names

    def _normalize_joystick_mapping_selection(self, command_text: str, axis_text: str) -> tuple[str, str]:
        cmd = str(command_text or "").strip()
        axis = str(axis_text or "").strip().upper()
        if cmd.startswith("HOME "):
            home_axis = cmd[5:].strip().upper()
            if home_axis in ("PAN", "TILT", "BOTH"):
                return "HOME", home_axis
        return cmd, axis

    def _sync_joystick_mapping_axis_ui(self, command_text: str) -> None:
        _cmd, axis = self._normalize_joystick_mapping_selection(command_text, self._map_axis.currentText())
        is_home_shortcut = str(command_text or "").strip().upper() in ("HOME PAN", "HOME TILT", "HOME BOTH")
        self._map_axis.setEnabled(not is_home_shortcut)
        if is_home_shortcut:
            self._map_axis.setCurrentText(axis)

