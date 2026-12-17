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

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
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
from wcs_hmi.ui.styles import build_stylesheet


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
    load_config_requested = pyqtSignal()
    save_config_as_requested = pyqtSignal()

    def __init__(
        self,
        cfg: AppConfig,
        structs: TelemetryStructs,
        joystick: JoystickController,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Settings")
        self.setModal(False)
        self.setWindowFlags(Qt.WindowType.Window | Qt.WindowType.FramelessWindowHint)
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

        self._tabs = QTabWidget()
        self._tabs.tabBar().setExpanding(True)
        self._tabs.setDocumentMode(True)
        self._tabs.addTab(self._transport_tab(), "Transport")
        self._tabs.addTab(self._system_io_tab(), "System I/O")
        self._tabs.addTab(self._joystick_tab(), "Joystick")
        self._tabs.addTab(self._limits_tab(), "Drive Limits & Motion")
        self._tabs.addTab(self._tracker_tab(), "Tracker")
        self._tabs.addTab(self._ui_tab(), "UI")

        self._btn_load_config = QPushButton("Load Config...")
        self._btn_save_config_as = QPushButton("Save Config As...")
        self._btn_apply = QPushButton("Apply")
        self._btn_close = QPushButton("Close")
        self._btn_load_config.clicked.connect(self.load_config_requested.emit)
        self._btn_save_config_as.clicked.connect(self.save_config_as_requested.emit)
        self._btn_apply.clicked.connect(self._apply_from_button)
        self._btn_close.clicked.connect(self.close)

        btns = QHBoxLayout()
        btns.setSpacing(12)
        btns.addWidget(self._btn_load_config)
        btns.addWidget(self._btn_save_config_as)
        btns.addStretch(1)
        btns.addWidget(self._btn_apply)
        btns.addWidget(self._btn_close)

        lay = QVBoxLayout()
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(12)
        lay.addWidget(self._tabs)
        lay.addLayout(btns)
        self.setLayout(lay)
        self._apply_theme()
        self._apply_window_bounds()
        self._set_numeric_field_metadata()
        self._wire_live_tuning_controls()
        self._live_apply_enabled = True
        install_touch_numeric_input(self)

    def _apply_theme(self) -> None:
        self.setStyleSheet(build_stylesheet(self._cfg))

    def _apply_window_bounds(self) -> None:
        parent = self.parentWidget()
        if parent is not None:
            target_size = parent.size()
            self.setMinimumSize(target_size)
            self.setMaximumSize(target_size)
            self.resize(target_size)
            self.move(parent.mapToGlobal(parent.rect().topLeft()))
            return
        self.setFixedSize(1280, 800)

    def showEvent(self, event) -> None:  # type: ignore[override]
        self._apply_window_bounds()
        super().showEvent(event)
        QTimer.singleShot(0, self._apply_window_bounds)

    def _transport_tab(self) -> QWidget:
        w = QWidget()
        root = QVBoxLayout()
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(8)

        self._group = QLineEdit(self._cfg.transport.group_addr)
        self._port = QSpinBox()
        self._port.setRange(1, 65535)
        self._port.setValue(self._cfg.transport.port)
        self._iface = QLineEdit(self._cfg.transport.iface)
        self._transport_loopback = QCheckBox("Enable multicast loopback")
        self._transport_loopback.setChecked(bool(self._cfg.transport.loopback))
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
        self._sim = QCheckBox("Simulated telemetry mode")
        self._sim.setChecked(self._cfg.app.simulated_telemetry)

        transport_grp = self._make_form_group(
            "Drive Telemetry Transport",
            [
                ("Multicast group", self._group),
                ("Port", self._port),
                ("Interface (optional)", self._iface),
                ("", self._transport_loopback),
                ("Staleness (ms)", self._stale),
                ("Receive buffer", self._recvbuf),
                ("", self._drop_stale),
                ("", self._drop_ooo),
                ("Telemetry topic IDs", self._telemetry_topics),
                ("", self._sim),
            ],
        )

        self._tcp_enabled = QCheckBox("Enable TCP command transport")
        self._tcp_enabled.setChecked(bool(self._cfg.command_tcp.enabled))
        self._tcp_lcu_ip = QLineEdit(str(self._cfg.command_tcp.lcu_ip))
        self._tcp_lcu_port = QSpinBox()
        self._tcp_lcu_port.setRange(1, 65535)
        self._tcp_lcu_port.setValue(int(self._cfg.command_tcp.lcu_port))
        self._tcp_bind_ip = QLineEdit(str(self._cfg.command_tcp.bind_ip))
        self._tcp_connect_timeout = QSpinBox()
        self._tcp_connect_timeout.setRange(100, 30_000)
        self._tcp_connect_timeout.setValue(int(self._cfg.command_tcp.connect_timeout_ms))
        self._tcp_reconnect_delay = QSpinBox()
        self._tcp_reconnect_delay.setRange(100, 30_000)
        self._tcp_reconnect_delay.setValue(int(self._cfg.command_tcp.reconnect_delay_ms))
        tcp_grp = self._make_form_group(
            "Command TCP",
            [
                ("", self._tcp_enabled),
                ("LCU IP address", self._tcp_lcu_ip),
                ("LCU port", self._tcp_lcu_port),
                ("Local bind IP (optional)", self._tcp_bind_ip),
                ("Connect timeout (ms)", self._tcp_connect_timeout),
                ("Reconnect delay (ms)", self._tcp_reconnect_delay),
            ],
        )

        self._telemetry_pan_axis_path = QLineEdit(str(self._cfg.telemetry.pan_axis_state_path))
        self._telemetry_pan_fault_path = QLineEdit(str(self._cfg.telemetry.pan_fault_status_path))
        self._telemetry_tilt_axis_path = QLineEdit(str(self._cfg.telemetry.tilt_axis_state_path))
        self._telemetry_tilt_fault_path = QLineEdit(str(self._cfg.telemetry.tilt_fault_status_path))
        self._telemetry_pan_actual_path = QLineEdit(str(self._cfg.telemetry.pan_actual_deg_path))
        self._telemetry_tilt_actual_path = QLineEdit(str(self._cfg.telemetry.tilt_actual_deg_path))
        self._allow_target_feedback = QCheckBox("Allow target pos as actual feedback")
        self._allow_target_feedback.setChecked(bool(self._cfg.telemetry.allow_target_pos_as_actual_feedback))
        telemetry_paths_grp = self._make_form_group(
            "Telemetry Paths",
            [
                ("PAN axis state path", self._telemetry_pan_axis_path),
                ("PAN fault status path", self._telemetry_pan_fault_path),
                ("TILT axis state path", self._telemetry_tilt_axis_path),
                ("TILT fault status path", self._telemetry_tilt_fault_path),
                ("PAN actual angle path", self._telemetry_pan_actual_path),
                ("TILT actual angle path", self._telemetry_tilt_actual_path),
                ("", self._allow_target_feedback),
            ],
        )

        self._log_dir = QLineEdit(str(self._cfg.app.log_dir))
        self._console_logging = QCheckBox("Console logging")
        self._console_logging.setChecked(bool(self._cfg.app.console_logging))
        log_note = QLabel("log_dir takes effect on next launch.")
        log_note.setWordWrap(True)
        app_grp = self._make_form_group(
            "App / Logging",
            [
                ("Log directory", self._log_dir),
                ("", self._console_logging),
                ("", log_note),
            ],
        )

        self._camera_enabled = QCheckBox("Enable camera telemetry")
        self._camera_enabled.setChecked(bool(self._cfg.camera_telemetry.enabled))
        self._camera_group = QLineEdit(str(self._cfg.camera_telemetry.group_addr))
        self._camera_port = QSpinBox()
        self._camera_port.setRange(1, 65535)
        self._camera_port.setValue(int(self._cfg.camera_telemetry.port))
        self._camera_iface = QLineEdit(str(self._cfg.camera_telemetry.iface))
        self._camera_loopback = QCheckBox("Enable multicast loopback")
        self._camera_loopback.setChecked(bool(self._cfg.camera_telemetry.loopback))
        self._camera_stale = QSpinBox()
        self._camera_stale.setRange(1, 60_000)
        self._camera_stale.setValue(int(self._cfg.camera_telemetry.staleness_ms))
        camera_grp = self._make_form_group(
            "Camera Telemetry",
            [
                ("", self._camera_enabled),
                ("Multicast group", self._camera_group),
                ("Port", self._camera_port),
                ("Interface (optional)", self._camera_iface),
                ("", self._camera_loopback),
                ("Staleness (ms)", self._camera_stale),
            ],
        )

        self._imu_enabled = QCheckBox("Enable IMU telemetry")
        self._imu_enabled.setChecked(bool(self._cfg.imu_telemetry.enabled))
        self._imu_group = QLineEdit(str(self._cfg.imu_telemetry.group_addr))
        self._imu_port = QSpinBox()
        self._imu_port.setRange(1, 65535)
        self._imu_port.setValue(int(self._cfg.imu_telemetry.port))
        self._imu_iface = QLineEdit(str(self._cfg.imu_telemetry.iface))
        self._imu_loopback = QCheckBox("Enable multicast loopback")
        self._imu_loopback.setChecked(bool(self._cfg.imu_telemetry.loopback))
        self._imu_stale = QSpinBox()
        self._imu_stale.setRange(1, 60_000)
        self._imu_stale.setValue(int(self._cfg.imu_telemetry.staleness_ms))
        self._imu_root_topic = QLineEdit(str(self._cfg.imu_telemetry.root_topic))
        imu_grp = self._make_form_group(
            "IMU Telemetry",
            [
                ("", self._imu_enabled),
                ("Multicast group", self._imu_group),
                ("Port", self._imu_port),
                ("Interface (optional)", self._imu_iface),
                ("", self._imu_loopback),
                ("Staleness (ms)", self._imu_stale),
                ("Root topic", self._imu_root_topic),
            ],
        )

        self._status_enabled = QCheckBox("Enable WCS status multicast")
        self._status_enabled.setChecked(bool(self._cfg.wcs_status_multicast.enabled))
        self._status_group = QLineEdit(str(self._cfg.wcs_status_multicast.group_addr))
        self._status_port = QSpinBox()
        self._status_port.setRange(1, 65535)
        self._status_port.setValue(int(self._cfg.wcs_status_multicast.port))
        self._status_iface = QLineEdit(str(self._cfg.wcs_status_multicast.iface))
        self._status_loopback = QCheckBox("Enable multicast loopback")
        self._status_loopback.setChecked(bool(self._cfg.wcs_status_multicast.loopback))
        self._status_ttl = QSpinBox()
        self._status_ttl.setRange(0, 255)
        self._status_ttl.setValue(int(self._cfg.wcs_status_multicast.ttl))
        self._status_cadence = QSpinBox()
        self._status_cadence.setRange(50, 60_000)
        self._status_cadence.setValue(int(self._cfg.wcs_status_multicast.cadence_ms))
        self._status_topic_id = QSpinBox()
        self._status_topic_id.setRange(0, 1_000_000)
        self._status_topic_id.setValue(int(self._cfg.wcs_status_multicast.topic_id))
        self._status_source = QLineEdit(str(self._cfg.wcs_status_multicast.source))
        self._status_instance = QLineEdit(str(self._cfg.wcs_status_multicast.instance))
        status_grp = self._make_form_group(
            "WCS Status Multicast",
            [
                ("", self._status_enabled),
                ("Multicast group", self._status_group),
                ("Port", self._status_port),
                ("Interface (optional)", self._status_iface),
                ("", self._status_loopback),
                ("TTL", self._status_ttl),
                ("Cadence (ms)", self._status_cadence),
                ("Topic ID", self._status_topic_id),
                ("Source", self._status_source),
                ("Instance", self._status_instance),
            ],
        )

        tabs = QTabWidget()
        tabs.tabBar().setExpanding(True)
        tabs.addTab(
            self._make_grid_page(
                [
                    [transport_grp, tcp_grp],
                ]
            ),
            "Core",
        )
        tabs.addTab(
            self._make_grid_page(
                [
                    [telemetry_paths_grp, app_grp],
                ]
            ),
            "Paths / App",
        )
        tabs.addTab(
            self._make_grid_page(
                [
                    [camera_grp, imu_grp],
                    [status_grp, None],
                ]
            ),
            "Aux Telemetry",
        )
        root.addWidget(tabs, 1)
        w.setLayout(root)
        return w

    def _joystick_tab(self) -> QWidget:
        w = QWidget()
        root = QVBoxLayout()
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(8)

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
        self._js_mc_loopback = QCheckBox("Enable multicast loopback (joystick)")
        self._js_mc_loopback.setChecked(bool(getattr(self._cfg.joystick, "multicast_loopback", True)))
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
        form.addRow("", self._js_mc_loopback)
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

        motion_note = QLabel(
            "Joystick motion uses position control only. Position range still comes from Drive Limits & Motion, "
            "while joystick velocity, acceleration, and deceleration are configured per axis here."
        )
        motion_note.setWordWrap(True)
        motion_grp = QGroupBox("Joystick Motion Control")
        motion_lay = QVBoxLayout()
        motion_lay.addWidget(motion_note)
        motion_lay.addWidget(self._build_joystick_axis_control_box("PAN"))
        motion_lay.addWidget(self._build_joystick_axis_control_box("TILT"))
        motion_grp.setLayout(motion_lay)

        tabs = QTabWidget()
        tabs.tabBar().setExpanding(True)
        tabs.addTab(grp, "Hardware")
        tabs.addTab(map_box, "Mapping")
        tabs.addTab(motion_grp, "Motion")
        root.addWidget(tabs, 1)
        w.setLayout(root)
        self._update_joystick_backend_ui()
        self._sync_joystick_mapping_axis_ui(self._map_cmd.currentText())
        return w

    def _system_io_tab(self) -> QWidget:
        w = QWidget()
        root = QGridLayout()
        root.setContentsMargins(6, 6, 6, 6)
        root.setHorizontalSpacing(14)
        root.setVerticalSpacing(14)

        self._panel_enabled = QCheckBox("Enable panel I/O transport")
        self._panel_enabled.setChecked(bool(self._cfg.panel_io.enabled))
        self._panel_group = QLineEdit(str(self._cfg.panel_io.group_addr))
        self._panel_port = QSpinBox()
        self._panel_port.setRange(1, 65535)
        self._panel_port.setValue(int(self._cfg.panel_io.port))
        self._panel_iface = QLineEdit(str(self._cfg.panel_io.iface))
        self._panel_loopback = QCheckBox("Enable multicast loopback")
        self._panel_loopback.setChecked(bool(self._cfg.panel_io.loopback))
        self._panel_stale = QSpinBox()
        self._panel_stale.setRange(1, 60_000)
        self._panel_stale.setValue(int(self._cfg.panel_io.staleness_ms))
        panel_grp = self._make_form_group(
            "Panel I/O",
            [
                ("", self._panel_enabled),
                ("Multicast group", self._panel_group),
                ("Port", self._panel_port),
                ("Interface (optional)", self._panel_iface),
                ("", self._panel_loopback),
                ("Staleness (ms)", self._panel_stale),
            ],
        )

        self._dio_pan_min = QSpinBox(); self._dio_pan_min.setRange(0, 31); self._dio_pan_min.setValue(int(self._cfg.dio.pan_limit_min_di))
        self._dio_pan_max = QSpinBox(); self._dio_pan_max.setRange(0, 31); self._dio_pan_max.setValue(int(self._cfg.dio.pan_limit_max_di))
        self._dio_tilt_min = QSpinBox(); self._dio_tilt_min.setRange(0, 31); self._dio_tilt_min.setValue(int(self._cfg.dio.tilt_limit_min_di))
        self._dio_tilt_max = QSpinBox(); self._dio_tilt_max.setRange(0, 31); self._dio_tilt_max.setValue(int(self._cfg.dio.tilt_limit_max_di))
        dio_grp = self._make_form_group(
            "Digital I/O Limits",
            [
                ("PAN min limit DI channel", self._dio_pan_min),
                ("PAN max limit DI channel", self._dio_pan_max),
                ("TILT min limit DI channel", self._dio_tilt_min),
                ("TILT max limit DI channel", self._dio_tilt_max),
            ],
        )

        self._critical_faults = QLineEdit(",".join(str(v) for v in self._cfg.safety.critical_fault_fields))
        safety_note = QLabel("Comma-separated list of telemetry fault field names that trigger an e-stop.")
        safety_note.setWordWrap(True)
        safety_grp = self._make_form_group(
            "Safety",
            [
                ("Critical fault fields", self._critical_faults),
                ("", safety_note),
            ],
        )

        root.addWidget(panel_grp, 0, 0)
        root.addWidget(dio_grp, 0, 1)
        root.addWidget(safety_grp, 1, 0, 1, 2)
        root.setColumnStretch(0, 1)
        root.setColumnStretch(1, 1)
        root.setRowStretch(2, 1)
        w.setLayout(root)
        return w

    def _set_numeric_field_metadata(self) -> None:
        self._group.setToolTip("Multicast group")
        self._group.setProperty("touch_input_mode", "ip")
        self._iface.setToolTip("Interface address")
        self._iface.setProperty("touch_input_mode", "ip")
        self._tcp_lcu_ip.setToolTip("LCU endpoint IP address")
        self._tcp_lcu_ip.setProperty("touch_input_mode", "ip")
        self._tcp_bind_ip.setToolTip("Local bind interface IP address")
        self._tcp_bind_ip.setProperty("touch_input_mode", "ip")
        self._panel_group.setToolTip("Panel I/O multicast group")
        self._panel_group.setProperty("touch_input_mode", "ip")
        self._panel_iface.setToolTip("Panel I/O interface address")
        self._panel_iface.setProperty("touch_input_mode", "ip")
        self._camera_group.setToolTip("Camera telemetry multicast group")
        self._camera_group.setProperty("touch_input_mode", "ip")
        self._camera_iface.setToolTip("Camera telemetry interface address")
        self._camera_iface.setProperty("touch_input_mode", "ip")
        self._imu_group.setToolTip("IMU telemetry multicast group")
        self._imu_group.setProperty("touch_input_mode", "ip")
        self._imu_iface.setToolTip("IMU telemetry interface address")
        self._imu_iface.setProperty("touch_input_mode", "ip")
        self._status_group.setToolTip("WCS status multicast group")
        self._status_group.setProperty("touch_input_mode", "ip")
        self._status_iface.setToolTip("WCS status interface address")
        self._status_iface.setProperty("touch_input_mode", "ip")
        self._telemetry_topics.setToolTip("Telemetry topic ids")
        self._telemetry_topics.setProperty("touch_input_mode", "numeric_list")
        self._log_dir.setToolTip("Directory for application logs")
        self._log_dir.setProperty("touch_input_mode", "text")
        self._console_logging.setToolTip("Mirror application log messages to the console output stream.")
        self._telemetry_pan_axis_path.setToolTip("Telemetry path for PAN axis state")
        self._telemetry_pan_axis_path.setProperty("touch_input_mode", "text")
        self._telemetry_pan_fault_path.setToolTip("Telemetry path for PAN fault status")
        self._telemetry_pan_fault_path.setProperty("touch_input_mode", "text")
        self._telemetry_tilt_axis_path.setToolTip("Telemetry path for TILT axis state")
        self._telemetry_tilt_axis_path.setProperty("touch_input_mode", "text")
        self._telemetry_tilt_fault_path.setToolTip("Telemetry path for TILT fault status")
        self._telemetry_tilt_fault_path.setProperty("touch_input_mode", "text")
        self._telemetry_pan_actual_path.setToolTip("Telemetry path for PAN actual angle")
        self._telemetry_pan_actual_path.setProperty("touch_input_mode", "text")
        self._telemetry_tilt_actual_path.setToolTip("Telemetry path for TILT actual angle")
        self._telemetry_tilt_actual_path.setProperty("touch_input_mode", "text")
        self._allow_target_feedback.setToolTip(
            "Permit commanded target position fields to be used as actual feedback when measured angle feedback is unavailable."
        )
        self._critical_faults.setToolTip("Comma-separated fault field names that force a critical stop")
        self._critical_faults.setProperty("touch_input_mode", "text")
        self._js_mc_group.setToolTip("Joystick multicast group")
        self._js_mc_group.setProperty("touch_input_mode", "ip")
        self._js_mc_iface.setToolTip("Joystick multicast interface")
        self._js_mc_iface.setProperty("touch_input_mode", "ip")
        self._js_mc_loopback.setToolTip("Receive this host's own joystick multicast packets.")
        self._tracker_group.setToolTip("Tracker multicast group")
        self._tracker_group.setProperty("touch_input_mode", "ip")
        self._tracker_iface.setToolTip("Tracker multicast interface")
        self._tracker_iface.setProperty("touch_input_mode", "ip")
        self._imu_root_topic.setToolTip("Root topic name used when decoding IMU telemetry packets.")
        self._imu_root_topic.setProperty("touch_input_mode", "text")
        labels = [
            (self._port, "Port"),
            (self._stale, "Staleness ms"),
            (self._recvbuf, "Receive buffer bytes"),
            (self._tcp_lcu_port, "LCU port"),
            (self._tcp_connect_timeout, "TCP connect timeout ms"),
            (self._tcp_reconnect_delay, "TCP reconnect delay ms"),
            (self._panel_port, "Panel I/O port"),
            (self._panel_stale, "Panel I/O staleness ms"),
            (self._camera_port, "Camera telemetry port"),
            (self._camera_stale, "Camera telemetry staleness ms"),
            (self._imu_port, "IMU telemetry port"),
            (self._imu_stale, "IMU telemetry staleness ms"),
            (self._status_port, "WCS status port"),
            (self._status_ttl, "WCS status TTL"),
            (self._status_cadence, "WCS status cadence ms"),
            (self._status_topic_id, "WCS status topic ID"),
            (self._js_poll, "Joystick poll hz"),
            (self._js_idx, "Joystick device index"),
            (self._js_mc_port, "Joystick multicast port"),
            (self._js_mc_stale, "Joystick multicast staleness ms"),
            (self._tracker_port, "Tracker multicast port"),
            (self._tracker_stale, "Tracker multicast staleness ms"),
            (self._dio_pan_min, "PAN minimum limit DI"),
            (self._dio_pan_max, "PAN maximum limit DI"),
            (self._dio_tilt_min, "TILT minimum limit DI"),
            (self._dio_tilt_max, "TILT maximum limit DI"),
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
            (self._trk_min_cmd_delta, "Tracker min command delta"),
            (self._trk_min_fb_delta, "Tracker min feedback delta"),
            (self._trk_feedback_timeout, "Tracker feedback timeout"),
            (self._trk_update_period_ms, "Tracker update period ms"),
            (self._trk_latency_comp_sec, "Tracker latency compensation seconds"),
            (self._trk_lookahead_sec, "Tracker lookahead seconds"),
            (self._trk_hold_enter_error, "Tracker hold enter error"),
            (self._trk_hold_exit_error, "Tracker hold exit error"),
            (self._trk_hold_enter_rate, "Tracker hold enter rate"),
            (self._trk_hold_exit_rate, "Tracker hold exit rate"),
            (self._trk_full_gain_error, "Tracker full gain error"),
            (self._trk_pan_kp_min, "Tracker PAN kp min"),
            (self._trk_pan_kp_max, "Tracker PAN kp max"),
            (self._trk_tilt_kp_min, "Tracker TILT kp min"),
            (self._trk_tilt_kp_max, "Tracker TILT kp max"),
            (self._trk_pan_kd, "Tracker PAN kd"),
            (self._trk_tilt_kd, "Tracker TILT kd"),
            (self._trk_pan_ff_gain, "Tracker PAN ff gain"),
            (self._trk_tilt_ff_gain, "Tracker TILT ff gain"),
            (self._trk_ff_min_rate, "Tracker ff min rate"),
            (self._trk_ff_full_rate, "Tracker ff full rate"),
            (self._trk_ff_tau, "Tracker ff filter tau"),
            (self._trk_ff_stability, "Tracker ff stability rate"),
            (self._trk_ff_conf_ramp, "Tracker ff confidence ramp seconds"),
            (self._trk_tracker_jump_reject, "Tracker jump reject"),
            (self._trk_tracker_max_age, "Tracker max age ms"),
            (self._trk_authority_ramp, "Tracker authority ramp sec"),
            (self._trk_reacquire_dwell, "Tracker reacquire dwell ms"),
            (self._trk_default_confidence, "Tracker default confidence"),
            (self._trk_pan_feedback_resolution, "Tracker PAN feedback resolution"),
            (self._trk_tilt_feedback_resolution, "Tracker TILT feedback resolution"),
            (self._trk_pan_tracking_min_velocity, "Tracker PAN minimum tracking move velocity"),
            (self._trk_tilt_tracking_min_velocity, "Tracker TILT minimum tracking move velocity"),
            (self._trk_drive_profile_interval, "Tracker drive profile report interval"),
            (self._trk_drive_profile_window, "Tracker drive profile sample window"),
            (self._trk_drive_profile_motion_threshold, "Tracker drive profile motion threshold"),
            (self._tracking_max_vector_rate, "Tracking max vector rate"),
            (self._tracking_max_vector_accel, "Tracking max vector accel"),
            (self._tracking_max_vector_jerk, "Tracking max vector jerk"),
            (self._tracking_pan_error_sign, "Tracking pan error sign"),
            (self._tracking_tilt_error_sign, "Tracking tilt error sign"),
            (self._font, "Font point size"),
        ]
        for widget, label in labels:
            widget.setToolTip(label)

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
        grid.setContentsMargins(6, 6, 6, 6)
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(14)

        note = QLabel(
            "Note: velocity/accel/decel are entered in deg/s and deg/s^2 and are sent unchanged."
        )
        note.setWordWrap(True)
        grid.addWidget(note, 0, 0, 1, 2)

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
            grid.addWidget(box, 1, col)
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
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.setRowStretch(3, 1)
        w.setLayout(grid)
        return w

    def _tracker_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout()
        note = QLabel(
            "Tracker tuning is split into focused sub-tabs so each control set stays readable on the fixed console layout."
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
        input_group = self._make_compact_form_group(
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
        estimator_group = self._make_compact_form_group(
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
        self._tracking_max_vector_rate = add_float(
            float(getattr(traj, "max_vector_rate_deg_s", 3.0)), minimum=0.01, maximum=1000.0, step=0.1
        )
        self._tracking_max_vector_accel = add_float(
            float(getattr(traj, "max_vector_accel_deg_s2", 4.0)), minimum=0.01, maximum=5000.0, step=0.1
        )
        self._tracking_max_vector_jerk = add_float(
            float(getattr(traj, "max_vector_jerk_deg_s3", 12.0)), minimum=0.01, maximum=20000.0, step=1.0
        )
        trajectory_group = self._make_compact_form_group(
            "Trajectory Limits",
            [
                ("Max PAN rate (deg/s)", self._tracking_max_pan_rate),
                ("Max PAN accel (deg/s^2)", self._tracking_max_pan_accel),
                ("Max PAN jerk (deg/s^3)", self._tracking_max_pan_jerk),
                ("Max TILT rate (deg/s)", self._tracking_max_tilt_rate),
                ("Max TILT accel (deg/s^2)", self._tracking_max_tilt_accel),
                ("Max TILT jerk (deg/s^3)", self._tracking_max_tilt_jerk),
                ("Max vector rate (deg/s)", self._tracking_max_vector_rate),
                ("Max vector accel (deg/s^2)", self._tracking_max_vector_accel),
                ("Max vector jerk (deg/s^3)", self._tracking_max_vector_jerk),
                ("Max following error (deg)", self._tracking_max_following_error),
                ("Command period (s)", self._tracking_command_period),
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
        loss_group = self._make_compact_form_group(
            "Loss And Reacquire",
            [
                ("Confidence min", self._tracking_confidence_min),
                ("Prediction hold (s)", self._tracking_prediction_hold),
                ("Lost rate decay (s)", self._tracking_lost_rate_decay),
                ("Reacquire blend (s)", self._tracking_reacquire_blend),
                ("Divergence error (deg)", self._tracking_divergence_error),
                ("Divergence growth (deg)", self._tracking_divergence_growth),
                ("Divergence cycles", self._tracking_divergence_cycles),
            ],
        )
        cfg = self._cfg.tracker_control
        self._trk_min_cmd_delta = add_float(float(cfg.min_command_delta_deg), minimum=0.0, maximum=100.0)
        self._trk_min_fb_delta = add_float(float(cfg.min_feedback_delta_deg), minimum=0.0, maximum=100.0)
        self._trk_feedback_timeout = add_int(int(cfg.feedback_timeout_ms), minimum=0, maximum=10_000)
        self._trk_shadow_mode = QCheckBox("Shadow mode: compute commands but do not send them")
        self._trk_shadow_mode.setChecked(bool(cfg.shadow_mode))
        self._trk_update_period_ms = add_int(int(cfg.update_period_ms), minimum=10, maximum=1000, step=5)
        self._trk_latency_comp_sec = add_float(float(cfg.latency_comp_sec_default), minimum=0.0, maximum=2.0, step=0.005)
        self._trk_lookahead_sec = add_float(float(cfg.lookahead_sec), minimum=0.0, maximum=2.0, step=0.005)
        self._trk_hold_enter_error = add_float(float(cfg.enter_hold_error_deg), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_hold_exit_error = add_float(float(cfg.exit_hold_error_deg), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_hold_enter_rate = add_float(float(cfg.enter_hold_rate_deg_s), minimum=0.0, maximum=20.0, step=0.01)
        self._trk_hold_exit_rate = add_float(float(cfg.exit_hold_rate_deg_s), minimum=0.0, maximum=20.0, step=0.01)
        self._trk_full_gain_error = add_float(float(cfg.full_gain_error_deg), minimum=0.01, maximum=30.0, step=0.01)
        self._trk_pan_kp_min = add_float(float(cfg.pan_kp_min), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_pan_kp_max = add_float(float(cfg.pan_kp_max), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_tilt_kp_min = add_float(float(cfg.tilt_kp_min), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_tilt_kp_max = add_float(float(cfg.tilt_kp_max), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_pan_kd = add_float(float(cfg.pan_kd), minimum=0.0, maximum=10.0, step=0.001)
        self._trk_tilt_kd = add_float(float(cfg.tilt_kd), minimum=0.0, maximum=10.0, step=0.001)
        self._trk_pan_ki = add_float(float(cfg.pan_ki), minimum=0.0, maximum=10.0, step=0.001)
        self._trk_tilt_ki = add_float(float(cfg.tilt_ki), minimum=0.0, maximum=10.0, step=0.001)
        self._trk_pan_integral_limit = add_float(float(cfg.pan_integral_limit_deg), minimum=0.0, maximum=20.0, step=0.01)
        self._trk_tilt_integral_limit = add_float(float(cfg.tilt_integral_limit_deg), minimum=0.0, maximum=20.0, step=0.01)
        self._trk_pan_ff_gain = add_float(float(cfg.pan_ff_gain), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_tilt_ff_gain = add_float(float(cfg.tilt_ff_gain), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_ff_min_rate = add_float(float(cfg.ff_min_rate_deg_s), minimum=0.0, maximum=20.0, step=0.01)
        self._trk_ff_full_rate = add_float(float(cfg.ff_full_rate_deg_s), minimum=0.01, maximum=50.0, step=0.01)
        self._trk_tracker_jump_reject = add_float(float(cfg.tracker_jump_reject_deg), minimum=0.0, maximum=30.0, step=0.01)
        self._trk_tracker_max_age = add_int(int(cfg.tracker_max_age_ms), minimum=1, maximum=5000, step=5)
        self._trk_authority_ramp = add_float(float(cfg.authority_ramp_sec), minimum=0.0, maximum=10.0, step=0.01)
        self._trk_reacquire_dwell = add_int(int(cfg.reacquire_dwell_ms), minimum=0, maximum=5000, step=10)
        self._trk_release_deadband_pan = add_float(
            float(cfg.release_deadband_pan_deg), minimum=0.0, maximum=10.0, step=0.01
        )
        self._trk_release_deadband_tilt = add_float(
            float(cfg.release_deadband_tilt_deg), minimum=0.0, maximum=10.0, step=0.01
        )
        self._trk_default_confidence = add_float(float(cfg.default_tracker_confidence), minimum=0.0, maximum=1.0, step=0.01)
        self._trk_ff_tau = add_float(float(cfg.ff_rate_filter_tau_sec), minimum=0.001, maximum=5.0, step=0.01)
        self._trk_ff_stability = add_float(float(cfg.ff_stability_rate_deg_s), minimum=0.001, maximum=20.0, step=0.01)
        self._trk_ff_conf_ramp = add_float(float(cfg.ff_confidence_ramp_sec), minimum=0.001, maximum=10.0, step=0.01)
        self._trk_pan_feedback_resolution = add_float(float(cfg.pan_feedback_resolution_deg), minimum=0.0, maximum=10.0, step=0.001)
        self._trk_tilt_feedback_resolution = add_float(float(cfg.tilt_feedback_resolution_deg), minimum=0.0, maximum=10.0, step=0.001)
        self._trk_pan_tracking_min_velocity = add_float(float(cfg.pan_tracking_min_move_velocity_deg_s), minimum=0.0, maximum=50.0, step=0.01)
        self._trk_tilt_tracking_min_velocity = add_float(float(cfg.tilt_tracking_min_move_velocity_deg_s), minimum=0.0, maximum=50.0, step=0.01)
        self._trk_vector_dispatch_window_ms = add_int(
            int(getattr(cfg, "vector_dispatch_window_ms", 10)), minimum=0, maximum=200, step=1
        )
        self._trk_vector_priority_rate = add_float(
            float(getattr(cfg, "vector_priority_rate_deg_s", 4.0)), minimum=0.0, maximum=20.0, step=0.1
        )
        self._trk_vector_rebalance_streak = add_int(
            int(getattr(cfg, "vector_rebalance_streak_threshold", 2)), minimum=1, maximum=20, step=1
        )
        self._trk_vector_rebalance_margin = add_float(
            float(getattr(cfg, "vector_rebalance_score_margin", 0.85)), minimum=0.0, maximum=10.0, step=0.05
        )
        self._trk_vector_max_wait_cycles = add_int(
            int(getattr(cfg, "vector_max_wait_cycles", 2)), minimum=0, maximum=10, step=1
        )
        self._trk_vector_plan_hold_cycles = add_int(
            int(getattr(cfg, "vector_plan_hold_cycles", 2)), minimum=0, maximum=10, step=1
        )
        self._trk_vector_plan_hold_min_error = add_float(
            float(getattr(cfg, "vector_plan_hold_min_error_deg", 0.05)), minimum=0.0, maximum=2.0, step=0.01
        )
        self._trk_vector_command_delta_scale = add_float(
            float(getattr(cfg, "vector_command_delta_scale", 0.65)), minimum=0.1, maximum=1.0, step=0.05
        )
        self._trk_vector_command_delta_recent_ms = add_int(
            int(getattr(cfg, "vector_command_delta_recent_ms", 120)), minimum=0, maximum=1000, step=5
        )
        self._trk_vector_max_target_offset = add_float(
            float(getattr(cfg, "vector_max_target_offset_deg", 0.35)), minimum=0.05, maximum=5.0, step=0.01
        )
        self._trk_deadband_pan = add_float(float(cfg.deadband_pan_deg), minimum=0.0, maximum=5.0, step=0.01)
        self._trk_deadband_tilt = add_float(float(cfg.deadband_tilt_deg), minimum=0.0, maximum=5.0, step=0.01)
        self._trk_max_step_pan = add_float(float(cfg.max_step_pan_deg), minimum=0.0, maximum=30.0, step=0.1)
        self._trk_max_step_tilt = add_float(float(cfg.max_step_tilt_deg), minimum=0.0, maximum=30.0, step=0.1)
        self._trk_max_rate_pan = add_float(float(cfg.max_rate_pan_deg_s), minimum=0.0, maximum=100.0, step=0.1)
        self._trk_max_rate_tilt = add_float(float(cfg.max_rate_tilt_deg_s), minimum=0.0, maximum=100.0, step=0.1)
        self._trk_legacy_ff_gain_pan = add_float(float(cfg.ff_gain_pan), minimum=0.0, maximum=5.0, step=0.01)
        self._trk_legacy_ff_gain_tilt = add_float(float(cfg.ff_gain_tilt), minimum=0.0, maximum=5.0, step=0.01)
        self._trk_velocity_filter_alpha = add_float(float(cfg.velocity_filter_alpha), minimum=0.0, maximum=1.0, step=0.01)
        self._trk_error_filter_alpha = add_float(float(cfg.error_filter_alpha), minimum=0.0, maximum=1.0, step=0.01)
        self._trk_prediction_lookahead_ms = add_int(int(cfg.prediction_lookahead_ms), minimum=0, maximum=500, step=5)
        self._trk_require_feedback_advance = QCheckBox("Require feedback advance")
        self._trk_require_feedback_advance.setChecked(bool(cfg.require_feedback_advance))
        self._trk_drive_profile_enabled = QCheckBox("Enable drive command profiling")
        self._trk_drive_profile_enabled.setChecked(bool(cfg.drive_profile_enabled))
        self._trk_drive_profile_interval = add_float(float(cfg.drive_profile_report_interval_sec), minimum=0.1, maximum=60.0, step=0.1)
        self._trk_drive_profile_window = add_int(int(cfg.drive_profile_sample_window), minimum=1, maximum=10000, step=1)
        self._trk_drive_profile_motion_threshold = add_float(float(cfg.drive_profile_motion_threshold_deg), minimum=0.0, maximum=10.0, step=0.001)
        runtime_group = self._make_compact_form_group(
            "Visual Rate Runtime",
            [
                ("", self._trk_shadow_mode),
                ("Update period (ms)", self._trk_update_period_ms),
                ("Min command delta (deg)", self._trk_min_cmd_delta),
                ("Min feedback delta (deg)", self._trk_min_fb_delta),
                ("Feedback timeout (ms)", self._trk_feedback_timeout),
                ("Latency compensation (s)", self._trk_latency_comp_sec),
                ("Lookahead (s)", self._trk_lookahead_sec),
            ],
        )
        controller_group = self._make_compact_form_group(
            "Visual Rate Controller",
            [
                ("Enter hold error (deg)", self._trk_hold_enter_error),
                ("Exit hold error (deg)", self._trk_hold_exit_error),
                ("Enter hold rate (deg/s)", self._trk_hold_enter_rate),
                ("Exit hold rate (deg/s)", self._trk_hold_exit_rate),
                ("Full gain error (deg)", self._trk_full_gain_error),
                ("PAN kp min / max", self._stack_row([self._trk_pan_kp_min, self._trk_pan_kp_max])),
                ("TILT kp min / max", self._stack_row([self._trk_tilt_kp_min, self._trk_tilt_kp_max])),
                ("PAN kd / ki", self._stack_row([self._trk_pan_kd, self._trk_pan_ki])),
                ("TILT kd / ki", self._stack_row([self._trk_tilt_kd, self._trk_tilt_ki])),
                ("PAN int lim / ff", self._stack_row([self._trk_pan_integral_limit, self._trk_pan_ff_gain])),
                ("TILT int lim / ff", self._stack_row([self._trk_tilt_integral_limit, self._trk_tilt_ff_gain])),
                ("FF min / full rate", self._stack_row([self._trk_ff_min_rate, self._trk_ff_full_rate])),
                ("PAN/TILT release deadband", self._stack_row([self._trk_release_deadband_pan, self._trk_release_deadband_tilt])),
                ("Jump reject (deg)", self._trk_tracker_jump_reject),
                ("Tracker max age (ms)", self._trk_tracker_max_age),
                ("Authority ramp (s)", self._trk_authority_ramp),
                ("Reacquire dwell (ms)", self._trk_reacquire_dwell),
            ],
        )
        controller_advanced_group = self._make_compact_form_group(
            "Controller Advanced",
            [
                ("FF filter tau / stability", self._stack_row([self._trk_ff_tau, self._trk_ff_stability])),
                ("FF confidence ramp (s)", self._trk_ff_conf_ramp),
            ],
            columns=1,
        )
        legacy_slew_warning = QLabel(
            "⚠ prediction_lookahead_ms and latency_comp_sec_default (Visual Rate tab) are both active simultaneously "
            "and stack — reducing one requires compensating the other to avoid total lead mismatch."
        )
        dispatch_group = self._make_compact_form_group(
            "One-Command Dispatch",
            [
                ("Vector batch window (ms)", self._trk_vector_dispatch_window_ms),
                ("Vector priority rate (deg/s)", self._trk_vector_priority_rate),
                ("Rebalance streak threshold", self._trk_vector_rebalance_streak),
                ("Rebalance score margin", self._trk_vector_rebalance_margin),
                ("Max wait cycles", self._trk_vector_max_wait_cycles),
                ("Plan hold cycles", self._trk_vector_plan_hold_cycles),
                ("Plan hold min error (deg)", self._trk_vector_plan_hold_min_error),
                ("Vector cmd delta scale", self._trk_vector_command_delta_scale),
                ("Vector cmd delta recent (ms)", self._trk_vector_command_delta_recent_ms),
                ("Vector max target offset (deg)", self._trk_vector_max_target_offset),
            ],
            columns=1,
        )
        legacy_slew_warning.setWordWrap(True)
        legacy_slew_group = self._make_compact_form_group(
            "Legacy Slew Tuning",
            [
                ("Default tracker confidence", self._trk_default_confidence),
                ("PAN feedback resolution (deg)", self._trk_pan_feedback_resolution),
                ("TILT feedback resolution (deg)", self._trk_tilt_feedback_resolution),
                ("PAN max step (deg)", self._trk_max_step_pan),
                ("TILT max step (deg)", self._trk_max_step_tilt),
                ("PAN max rate (deg/s)", self._trk_max_rate_pan),
                ("TILT max rate (deg/s)", self._trk_max_rate_tilt),
                ("PAN FF gain (legacy slew)", self._trk_legacy_ff_gain_pan),
                ("TILT FF gain (legacy slew)", self._trk_legacy_ff_gain_tilt),
                ("Velocity filter alpha", self._trk_velocity_filter_alpha),
                ("Error filter alpha", self._trk_error_filter_alpha),
                ("", legacy_slew_warning),
                ("Prediction lookahead (ms)", self._trk_prediction_lookahead_ms),
                ("", self._trk_require_feedback_advance),
                ("PAN deadband (deg)", self._trk_deadband_pan),
                ("TILT deadband (deg)", self._trk_deadband_tilt),
                ("PAN track min velocity (deg/s)", self._trk_pan_tracking_min_velocity),
                ("TILT track min velocity (deg/s)", self._trk_tilt_tracking_min_velocity),
            ],
            columns=2,
        )
        drive_profile_group = self._make_compact_form_group(
            "Drive Profiling",
            [
                ("", self._trk_drive_profile_enabled),
                ("Report interval (s)", self._trk_drive_profile_interval),
                ("Sample window", self._trk_drive_profile_window),
                ("Motion threshold (deg)", self._trk_drive_profile_motion_threshold),
            ],
            columns=1,
        )

        tracker_tabs = QTabWidget()
        tracker_tabs.tabBar().setExpanding(True)
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [telemetry_group, runtime_group],
                ]
            ),
            "Overview",
        )
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [legacy_slew_group, dispatch_group],
                ]
            ),
            "Legacy Slew",
        )
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [input_group, estimator_group],
                ]
            ),
            "Input",
        )
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [trajectory_group, None],
                ]
            ),
            "Trajectory",
        )
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [controller_group, None],
                ]
            ),
            "Controller",
        )
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [controller_advanced_group, drive_profile_group],
                ]
            ),
            "Advanced",
        )
        tracker_tabs.addTab(
            self._make_grid_page(
                [
                    [loss_group, None],
                ]
            ),
            "Recovery",
        )
        lay.addWidget(tracker_tabs, 1)
        w.setLayout(lay)
        self._set_tracker_tooltips()
        return w

    def _stack_row(self, widgets: list[QWidget]) -> QWidget:
        row = QWidget()
        layout = QHBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        for widget in widgets:
            layout.addWidget(widget)
        row.setLayout(layout)
        return row

    def _make_form_group(self, title: str, rows: list[tuple[str, QWidget]]) -> QGroupBox:
        grp = QGroupBox(title)
        form = QFormLayout()
        form.setContentsMargins(10, 10, 10, 10)
        form.setHorizontalSpacing(18)
        form.setVerticalSpacing(10)
        for label, widget in rows:
            form.addRow(label, widget)
        grp.setLayout(form)
        return grp

    def _make_compact_form_group(
        self,
        title: str,
        rows: list[tuple[str, QWidget]],
        *,
        columns: int = 2,
    ) -> QGroupBox:
        grp = QGroupBox(title)
        layout = QHBoxLayout()
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(16)
        chunk_size = max(1, (len(rows) + columns - 1) // columns)
        for start in range(0, len(rows), chunk_size):
            form = QFormLayout()
            form.setContentsMargins(0, 0, 0, 0)
            form.setHorizontalSpacing(18)
            form.setVerticalSpacing(10)
            for label, widget in rows[start:start + chunk_size]:
                form.addRow(label, widget)
            column_widget = QWidget()
            column_widget.setLayout(form)
            layout.addWidget(column_widget, 1)
        grp.setLayout(layout)
        return grp

    def _make_grid_page(self, rows: list[list[QWidget | None]]) -> QWidget:
        page = QWidget()
        layout = QGridLayout()
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setHorizontalSpacing(14)
        layout.setVerticalSpacing(14)
        max_columns = max((len(row) for row in rows), default=0)
        for row_index, row in enumerate(rows):
            for col_index, widget in enumerate(row):
                if widget is None:
                    continue
                layout.addWidget(
                    widget,
                    row_index,
                    col_index,
                    alignment=Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop,
                )
        for col_index in range(max_columns):
            layout.setColumnStretch(col_index, 1)
        layout.setRowStretch(len(rows), 1)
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
            self._trk_release_deadband_pan: (
                "PAN settle deadband used by tracker dispatch gating. Raise it if PAN chatters near center."
            ),
            self._trk_release_deadband_tilt: (
                "TILT settle deadband used by tracker dispatch gating. Raise it if TILT chatters near center."
            ),
            self._trk_default_confidence: (
                "Fallback confidence used by the legacy slew path when tracker telemetry does not provide a valid value."
            ),
            self._trk_pan_feedback_resolution: (
                "Smallest PAN encoder change the legacy slew logic should treat as real feedback motion."
            ),
            self._trk_tilt_feedback_resolution: (
                "Smallest TILT encoder change the legacy slew logic should treat as real feedback motion."
            ),
            self._trk_max_step_pan: (
                "Maximum PAN target step per legacy slew update. Lower values smooth commands but increase lag."
            ),
            self._trk_max_step_tilt: (
                "Maximum TILT target step per legacy slew update. Lower values smooth commands but increase lag."
            ),
            self._trk_max_rate_pan: (
                "Legacy slew PAN rate clamp. This is separate from the visual-rate trajectory limit."
            ),
            self._trk_max_rate_tilt: (
                "Legacy slew TILT rate clamp. This is separate from the visual-rate trajectory limit."
            ),
            self._trk_legacy_ff_gain_pan: (
                "Legacy slew PAN feed-forward gain used with prediction_lookahead_ms."
            ),
            self._trk_legacy_ff_gain_tilt: (
                "Legacy slew TILT feed-forward gain used with prediction_lookahead_ms."
            ),
            self._trk_velocity_filter_alpha: (
                "Smoothing alpha for the legacy slew velocity estimate. Higher values react faster but amplify noise."
            ),
            self._trk_error_filter_alpha: (
                "Smoothing alpha for legacy slew error filtering. Higher values reduce lag but pass more jitter."
            ),
            self._trk_prediction_lookahead_ms: (
                "Extra lead time used by the legacy slew tracker service. Raising it increases target pre-shift."
            ),
            self._trk_require_feedback_advance: (
                "Hold the next legacy slew command until fresh feedback arrives from the previous one."
            ),
            self._trk_deadband_pan: (
                "PAN deadband in the legacy slew tracker path. Raise it to suppress low-speed chatter."
            ),
            self._trk_deadband_tilt: (
                "TILT deadband in the legacy slew tracker path. Raise it to suppress low-speed chatter."
            ),
            self._trk_pan_tracking_min_velocity: (
                "Minimum commanded PAN move velocity for legacy tracker-driven position moves."
            ),
            self._trk_tilt_tracking_min_velocity: (
                "Minimum commanded TILT move velocity for legacy tracker-driven position moves."
            ),
            self._trk_drive_profile_enabled: (
                "Enable collection of tracker drive command / acknowledgement timing samples."
            ),
            self._trk_drive_profile_interval: (
                "How often the tracker drive profiler emits a summary report."
            ),
            self._trk_drive_profile_window: (
                "Number of recent samples retained by the tracker drive profiler."
            ),
            self._trk_drive_profile_motion_threshold: (
                "Minimum commanded move magnitude counted as motion by the tracker drive profiler."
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
            self._tracker_group,
            self._tracker_port,
            self._tracker_iface,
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
            self._tracking_max_pan_rate,
            self._tracking_max_pan_accel,
            self._tracking_max_pan_jerk,
            self._tracking_max_tilt_rate,
            self._tracking_max_tilt_accel,
            self._tracking_max_tilt_jerk,
            self._tracking_max_following_error,
            self._tracking_command_period,
            self._tracking_confidence_min,
            self._tracking_prediction_hold,
            self._tracking_lost_rate_decay,
            self._tracking_reacquire_blend,
            self._tracking_divergence_error,
            self._tracking_divergence_growth,
            self._tracking_divergence_cycles,
            self._trk_min_cmd_delta,
            self._trk_min_fb_delta,
            self._trk_feedback_timeout,
            self._trk_shadow_mode,
            self._trk_default_confidence,
            self._trk_update_period_ms,
            self._trk_latency_comp_sec,
            self._trk_lookahead_sec,
            self._trk_hold_enter_error,
            self._trk_hold_exit_error,
            self._trk_hold_enter_rate,
            self._trk_hold_exit_rate,
            self._trk_full_gain_error,
            self._trk_pan_kp_min,
            self._trk_pan_kp_max,
            self._trk_tilt_kp_min,
            self._trk_tilt_kp_max,
            self._trk_pan_kd,
            self._trk_tilt_kd,
            self._trk_pan_ff_gain,
            self._trk_tilt_ff_gain,
            self._trk_ff_min_rate,
            self._trk_ff_full_rate,
            self._trk_ff_tau,
            self._trk_ff_stability,
            self._trk_ff_conf_ramp,
            self._trk_tracker_jump_reject,
            self._trk_tracker_max_age,
            self._trk_authority_ramp,
            self._trk_reacquire_dwell,
            self._trk_deadband_pan,
            self._trk_deadband_tilt,
            self._trk_release_deadband_pan,
            self._trk_release_deadband_tilt,
            self._trk_max_step_pan,
            self._trk_max_step_tilt,
            self._trk_max_rate_pan,
            self._trk_max_rate_tilt,
            self._trk_legacy_ff_gain_pan,
            self._trk_legacy_ff_gain_tilt,
            self._trk_velocity_filter_alpha,
            self._trk_error_filter_alpha,
            self._trk_prediction_lookahead_ms,
            self._trk_require_feedback_advance,
            self._trk_pan_feedback_resolution,
            self._trk_tilt_feedback_resolution,
            self._trk_pan_tracking_min_velocity,
            self._trk_tilt_tracking_min_velocity,
            self._trk_drive_profile_enabled,
            self._trk_drive_profile_interval,
            self._trk_drive_profile_window,
            self._trk_drive_profile_motion_threshold,
            self._tracking_max_vector_rate,
            self._tracking_max_vector_accel,
            self._tracking_max_vector_jerk,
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
            elif isinstance(widget, QLineEdit):
                widget.editingFinished.connect(self._schedule_live_apply)

    def _schedule_live_apply(self, *_args) -> None:
        if not self._live_apply_enabled or self._live_apply_guard:
            return
        self._live_apply_timer.start(self._live_apply_delay_ms)

    def _apply_from_button(self) -> None:
        self.apply(manual=True)

    def _flush_pending_live_apply(self) -> None:
        if not self._live_apply_enabled or self._live_apply_guard:
            return
        self._live_apply_guard = True
        try:
            self.apply(manual=False)
        finally:
            self._live_apply_guard = False

    def _tracking_tuning_signature(self, cfg: AppConfig) -> tuple:
        return (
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
            float(cfg.tracking_trajectory.max_pan_rate_deg_s),
            float(cfg.tracking_trajectory.max_pan_accel_deg_s2),
            float(cfg.tracking_trajectory.max_pan_jerk_deg_s3),
            float(cfg.tracking_trajectory.max_tilt_rate_deg_s),
            float(cfg.tracking_trajectory.max_tilt_accel_deg_s2),
            float(cfg.tracking_trajectory.max_tilt_jerk_deg_s3),
            float(cfg.tracking_trajectory.max_vector_rate_deg_s),
            float(cfg.tracking_trajectory.max_vector_accel_deg_s2),
            float(cfg.tracking_trajectory.max_vector_jerk_deg_s3),
            float(cfg.tracking_trajectory.max_following_error_deg),
            float(cfg.tracking_trajectory.command_period_sec),
            float(cfg.tracking_loss.confidence_min),
            float(cfg.tracking_loss.prediction_hold_time_sec),
            float(cfg.tracking_loss.lost_rate_decay_time_sec),
            float(cfg.tracking_loss.reacquire_blend_time_sec),
            float(cfg.tracking_loss.divergence_error_deg),
            float(cfg.tracking_loss.divergence_growth_deg),
            int(cfg.tracking_loss.divergence_cycles),
            bool(cfg.tracker_control.shadow_mode),
            float(cfg.tracker_control.default_tracker_confidence),
            int(cfg.tracker_control.update_period_ms),
            float(cfg.tracker_control.latency_comp_sec_default),
            float(cfg.tracker_control.lookahead_sec),
            float(cfg.tracker_control.enter_hold_error_deg),
            float(cfg.tracker_control.exit_hold_error_deg),
            float(cfg.tracker_control.enter_hold_rate_deg_s),
            float(cfg.tracker_control.exit_hold_rate_deg_s),
            float(cfg.tracker_control.full_gain_error_deg),
            float(cfg.tracker_control.pan_kp_min),
            float(cfg.tracker_control.pan_kp_max),
            float(cfg.tracker_control.tilt_kp_min),
            float(cfg.tracker_control.tilt_kp_max),
            float(cfg.tracker_control.pan_kd),
            float(cfg.tracker_control.tilt_kd),
            float(cfg.tracker_control.pan_ff_gain),
            float(cfg.tracker_control.tilt_ff_gain),
            float(cfg.tracker_control.ff_min_rate_deg_s),
            float(cfg.tracker_control.ff_full_rate_deg_s),
            float(cfg.tracker_control.ff_rate_filter_tau_sec),
            float(cfg.tracker_control.ff_stability_rate_deg_s),
            float(cfg.tracker_control.ff_confidence_ramp_sec),
            float(cfg.tracker_control.tracker_jump_reject_deg),
            int(cfg.tracker_control.tracker_max_age_ms),
            float(cfg.tracker_control.authority_ramp_sec),
            int(cfg.tracker_control.reacquire_dwell_ms),
            float(cfg.tracker_control.deadband_pan_deg),
            float(cfg.tracker_control.deadband_tilt_deg),
            float(cfg.tracker_control.release_deadband_pan_deg),
            float(cfg.tracker_control.release_deadband_tilt_deg),
            float(cfg.tracker_control.min_command_delta_deg),
            float(cfg.tracker_control.min_feedback_delta_deg),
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
            float(cfg.tracker_control.pan_feedback_resolution_deg),
            float(cfg.tracker_control.tilt_feedback_resolution_deg),
            float(cfg.tracker_control.pan_tracking_min_move_velocity_deg_s),
            float(cfg.tracker_control.tilt_tracking_min_move_velocity_deg_s),
            int(getattr(cfg.tracker_control, "vector_dispatch_window_ms", 10)),
            float(getattr(cfg.tracker_control, "vector_priority_rate_deg_s", 4.0)),
            int(getattr(cfg.tracker_control, "vector_rebalance_streak_threshold", 2)),
            float(getattr(cfg.tracker_control, "vector_rebalance_score_margin", 0.85)),
            int(getattr(cfg.tracker_control, "vector_max_wait_cycles", 2)),
            int(getattr(cfg.tracker_control, "vector_plan_hold_cycles", 2)),
            float(getattr(cfg.tracker_control, "vector_plan_hold_min_error_deg", 0.05)),
            float(getattr(cfg.tracker_control, "vector_command_delta_scale", 0.65)),
            int(getattr(cfg.tracker_control, "vector_command_delta_recent_ms", 120)),
            float(getattr(cfg.tracker_control, "vector_max_target_offset_deg", 0.35)),
            int(cfg.tracker_control.feedback_timeout_ms),
            bool(cfg.tracker_control.drive_profile_enabled),
            float(cfg.tracker_control.drive_profile_report_interval_sec),
            int(cfg.tracker_control.drive_profile_sample_window),
            float(cfg.tracker_control.drive_profile_motion_threshold_deg),
        )

    def apply(self, manual: bool = True) -> None:
        self._live_apply_timer.stop()
        prev_sim = bool(self._cfg.app.simulated_telemetry)
        prev_transport = (
            str(self._cfg.transport.group_addr),
            int(self._cfg.transport.port),
            str(self._cfg.transport.iface),
            bool(self._cfg.transport.loopback),
            int(self._cfg.transport.staleness_ms),
            int(self._cfg.transport.recvbuf_bytes),
            bool(self._cfg.transport.drop_stale),
            bool(self._cfg.transport.drop_out_of_order),
            bool(self._cfg.command_tcp.enabled),
            str(self._cfg.command_tcp.lcu_ip),
            int(self._cfg.command_tcp.lcu_port),
            str(self._cfg.command_tcp.bind_ip),
            int(self._cfg.command_tcp.connect_timeout_ms),
            int(self._cfg.command_tcp.reconnect_delay_ms),
            tuple(int(v) for v in self._cfg.topics.telemetry_topic_ids),
        )
        prev_command_tcp = (
            bool(self._cfg.command_tcp.enabled),
            str(self._cfg.command_tcp.lcu_ip),
            int(self._cfg.command_tcp.lcu_port),
            str(self._cfg.command_tcp.bind_ip),
            int(self._cfg.command_tcp.connect_timeout_ms),
            int(self._cfg.command_tcp.reconnect_delay_ms),
        )
        prev_telemetry_paths = (
            str(self._cfg.telemetry.pan_axis_state_path),
            str(self._cfg.telemetry.pan_fault_status_path),
            str(self._cfg.telemetry.tilt_axis_state_path),
            str(self._cfg.telemetry.tilt_fault_status_path),
            str(self._cfg.telemetry.pan_actual_deg_path),
            str(self._cfg.telemetry.tilt_actual_deg_path),
            bool(self._cfg.telemetry.allow_target_pos_as_actual_feedback),
        )
        prev_tracker_transport = (
            bool(self._cfg.tracker_telemetry.enabled),
            str(self._cfg.tracker_telemetry.group_addr),
            int(self._cfg.tracker_telemetry.port),
            str(self._cfg.tracker_telemetry.iface),
            bool(self._cfg.tracker_telemetry.loopback),
            int(self._cfg.tracker_telemetry.staleness_ms),
        )
        prev_camera_transport = (
            bool(self._cfg.camera_telemetry.enabled),
            str(self._cfg.camera_telemetry.group_addr),
            int(self._cfg.camera_telemetry.port),
            str(self._cfg.camera_telemetry.iface),
            bool(self._cfg.camera_telemetry.loopback),
            int(self._cfg.camera_telemetry.staleness_ms),
        )
        prev_imu_transport = (
            bool(self._cfg.imu_telemetry.enabled),
            str(self._cfg.imu_telemetry.group_addr),
            int(self._cfg.imu_telemetry.port),
            str(self._cfg.imu_telemetry.iface),
            bool(self._cfg.imu_telemetry.loopback),
            int(self._cfg.imu_telemetry.staleness_ms),
            str(self._cfg.imu_telemetry.root_topic),
        )
        prev_panel_io = (
            bool(self._cfg.panel_io.enabled),
            str(self._cfg.panel_io.group_addr),
            int(self._cfg.panel_io.port),
            str(self._cfg.panel_io.iface),
            bool(self._cfg.panel_io.loopback),
            int(self._cfg.panel_io.staleness_ms),
        )
        prev_wcs_status = (
            bool(self._cfg.wcs_status_multicast.enabled),
            str(self._cfg.wcs_status_multicast.group_addr),
            int(self._cfg.wcs_status_multicast.port),
            str(self._cfg.wcs_status_multicast.iface),
            bool(self._cfg.wcs_status_multicast.loopback),
            int(self._cfg.wcs_status_multicast.ttl),
            int(self._cfg.wcs_status_multicast.cadence_ms),
            int(self._cfg.wcs_status_multicast.topic_id),
            str(self._cfg.wcs_status_multicast.source),
            str(self._cfg.wcs_status_multicast.instance),
        )
        prev_dio = (
            int(self._cfg.dio.pan_limit_min_di),
            int(self._cfg.dio.pan_limit_max_di),
            int(self._cfg.dio.tilt_limit_min_di),
            int(self._cfg.dio.tilt_limit_max_di),
        )
        prev_safety = tuple(str(v) for v in self._cfg.safety.critical_fault_fields)
        prev_ui = (int(self._cfg.ui.font_point_size), str(self._cfg.ui.theme))
        prev_js = (
            bool(self._cfg.joystick.enabled),
            str(getattr(self._cfg.joystick, "joystick_type", "APEM") or "APEM").upper(),
            int(self._cfg.joystick.poll_hz),
            int(self._cfg.joystick.device_index),
            str(getattr(self._cfg.joystick, "multicast_group_addr", "")),
            int(getattr(self._cfg.joystick, "multicast_port", 0)),
            str(getattr(self._cfg.joystick, "multicast_iface", "")),
            bool(getattr(self._cfg.joystick, "multicast_loopback", True)),
            int(getattr(self._cfg.joystick, "multicast_staleness_ms", 0)),
            float(getattr(self._cfg.joystick_pan, "deadband", 0.0)),
            float(getattr(self._cfg.joystick_pan, "velocity", self._cfg.drive_pan.velocity)),
            float(getattr(self._cfg.joystick_pan, "accel", self._cfg.drive_pan.accel)),
            float(getattr(self._cfg.joystick_pan, "decel", self._cfg.drive_pan.decel)),
            float(getattr(self._cfg.joystick_tilt, "deadband", 0.0)),
            float(getattr(self._cfg.joystick_tilt, "velocity", self._cfg.drive_tilt.velocity)),
            float(getattr(self._cfg.joystick_tilt, "accel", self._cfg.drive_tilt.accel)),
            float(getattr(self._cfg.joystick_tilt, "decel", self._cfg.drive_tilt.decel)),
            tuple(sorted((int(k), str(v)) for k, v in self._cfg.joystick_buttons.items())),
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
            bool(candidate.transport.loopback),
            int(candidate.transport.staleness_ms),
            int(candidate.transport.recvbuf_bytes),
            bool(candidate.transport.drop_stale),
            bool(candidate.transport.drop_out_of_order),
            bool(candidate.command_tcp.enabled),
            str(candidate.command_tcp.lcu_ip),
            int(candidate.command_tcp.lcu_port),
            str(candidate.command_tcp.bind_ip),
            int(candidate.command_tcp.connect_timeout_ms),
            int(candidate.command_tcp.reconnect_delay_ms),
            tuple(int(v) for v in candidate.topics.telemetry_topic_ids),
        )
        command_tcp_restart_required = prev_command_tcp != (
            bool(candidate.command_tcp.enabled),
            str(candidate.command_tcp.lcu_ip),
            int(candidate.command_tcp.lcu_port),
            str(candidate.command_tcp.bind_ip),
            int(candidate.command_tcp.connect_timeout_ms),
            int(candidate.command_tcp.reconnect_delay_ms),
        )
        telemetry_path_restart_required = prev_telemetry_paths != (
            str(candidate.telemetry.pan_axis_state_path),
            str(candidate.telemetry.pan_fault_status_path),
            str(candidate.telemetry.tilt_axis_state_path),
            str(candidate.telemetry.tilt_fault_status_path),
            str(candidate.telemetry.pan_actual_deg_path),
            str(candidate.telemetry.tilt_actual_deg_path),
            bool(candidate.telemetry.allow_target_pos_as_actual_feedback),
        )
        tracker_transport_restart_required = prev_tracker_transport != (
            bool(candidate.tracker_telemetry.enabled),
            str(candidate.tracker_telemetry.group_addr),
            int(candidate.tracker_telemetry.port),
            str(candidate.tracker_telemetry.iface),
            bool(candidate.tracker_telemetry.loopback),
            int(candidate.tracker_telemetry.staleness_ms),
        )
        camera_transport_restart_required = prev_camera_transport != (
            bool(candidate.camera_telemetry.enabled),
            str(candidate.camera_telemetry.group_addr),
            int(candidate.camera_telemetry.port),
            str(candidate.camera_telemetry.iface),
            bool(candidate.camera_telemetry.loopback),
            int(candidate.camera_telemetry.staleness_ms),
        )
        imu_transport_restart_required = prev_imu_transport != (
            bool(candidate.imu_telemetry.enabled),
            str(candidate.imu_telemetry.group_addr),
            int(candidate.imu_telemetry.port),
            str(candidate.imu_telemetry.iface),
            bool(candidate.imu_telemetry.loopback),
            int(candidate.imu_telemetry.staleness_ms),
            str(candidate.imu_telemetry.root_topic),
        )
        panel_io_restart_required = prev_panel_io != (
            bool(candidate.panel_io.enabled),
            str(candidate.panel_io.group_addr),
            int(candidate.panel_io.port),
            str(candidate.panel_io.iface),
            bool(candidate.panel_io.loopback),
            int(candidate.panel_io.staleness_ms),
        )
        wcs_status_restart_required = prev_wcs_status != (
            bool(candidate.wcs_status_multicast.enabled),
            str(candidate.wcs_status_multicast.group_addr),
            int(candidate.wcs_status_multicast.port),
            str(candidate.wcs_status_multicast.iface),
            bool(candidate.wcs_status_multicast.loopback),
            int(candidate.wcs_status_multicast.ttl),
            int(candidate.wcs_status_multicast.cadence_ms),
            int(candidate.wcs_status_multicast.topic_id),
            str(candidate.wcs_status_multicast.source),
            str(candidate.wcs_status_multicast.instance),
        )
        imu_restart_required = str(self._cfg.imu_telemetry.root_topic) != str(candidate.imu_telemetry.root_topic)
        dio_changed = prev_dio != (
            int(candidate.dio.pan_limit_min_di),
            int(candidate.dio.pan_limit_max_di),
            int(candidate.dio.tilt_limit_min_di),
            int(candidate.dio.tilt_limit_max_di),
        )
        safety_changed = prev_safety != tuple(str(v) for v in candidate.safety.critical_fault_fields)
        ui_changed = prev_ui != (int(candidate.ui.font_point_size), str(candidate.ui.theme))
        joystick_restart_required = prev_js != (
            bool(candidate.joystick.enabled),
            str(getattr(candidate.joystick, "joystick_type", "APEM") or "APEM").upper(),
            int(candidate.joystick.poll_hz),
            int(candidate.joystick.device_index),
            str(getattr(candidate.joystick, "multicast_group_addr", "")),
            int(getattr(candidate.joystick, "multicast_port", 0)),
            str(getattr(candidate.joystick, "multicast_iface", "")),
            bool(getattr(candidate.joystick, "multicast_loopback", True)),
            int(getattr(candidate.joystick, "multicast_staleness_ms", 0)),
            float(getattr(candidate.joystick_pan, "deadband", 0.0)),
            float(getattr(candidate.joystick_pan, "velocity", candidate.drive_pan.velocity)),
            float(getattr(candidate.joystick_pan, "accel", candidate.drive_pan.accel)),
            float(getattr(candidate.joystick_pan, "decel", candidate.drive_pan.decel)),
            float(getattr(candidate.joystick_tilt, "deadband", 0.0)),
            float(getattr(candidate.joystick_tilt, "velocity", candidate.drive_tilt.velocity)),
            float(getattr(candidate.joystick_tilt, "accel", candidate.drive_tilt.accel)),
            float(getattr(candidate.joystick_tilt, "decel", candidate.drive_tilt.decel)),
            tuple(sorted((int(k), str(v)) for k, v in candidate.joystick_buttons.items())),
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
        live_applied_sections: list[str] = []
        subsystem_restarts: list[str] = []
        app_restart_reasons: list[str] = []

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
            live_applied_sections.append("Tracker controller tuning")
        if sim_changed:
            subsystem_restarts.append("Telemetry source")
        if transport_restart_required:
            subsystem_restarts.append("Main telemetry receiver")
        if command_tcp_restart_required:
            subsystem_restarts.append("Command TCP transport")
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
        self._apply_theme()

        self.settings_applied.emit(
            {
                "transport_restart_required": bool(transport_restart_required),
                "command_tcp_restart_required": bool(command_tcp_restart_required),
                "telemetry_path_restart_required": bool(telemetry_path_restart_required),
                "tracker_transport_restart_required": bool(tracker_transport_restart_required),
                "camera_transport_restart_required": bool(camera_transport_restart_required),
                "imu_transport_restart_required": bool(imu_transport_restart_required),
                "imu_restart_required": bool(imu_restart_required),
                "panel_io_restart_required": bool(panel_io_restart_required),
                "wcs_status_restart_required": bool(wcs_status_restart_required),
                "ui_changed": bool(ui_changed),
                "joystick_restart_required": bool(joystick_restart_required),
                "drive_changed": bool(drive_changed),
                "dio_changed": bool(dio_changed),
                "safety_changed": bool(safety_changed),
                "tracker_changed": bool(tracker_changed),
                "tracking_runtime_reset_required": bool(tracker_changed),
                "sim_changed": bool(sim_changed),
                "sim_enabled": bool(candidate.app.simulated_telemetry),
                "apply_mode": "manual" if manual else "live",
                "live_applied_sections": list(live_applied_sections),
                "subsystem_restarts": list(subsystem_restarts),
                "app_restart_required": bool(app_restart_reasons),
                "app_restart_reasons": list(app_restart_reasons),
                "config_saved": True,
            }
        )

    def _apply_widget_values(
        self, cfg: AppConfig, *, pan_min: float, pan_max: float, tilt_min: float, tilt_max: float
    ) -> None:
        cfg.app.log_dir = self._log_dir.text().strip() or cfg.app.log_dir
        cfg.app.console_logging = bool(self._console_logging.isChecked())
        cfg.transport.group_addr = self._group.text().strip() or cfg.transport.group_addr
        cfg.transport.port = int(self._port.value())
        cfg.transport.iface = self._iface.text().strip()
        cfg.transport.loopback = bool(self._transport_loopback.isChecked())
        cfg.transport.staleness_ms = int(self._stale.value())
        cfg.transport.recvbuf_bytes = int(self._recvbuf.value())
        cfg.transport.drop_stale = bool(self._drop_stale.isChecked())
        cfg.transport.drop_out_of_order = bool(self._drop_ooo.isChecked())
        cfg.app.simulated_telemetry = bool(self._sim.isChecked())
        cfg.command_tcp.enabled = bool(self._tcp_enabled.isChecked())
        cfg.command_tcp.lcu_ip = self._tcp_lcu_ip.text().strip() or cfg.command_tcp.lcu_ip
        cfg.command_tcp.lcu_port = int(self._tcp_lcu_port.value())
        cfg.command_tcp.bind_ip = self._tcp_bind_ip.text().strip()
        cfg.command_tcp.connect_timeout_ms = int(self._tcp_connect_timeout.value())
        cfg.command_tcp.reconnect_delay_ms = int(self._tcp_reconnect_delay.value())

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
        cfg.joystick.multicast_loopback = bool(self._js_mc_loopback.isChecked())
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

        cfg.telemetry.pan_axis_state_path = self._telemetry_pan_axis_path.text().strip() or cfg.telemetry.pan_axis_state_path
        cfg.telemetry.pan_fault_status_path = self._telemetry_pan_fault_path.text().strip() or cfg.telemetry.pan_fault_status_path
        cfg.telemetry.tilt_axis_state_path = self._telemetry_tilt_axis_path.text().strip() or cfg.telemetry.tilt_axis_state_path
        cfg.telemetry.tilt_fault_status_path = self._telemetry_tilt_fault_path.text().strip() or cfg.telemetry.tilt_fault_status_path
        cfg.telemetry.pan_actual_deg_path = self._telemetry_pan_actual_path.text().strip() or cfg.telemetry.pan_actual_deg_path
        cfg.telemetry.tilt_actual_deg_path = self._telemetry_tilt_actual_path.text().strip() or cfg.telemetry.tilt_actual_deg_path
        cfg.telemetry.allow_target_pos_as_actual_feedback = bool(self._allow_target_feedback.isChecked())
        cfg.dio.pan_limit_min_di = int(self._dio_pan_min.value())
        cfg.dio.pan_limit_max_di = int(self._dio_pan_max.value())
        cfg.dio.tilt_limit_min_di = int(self._dio_tilt_min.value())
        cfg.dio.tilt_limit_max_di = int(self._dio_tilt_max.value())
        cfg.safety.critical_fault_fields = [item.strip() for item in self._critical_faults.text().split(",") if item.strip()]

        cfg.panel_io.enabled = bool(self._panel_enabled.isChecked())
        cfg.panel_io.group_addr = self._panel_group.text().strip() or cfg.panel_io.group_addr
        cfg.panel_io.port = int(self._panel_port.value())
        cfg.panel_io.iface = self._panel_iface.text().strip()
        cfg.panel_io.loopback = bool(self._panel_loopback.isChecked())
        cfg.panel_io.staleness_ms = int(self._panel_stale.value())

        cfg.camera_telemetry.enabled = bool(self._camera_enabled.isChecked())
        cfg.camera_telemetry.group_addr = self._camera_group.text().strip() or cfg.camera_telemetry.group_addr
        cfg.camera_telemetry.port = int(self._camera_port.value())
        cfg.camera_telemetry.iface = self._camera_iface.text().strip()
        cfg.camera_telemetry.loopback = bool(self._camera_loopback.isChecked())
        cfg.camera_telemetry.staleness_ms = int(self._camera_stale.value())

        cfg.imu_telemetry.enabled = bool(self._imu_enabled.isChecked())
        cfg.imu_telemetry.group_addr = self._imu_group.text().strip() or cfg.imu_telemetry.group_addr
        cfg.imu_telemetry.port = int(self._imu_port.value())
        cfg.imu_telemetry.iface = self._imu_iface.text().strip()
        cfg.imu_telemetry.loopback = bool(self._imu_loopback.isChecked())
        cfg.imu_telemetry.staleness_ms = int(self._imu_stale.value())
        cfg.imu_telemetry.root_topic = self._imu_root_topic.text().strip() or cfg.imu_telemetry.root_topic

        cfg.wcs_status_multicast.enabled = bool(self._status_enabled.isChecked())
        cfg.wcs_status_multicast.group_addr = self._status_group.text().strip() or cfg.wcs_status_multicast.group_addr
        cfg.wcs_status_multicast.port = int(self._status_port.value())
        cfg.wcs_status_multicast.iface = self._status_iface.text().strip()
        cfg.wcs_status_multicast.loopback = bool(self._status_loopback.isChecked())
        cfg.wcs_status_multicast.ttl = int(self._status_ttl.value())
        cfg.wcs_status_multicast.cadence_ms = int(self._status_cadence.value())
        cfg.wcs_status_multicast.topic_id = int(self._status_topic_id.value())
        cfg.wcs_status_multicast.source = self._status_source.text().strip() or cfg.wcs_status_multicast.source
        cfg.wcs_status_multicast.instance = self._status_instance.text().strip() or cfg.wcs_status_multicast.instance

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

        cfg.tracking_trajectory.max_pan_rate_deg_s = float(self._tracking_max_pan_rate.value())
        cfg.tracking_trajectory.max_pan_accel_deg_s2 = float(self._tracking_max_pan_accel.value())
        cfg.tracking_trajectory.max_pan_jerk_deg_s3 = float(self._tracking_max_pan_jerk.value())
        cfg.tracking_trajectory.max_tilt_rate_deg_s = float(self._tracking_max_tilt_rate.value())
        cfg.tracking_trajectory.max_tilt_accel_deg_s2 = float(self._tracking_max_tilt_accel.value())
        cfg.tracking_trajectory.max_tilt_jerk_deg_s3 = float(self._tracking_max_tilt_jerk.value())
        cfg.tracking_trajectory.max_vector_rate_deg_s = float(self._tracking_max_vector_rate.value())
        cfg.tracking_trajectory.max_vector_accel_deg_s2 = float(self._tracking_max_vector_accel.value())
        cfg.tracking_trajectory.max_vector_jerk_deg_s3 = float(self._tracking_max_vector_jerk.value())
        cfg.tracking_trajectory.max_following_error_deg = float(self._tracking_max_following_error.value())
        cfg.tracking_trajectory.command_period_sec = float(self._tracking_command_period.value())

        cfg.tracking_loss.confidence_min = float(self._tracking_confidence_min.value())
        cfg.tracking_loss.prediction_hold_time_sec = float(self._tracking_prediction_hold.value())
        cfg.tracking_loss.lost_rate_decay_time_sec = float(self._tracking_lost_rate_decay.value())
        cfg.tracking_loss.reacquire_blend_time_sec = float(self._tracking_reacquire_blend.value())
        cfg.tracking_loss.divergence_error_deg = float(self._tracking_divergence_error.value())
        cfg.tracking_loss.divergence_growth_deg = float(self._tracking_divergence_growth.value())
        cfg.tracking_loss.divergence_cycles = int(self._tracking_divergence_cycles.value())

        cfg.tracker_control.shadow_mode = bool(self._trk_shadow_mode.isChecked())
        cfg.tracker_control.default_tracker_confidence = float(self._trk_default_confidence.value())
        cfg.tracker_control.update_period_ms = int(self._trk_update_period_ms.value())
        cfg.tracker_control.latency_comp_sec_default = float(self._trk_latency_comp_sec.value())
        cfg.tracker_control.lookahead_sec = float(self._trk_lookahead_sec.value())
        cfg.tracker_control.enter_hold_error_deg = float(self._trk_hold_enter_error.value())
        cfg.tracker_control.exit_hold_error_deg = float(self._trk_hold_exit_error.value())
        cfg.tracker_control.enter_hold_rate_deg_s = float(self._trk_hold_enter_rate.value())
        cfg.tracker_control.exit_hold_rate_deg_s = float(self._trk_hold_exit_rate.value())
        cfg.tracker_control.full_gain_error_deg = float(self._trk_full_gain_error.value())
        cfg.tracker_control.pan_kp_min = float(self._trk_pan_kp_min.value())
        cfg.tracker_control.pan_kp_max = float(self._trk_pan_kp_max.value())
        cfg.tracker_control.tilt_kp_min = float(self._trk_tilt_kp_min.value())
        cfg.tracker_control.tilt_kp_max = float(self._trk_tilt_kp_max.value())
        cfg.tracker_control.pan_kd = float(self._trk_pan_kd.value())
        cfg.tracker_control.tilt_kd = float(self._trk_tilt_kd.value())
        cfg.tracker_control.pan_ki = float(self._trk_pan_ki.value())
        cfg.tracker_control.tilt_ki = float(self._trk_tilt_ki.value())
        cfg.tracker_control.pan_integral_limit_deg = float(self._trk_pan_integral_limit.value())
        cfg.tracker_control.tilt_integral_limit_deg = float(self._trk_tilt_integral_limit.value())
        cfg.tracker_control.pan_ff_gain = float(self._trk_pan_ff_gain.value())
        cfg.tracker_control.tilt_ff_gain = float(self._trk_tilt_ff_gain.value())
        cfg.tracker_control.ff_min_rate_deg_s = float(self._trk_ff_min_rate.value())
        cfg.tracker_control.ff_full_rate_deg_s = float(self._trk_ff_full_rate.value())
        cfg.tracker_control.ff_rate_filter_tau_sec = float(self._trk_ff_tau.value())
        cfg.tracker_control.ff_stability_rate_deg_s = float(self._trk_ff_stability.value())
        cfg.tracker_control.ff_confidence_ramp_sec = float(self._trk_ff_conf_ramp.value())
        cfg.tracker_control.tracker_jump_reject_deg = float(self._trk_tracker_jump_reject.value())
        cfg.tracker_control.tracker_max_age_ms = int(self._trk_tracker_max_age.value())
        cfg.tracker_control.authority_ramp_sec = float(self._trk_authority_ramp.value())
        cfg.tracker_control.reacquire_dwell_ms = int(self._trk_reacquire_dwell.value())
        cfg.tracker_control.deadband_pan_deg = float(self._trk_deadband_pan.value())
        cfg.tracker_control.deadband_tilt_deg = float(self._trk_deadband_tilt.value())
        cfg.tracker_control.release_deadband_pan_deg = float(self._trk_release_deadband_pan.value())
        cfg.tracker_control.release_deadband_tilt_deg = float(self._trk_release_deadband_tilt.value())
        cfg.tracker_control.min_command_delta_deg = float(self._trk_min_cmd_delta.value())
        cfg.tracker_control.min_feedback_delta_deg = float(self._trk_min_fb_delta.value())
        cfg.tracker_control.max_step_pan_deg = float(self._trk_max_step_pan.value())
        cfg.tracker_control.max_step_tilt_deg = float(self._trk_max_step_tilt.value())
        cfg.tracker_control.max_rate_pan_deg_s = float(self._trk_max_rate_pan.value())
        cfg.tracker_control.max_rate_tilt_deg_s = float(self._trk_max_rate_tilt.value())
        cfg.tracker_control.ff_gain_pan = float(self._trk_legacy_ff_gain_pan.value())
        cfg.tracker_control.ff_gain_tilt = float(self._trk_legacy_ff_gain_tilt.value())
        cfg.tracker_control.velocity_filter_alpha = float(self._trk_velocity_filter_alpha.value())
        cfg.tracker_control.error_filter_alpha = float(self._trk_error_filter_alpha.value())
        cfg.tracker_control.prediction_lookahead_ms = int(self._trk_prediction_lookahead_ms.value())
        cfg.tracker_control.require_feedback_advance = bool(self._trk_require_feedback_advance.isChecked())
        cfg.tracker_control.pan_feedback_resolution_deg = float(self._trk_pan_feedback_resolution.value())
        cfg.tracker_control.tilt_feedback_resolution_deg = float(self._trk_tilt_feedback_resolution.value())
        cfg.tracker_control.pan_tracking_min_move_velocity_deg_s = float(self._trk_pan_tracking_min_velocity.value())
        cfg.tracker_control.tilt_tracking_min_move_velocity_deg_s = float(self._trk_tilt_tracking_min_velocity.value())
        cfg.tracker_control.vector_dispatch_window_ms = int(self._trk_vector_dispatch_window_ms.value())
        cfg.tracker_control.vector_priority_rate_deg_s = float(self._trk_vector_priority_rate.value())
        cfg.tracker_control.vector_rebalance_streak_threshold = int(self._trk_vector_rebalance_streak.value())
        cfg.tracker_control.vector_rebalance_score_margin = float(self._trk_vector_rebalance_margin.value())
        cfg.tracker_control.vector_max_wait_cycles = int(self._trk_vector_max_wait_cycles.value())
        cfg.tracker_control.vector_plan_hold_cycles = int(self._trk_vector_plan_hold_cycles.value())
        cfg.tracker_control.vector_plan_hold_min_error_deg = float(self._trk_vector_plan_hold_min_error.value())
        cfg.tracker_control.vector_command_delta_scale = float(self._trk_vector_command_delta_scale.value())
        cfg.tracker_control.vector_command_delta_recent_ms = int(self._trk_vector_command_delta_recent_ms.value())
        cfg.tracker_control.vector_max_target_offset_deg = float(self._trk_vector_max_target_offset.value())
        cfg.tracker_control.feedback_timeout_ms = int(self._trk_feedback_timeout.value())
        cfg.tracker_control.drive_profile_enabled = bool(self._trk_drive_profile_enabled.isChecked())
        cfg.tracker_control.drive_profile_report_interval_sec = float(self._trk_drive_profile_interval.value())
        cfg.tracker_control.drive_profile_sample_window = int(self._trk_drive_profile_window.value())
        cfg.tracker_control.drive_profile_motion_threshold_deg = float(self._trk_drive_profile_motion_threshold.value())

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
        self._js_mc_loopback.setEnabled(is_multicast)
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

