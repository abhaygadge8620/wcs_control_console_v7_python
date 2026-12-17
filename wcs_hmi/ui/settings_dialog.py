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
import threading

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
        self._tracker_tab_widget = self._tracker_tab()
        self._tabs.addTab(self._tracker_tab_widget, "Tracking")
        self._td_reserved_panel_ids: dict[int, str] = {}
        self._td_locked = False
        self._td_tab_widget = self._td_tab()
        self._tabs.addTab(self._td_tab_widget, "Target Designator")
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
            (self._tracking_control_hz, "Tracking control loop Hz"),
            (self._tracking_reacquire_frames, "Tracking reacquire valid frames"),
            (self._tracking_max_divergence, "Tracking max vector divergence degrees"),
            (self._tracking_max_axis_divergence, "Tracking max axis divergence degrees"),
            (self._tracking_max_divergence_rate, "Tracking max divergence rate deg/s"),
            (self._tracking_reacquire_rate_scale, "Tracking reacquire rate scale"),
            (self._tracking_reacquire_accel_scale, "Tracking reacquire accel scale"),
            (self._tracking_reacquire_ramp, "Tracking reacquire ramp seconds"),
            (self._tracker_emit_min_period, "Tracker minimum emit period seconds"),
            (self._tracker_emit_max_period, "Tracker maximum emit period seconds"),
            (self._vector_kp, "Vector proportional gain"),
            (self._vector_kd_opening, "Vector opening-rate damping gain"),
            (self._vector_ff, "Vector feed-forward gain"),
            (self._vector_max_rate, "Vector max rate deg/s"),
            (self._vector_max_accel, "Vector max accel deg/s^2"),
            (self._vector_max_decel, "Vector max decel deg/s^2"),
            (self._vector_max_jerk, "Vector max jerk deg/s^3"),
            (self._angle_quantum, "Angle quantum degrees"),
            (self._velocity_quantum, "Velocity quantum deg/s"),
            (self._accel_quantum, "Accel quantum deg/s^2"),
            (self._min_effective_angle, "Minimum effective angle degrees"),
            (self._min_effective_velocity, "Minimum effective velocity deg/s"),
            (self._min_effective_accel, "Minimum effective accel deg/s^2"),
            (self._settle_enter, "Settle enter error degrees"),
            (self._settle_fine, "Fine settle error degrees"),
            (self._settle_hold_enter, "Hold enter error degrees"),
            (self._settle_rate, "Settle rate deg/s"),
            (self._settle_fine_rate, "Fine settle rate deg/s"),
            (self._settle_accel, "Settle accel deg/s^2"),
            (self._settle_fine_accel, "Fine settle accel deg/s^2"),
            (self._settle_jerk, "Settle jerk deg/s^3"),
            (self._direction_freeze, "Direction freeze threshold degrees"),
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
        note = QLabel("Vector tracking settings are applied live. Transport, motion, and divergence safety settings are grouped below.")
        note.setWordWrap(True)
        lay.addWidget(note)

        def add_int(value: int, *, minimum: int, maximum: int, step: int = 1) -> QSpinBox:
            spin = QSpinBox()
            spin.setRange(minimum, maximum)
            spin.setSingleStep(step)
            spin.setValue(int(value))
            return spin

        def add_float(
            value: float,
            *,
            minimum: float,
            maximum: float,
            step: float,
            decimals: int = 3,
        ) -> QDoubleSpinBox:
            spin = QDoubleSpinBox()
            spin.setDecimals(decimals)
            spin.setRange(minimum, maximum)
            spin.setSingleStep(step)
            spin.setValue(float(value))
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

        self._tracking_mode = QComboBox()
        self._tracking_mode.addItems(["vector"])
        self._tracking_mode.setCurrentText("vector")
        self._tracking_runtime_enabled = QCheckBox("Tracker slew enabled")
        self._tracking_runtime_enabled.setChecked(bool(self._cfg.tracking.enabled))
        self._tracking_control_hz = add_int(int(self._cfg.tracking.control_loop_hz), minimum=1, maximum=200, step=1)
        general_group = self._make_form_group(
            "General",
            [
                ("Mode", self._tracking_mode),
                ("", self._tracking_runtime_enabled),
                ("Control loop (Hz)", self._tracking_control_hz),
            ],
        )

        self._tracking_guard_enabled = QCheckBox("Enable tracker divergence guard")
        self._tracking_guard_enabled.setChecked(bool(self._cfg.tracking_guard.enabled))
        self._tracking_reacquire_frames = add_int(
            int(self._cfg.tracking_guard.reacquire_valid_frames), minimum=1, maximum=100, step=1
        )
        self._tracking_max_divergence = add_float(
            self._cfg.tracking_guard.max_divergence_deg, minimum=0.01, maximum=10.0, step=0.01
        )
        self._tracking_max_axis_divergence = add_float(
            self._cfg.tracking_guard.max_axis_divergence_deg, minimum=0.01, maximum=10.0, step=0.01
        )
        self._tracking_max_divergence_rate = add_float(
            self._cfg.tracking_guard.max_divergence_rate_deg_s, minimum=0.01, maximum=50.0, step=0.05
        )
        self._tracking_reacquire_rate_scale = add_float(
            self._cfg.tracking_guard.reacquire_rate_scale, minimum=0.0, maximum=1.0, step=0.05, decimals=2
        )
        self._tracking_reacquire_accel_scale = add_float(
            self._cfg.tracking_guard.reacquire_accel_scale, minimum=0.0, maximum=1.0, step=0.05, decimals=2
        )
        self._tracking_reacquire_ramp = add_float(
            self._cfg.tracking_guard.reacquire_ramp_sec, minimum=0.0, maximum=5.0, step=0.05, decimals=2
        )
        guard_group = self._make_compact_form_group(
            "Track Divergence Guard",
            [
                ("", self._tracking_guard_enabled),
                ("Valid frames to reacquire", self._tracking_reacquire_frames),
                ("Max vector jump (deg)", self._tracking_max_divergence),
                ("Max per-axis jump (deg)", self._tracking_max_axis_divergence),
                ("Max apparent jump rate (deg/s)", self._tracking_max_divergence_rate),
                ("Reacquire rate scale", self._tracking_reacquire_rate_scale),
                ("Reacquire accel scale", self._tracking_reacquire_accel_scale),
                ("Reacquire ramp (s)", self._tracking_reacquire_ramp),
            ],
            columns=2,
        )

        self._tracker_emit_min_period = add_float(self._cfg.command_output.command_emit_min_period_sec, minimum=0.001, maximum=1.0, step=0.005)
        self._tracker_emit_max_period = add_float(self._cfg.command_output.command_emit_max_period_sec, minimum=0.001, maximum=2.0, step=0.010)
        self._tracker_emit_on_quantum = QCheckBox("Emit only when quantised motion is available")
        self._tracker_emit_on_quantum.setChecked(bool(self._cfg.command_output.emit_only_on_quantum))
        self._tracker_pair_axis = QCheckBox("Emit coordinated pan/tilt command pairs")
        self._tracker_pair_axis.setChecked(bool(self._cfg.command_output.pair_axis_commands))
        output_group = self._make_form_group(
            "Command Output",
            [
                ("Min emit period (s)", self._tracker_emit_min_period),
                ("Max emit period (s)", self._tracker_emit_max_period),
                ("", self._tracker_emit_on_quantum),
                ("", self._tracker_pair_axis),
            ],
        )

        self._vector_kp = add_float(self._cfg.vector_control.vector_kp, minimum=0.0, maximum=50.0, step=0.05)
        self._vector_kd_opening = add_float(self._cfg.vector_control.vector_kd_opening, minimum=0.0, maximum=50.0, step=0.05)
        self._vector_ff = add_float(self._cfg.vector_control.vector_ff, minimum=0.0, maximum=5.0, step=0.05)
        self._vector_max_rate = add_float(self._cfg.vector_control.vector_max_rate_deg_s, minimum=0.0, maximum=50.0, step=0.1)
        self._vector_max_accel = add_float(self._cfg.vector_control.vector_max_accel_deg_s2, minimum=0.0, maximum=200.0, step=0.1)
        self._vector_max_decel = add_float(self._cfg.vector_control.vector_max_decel_deg_s2, minimum=0.0, maximum=200.0, step=0.1)
        self._vector_max_jerk = add_float(self._cfg.vector_control.vector_max_jerk_deg_s3, minimum=0.0, maximum=500.0, step=0.1)
        self._feedback_latency_ms = add_float(self._cfg.vector_control.feedback_latency_ms, minimum=0.0, maximum=1000.0, step=1.0)
        motion_group = self._make_compact_form_group(
            "Vector Control",
            [
                ("Kp", self._vector_kp),
                ("Kd opening", self._vector_kd_opening),
                ("Feed-forward", self._vector_ff),
                ("Max rate (deg/s)", self._vector_max_rate),
                ("Max accel (deg/s^2)", self._vector_max_accel),
                ("Max decel (deg/s^2)", self._vector_max_decel),
                ("Max jerk (deg/s^3)", self._vector_max_jerk),
                ("Feedback latency (ms)", self._feedback_latency_ms),
            ],
            columns=3,
        )

        self._angle_quantum = add_float(self._cfg.quantization.angle_quantum_deg, minimum=0.0001, maximum=1.0, step=0.001, decimals=4)
        self._velocity_quantum = add_float(self._cfg.quantization.velocity_quantum_deg_s, minimum=0.1, maximum=10.0, step=0.01, decimals=4)
        self._accel_quantum = add_float(self._cfg.quantization.accel_quantum_deg_s2, minimum=0.1, maximum=50.0, step=0.01)
        self._min_effective_angle = add_float(self._cfg.quantization.min_effective_angle_deg, minimum=0.0001, maximum=1.0, step=0.001, decimals=4)
        self._min_effective_velocity = add_float(self._cfg.quantization.min_effective_velocity_deg_s, minimum=0.1, maximum=10.0, step=0.01)
        self._min_effective_accel = add_float(self._cfg.quantization.min_effective_accel_deg_s2, minimum=0.1, maximum=50.0, step=0.01)
        quant_group = self._make_compact_form_group(
            "Quantisation",
            [
                ("Angle quantum (deg)", self._angle_quantum),
                ("Velocity quantum (deg/s)", self._velocity_quantum),
                ("Accel quantum (deg/s^2)", self._accel_quantum),
                ("Min effective angle (deg)", self._min_effective_angle),
                ("Min effective velocity (deg/s)", self._min_effective_velocity),
                ("Min effective accel (deg/s^2)", self._min_effective_accel),
            ],
        )

        self._settle_enter = add_float(self._cfg.vector_settle.settle_enter_error_deg, minimum=0.0, maximum=5.0, step=0.01)
        self._settle_fine = add_float(self._cfg.vector_settle.fine_settle_error_deg, minimum=0.0, maximum=5.0, step=0.01)
        self._settle_hold_enter = add_float(self._cfg.vector_settle.hold_enter_error_deg, minimum=0.0, maximum=5.0, step=0.01)
        self._settle_rate = add_float(self._cfg.vector_settle.settle_rate_deg_s, minimum=0.0, maximum=10.0, step=0.01)
        self._settle_fine_rate = add_float(self._cfg.vector_settle.fine_settle_rate_deg_s, minimum=0.0, maximum=10.0, step=0.01)
        self._settle_accel = add_float(self._cfg.vector_settle.settle_accel_deg_s2, minimum=0.0, maximum=20.0, step=0.01)
        self._settle_fine_accel = add_float(self._cfg.vector_settle.fine_settle_accel_deg_s2, minimum=0.0, maximum=20.0, step=0.01)
        self._settle_jerk = add_float(self._cfg.vector_settle.settle_jerk_deg_s3, minimum=0.0, maximum=20.0, step=0.01)
        self._direction_freeze = add_float(self._cfg.vector_settle.direction_freeze_below_error_deg, minimum=0.0, maximum=1.0, step=0.01)
        # D-09: CENTRE_HOLD blend weight, per-region rate floors, and the
        # reversal-confirm gate, previously hardcoded in
        # vector_servo_controller.py.
        self._centre_hold_blend = add_float(
            self._cfg.vector_settle.centre_hold_target_blend_ratio, minimum=0.01, maximum=1.0, step=0.01, decimals=2
        )
        self._precision_track_rate_floor = add_float(
            self._cfg.vector_settle.precision_track_rate_floor_deg_s, minimum=0.0, maximum=10.0, step=0.01
        )
        self._recovery_track_rate_floor = add_float(
            self._cfg.vector_settle.recovery_track_rate_floor_deg_s, minimum=0.0, maximum=10.0, step=0.01
        )
        self._reversal_confirm_gate = add_float(
            self._cfg.vector_settle.reversal_confirm_error_gate_deg, minimum=0.0, maximum=5.0, step=0.01
        )
        self._reversal_confirm_gate_multiplier = add_float(
            self._cfg.vector_settle.reversal_confirm_error_gate_multiplier, minimum=0.0, maximum=10.0, step=0.1
        )
        settle_group = self._make_compact_form_group(
            "Settle",
            [
                ("Settle enter error (deg)", self._settle_enter),
                ("Fine settle error (deg)", self._settle_fine),
                ("Hold enter error (deg)", self._settle_hold_enter),
                ("Settle rate (deg/s)", self._settle_rate),
                ("Fine settle rate (deg/s)", self._settle_fine_rate),
                ("Settle accel (deg/s^2)", self._settle_accel),
                ("Fine settle accel (deg/s^2)", self._settle_fine_accel),
                ("Settle jerk (deg/s^3)", self._settle_jerk),
                ("Direction freeze below (deg)", self._direction_freeze),
                ("Centre-hold target blend ratio", self._centre_hold_blend),
                ("Precision-track rate floor (deg/s)", self._precision_track_rate_floor),
                ("Recovery-track rate floor (deg/s)", self._recovery_track_rate_floor),
                ("Reversal confirm gate (deg)", self._reversal_confirm_gate),
                ("Reversal confirm gate multiplier", self._reversal_confirm_gate_multiplier),
            ],
            columns=2,
        )

        self._dispatch_window_ms = add_int(int(self._cfg.command_dispatch.vector_window_ms), minimum=0, maximum=1000, step=1)
        self._dispatch_priority_rate = add_float(self._cfg.command_dispatch.vector_priority_rate_deg_s, minimum=0.0, maximum=50.0, step=0.1)
        self._dispatch_max_wait_cycles = add_int(int(self._cfg.command_dispatch.vector_max_wait_cycles), minimum=0, maximum=50, step=1)
        self._dispatch_plan_hold_cycles = add_int(int(self._cfg.command_dispatch.vector_plan_hold_cycles), minimum=0, maximum=50, step=1)
        self._dispatch_plan_hold_min_error = add_float(self._cfg.command_dispatch.vector_plan_hold_min_error_deg, minimum=0.0, maximum=5.0, step=0.01)
        self._dispatch_command_delta_scale = add_float(self._cfg.command_dispatch.vector_command_delta_scale, minimum=0.0, maximum=5.0, step=0.01)
        self._dispatch_command_delta_recent_ms = add_int(int(self._cfg.command_dispatch.vector_command_delta_recent_ms), minimum=0, maximum=5000, step=10)
        self._dispatch_max_target_offset = add_float(self._cfg.command_dispatch.vector_max_target_offset_deg, minimum=0.0, maximum=10.0, step=0.01)
        self._dispatch_rebalance_streak = add_int(int(self._cfg.command_dispatch.dispatch_rebalance_streak_threshold), minimum=0, maximum=50, step=1)
        self._dispatch_rebalance_margin = add_float(self._cfg.command_dispatch.dispatch_rebalance_score_margin, minimum=0.0, maximum=5.0, step=0.01)
        self._dispatch_feedback_slew_interval_ms = add_int(int(self._cfg.command_dispatch.feedback_slew_min_interval_ms), minimum=0, maximum=5000, step=5)
        dispatch_group = self._make_compact_form_group(
            "Command Dispatch",
            [
                ("Pairing window (ms)", self._dispatch_window_ms),
                ("Priority rate (deg/s)", self._dispatch_priority_rate),
                ("Max wait cycles", self._dispatch_max_wait_cycles),
                ("Plan hold cycles", self._dispatch_plan_hold_cycles),
                ("Plan hold min error (deg)", self._dispatch_plan_hold_min_error),
                ("Command delta scale", self._dispatch_command_delta_scale),
                ("Command delta recent (ms)", self._dispatch_command_delta_recent_ms),
                ("Max target offset (deg)", self._dispatch_max_target_offset),
                ("Rebalance streak threshold", self._dispatch_rebalance_streak),
                ("Rebalance score margin", self._dispatch_rebalance_margin),
                ("Feedback slew min interval (ms)", self._dispatch_feedback_slew_interval_ms),
            ],
            columns=2,
        )

        self._tracker_settle_alert_enabled = QCheckBox("Enable tracker settle beep")
        self._tracker_settle_alert_enabled.setChecked(bool(self._cfg.tracker_settle_alert.enabled))
        self._tracker_settle_alert_error = add_float(
            self._cfg.tracker_settle_alert.error_threshold_deg, minimum=0.01, maximum=10.0, step=0.01
        )
        self._tracker_settle_alert_dwell_ms = add_int(
            int(self._cfg.tracker_settle_alert.stable_dwell_ms), minimum=1, maximum=60_000, step=50
        )
        self._tracker_settle_alert_hz = add_int(
            int(self._cfg.tracker_settle_alert.beep_hz), minimum=50, maximum=10_000, step=50
        )
        self._tracker_settle_alert_duration_ms = add_int(
            int(self._cfg.tracker_settle_alert.beep_duration_ms), minimum=10, maximum=5000, step=10
        )
        self._tracker_settle_alert_test_btn = QPushButton("Test Beep")
        self._tracker_settle_alert_test_btn.clicked.connect(self._test_tracker_settle_beep)
        settle_alert_group = self._make_compact_form_group(
            "Settle Alert",
            [
                ("", self._tracker_settle_alert_enabled),
                ("Error threshold (deg)", self._tracker_settle_alert_error),
                ("Stable dwell (ms)", self._tracker_settle_alert_dwell_ms),
                ("Beep frequency (Hz)", self._tracker_settle_alert_hz),
                ("Beep duration (ms)", self._tracker_settle_alert_duration_ms),
                ("", self._tracker_settle_alert_test_btn),
            ],
            columns=2,
        )

        self._tracking_log_ticks = QCheckBox("Log control ticks")
        self._tracking_log_ticks.setChecked(bool(self._cfg.tracking_diagnostics.log_control_ticks))
        self._tracking_log_no_emit = QCheckBox("Log no-emit reasons")
        self._tracking_log_no_emit.setChecked(bool(self._cfg.tracking_diagnostics.log_no_emit_reasons))
        self._tracking_log_feedback = QCheckBox("Log feedback samples")
        self._tracking_log_feedback.setChecked(bool(self._cfg.tracking_diagnostics.log_feedback_samples))
        diag_group = self._make_form_group(
            "Diagnostics",
            [
                ("", self._tracking_log_ticks),
                ("", self._tracking_log_no_emit),
                ("", self._tracking_log_feedback),
            ],
        )

        sub_tabs = QTabWidget()
        sub_tabs.addTab(self._make_grid_page([[general_group, output_group], [telemetry_group, None]]), "General")
        sub_tabs.addTab(self._make_grid_page([[motion_group], [quant_group]]), "Motion")
        sub_tabs.addTab(self._make_grid_page([[guard_group]]), "Divergence Guard")
        sub_tabs.addTab(self._make_grid_page([[settle_group], [settle_alert_group], [diag_group]]), "Settle / Diagnostics")
        sub_tabs.addTab(self._make_grid_page([[dispatch_group]]), "Command Dispatch")
        lay.addWidget(sub_tabs)
        lay.addStretch(1)
        w.setLayout(lay)
        self._set_tracker_tooltips()
        return w

    # ------------------------------------------------------------------
    # Target Designator tab
    # ------------------------------------------------------------------
    _TD_LAT_UNSET = -91.0
    _TD_LON_UNSET = -181.0
    _TD_ALT_UNSET = -1001.0

    def _td_tab(self) -> QWidget:
        from wcs_hmi.config import (
            TD_DATUMS,
            TD_ELEVATION_MEANINGS,
            TD_MODES,
            TD_POLAR_BEARING_REFERENCES,
            TD_POLAR_ORIGINS,
            TD_POSE_SOURCES,
            TD_RECEIVER_MODES,
            TD_SCHEMAS,
            TD_SELECTION_METRICS,
        )

        td = self._cfg.target_designator
        rx = self._cfg.td_receiver
        ref = self._cfg.td_reference
        dg = self._cfg.td_diagnostics

        def spin_int(value: int, minimum: int, maximum: int, tip: str) -> QSpinBox:
            spin = QSpinBox()
            spin.setRange(minimum, maximum)
            spin.setValue(int(value))
            spin.setToolTip(tip)
            return spin

        def spin_float(value: float, minimum: float, maximum: float, decimals: int, tip: str) -> QDoubleSpinBox:
            spin = QDoubleSpinBox()
            spin.setDecimals(decimals)
            spin.setRange(minimum, maximum)
            spin.setValue(float(value))
            spin.setToolTip(tip)
            return spin

        def opt_spin(value, unset: float, maximum: float, decimals: int, tip: str) -> QDoubleSpinBox:
            spin = QDoubleSpinBox()
            spin.setDecimals(decimals)
            spin.setRange(unset, maximum)
            spin.setSpecialValueText("not set")
            spin.setValue(unset if value is None or value != value else float(value))
            spin.setToolTip(tip)
            return spin

        def combo(items, current: str) -> QComboBox:
            box = QComboBox()
            box.addItems(list(items))
            box.setCurrentText(str(current))
            return box

        def line(text: str, tip: str, *, ip: bool = False) -> QLineEdit:
            edit = QLineEdit(str(text))
            edit.setToolTip(tip)
            if ip:
                edit.setProperty("touch_input_mode", "ip")
            return edit

        # General
        self._td_feature_enabled = QCheckBox("Enable Target Designator module")
        self._td_feature_enabled.setChecked(bool(td.feature_enabled))
        self._td_mode = combo(TD_MODES, td.mode)
        self._td_onoff_label = QLabel("TD OFF")
        self._td_onoff_label.setStyleSheet("font-weight: bold;")
        self._td_drive_output = QCheckBox("Drive output enabled (allow slewing on ACCEPT)")
        self._td_drive_output.setChecked(bool(td.drive_output_enabled))
        self._td_dry_run = QCheckBox("Dry run (log only, never send)")
        self._td_dry_run.setChecked(bool(td.dry_run))
        self._td_popup_enabled = QCheckBox("Show review popup")
        self._td_popup_enabled.setChecked(bool(td.popup_enabled))
        self._td_selection_metric = combo(TD_SELECTION_METRICS, td.selection_metric)
        self._td_selection_debounce = spin_int(td.selection_debounce_ms, 0, 5000, "Burst window before choosing the nearest target (ms)")
        self._td_suppress = spin_float(td.target_suppress_s, 0.0, 3600.0, 1, "A rejected/accepted target ID is not re-presented for this long (s)")
        general_group = self._make_form_group(
            "General",
            [
                ("", self._td_feature_enabled),
                ("Mode", self._td_mode),
                ("TD state", self._td_onoff_label),
                ("", self._td_drive_output),
                ("", self._td_dry_run),
                ("", self._td_popup_enabled),
                ("Selection metric", self._td_selection_metric),
                ("Selection debounce (ms)", self._td_selection_debounce),
                ("Re-present suppression (s)", self._td_suppress),
            ],
        )

        # Receiver
        self._td_rx_enabled = QCheckBox("Enable target receiver")
        self._td_rx_enabled.setChecked(bool(rx.enabled))
        self._td_rx_source = line(rx.source_name, "Source name used when a record has no source_id")
        self._td_rx_mode = combo(TD_RECEIVER_MODES, rx.receiver_mode)
        self._td_rx_bind = line(rx.bind_ip, "UDP bind IP (UDP mode)", ip=True)
        self._td_rx_port = spin_int(rx.port, 0, 65535, "UDP port; 0 = unconfigured (receiver does not start)")
        self._td_rx_group = line(rx.multicast_group, "Multicast group (MULTICAST mode)", ip=True)
        self._td_rx_iface = line(rx.iface, "Interface IP for multicast join (optional)", ip=True)
        self._td_rx_loopback = QCheckBox("Enable multicast loopback")
        self._td_rx_loopback.setChecked(bool(rx.loopback))
        self._td_data_timeout = spin_int(td.data_timeout_ms, 50, 600_000, "Target data older than this is stale (ms)")
        self._td_max_targets = spin_int(td.max_targets, 1, 10_000, "Maximum cached targets")
        self._td_rx_max_packet = spin_int(rx.max_packet_bytes, 64, 65535, "Maximum accepted packet size (bytes)")
        self._td_rx_reconnect = QCheckBox("Auto reconnect on socket error")
        self._td_rx_reconnect.setChecked(bool(rx.auto_reconnect))
        self._td_rx_reconnect_ms = spin_int(rx.reconnect_delay_ms, 100, 60_000, "Delay before re-opening the socket (ms)")
        receiver_group = self._make_form_group(
            "Receiver",
            [
                ("", self._td_rx_enabled),
                ("Source name", self._td_rx_source),
                ("Receive mode", self._td_rx_mode),
                ("Bind IP", self._td_rx_bind),
                ("Port", self._td_rx_port),
                ("Multicast group", self._td_rx_group),
                ("Interface (optional)", self._td_rx_iface),
                ("", self._td_rx_loopback),
                ("Data timeout (ms)", self._td_data_timeout),
                ("Max cached targets", self._td_max_targets),
                ("Max packet (bytes)", self._td_rx_max_packet),
                ("", self._td_rx_reconnect),
                ("Reconnect delay (ms)", self._td_rx_reconnect_ms),
            ],
        )

        # Input schema
        self._td_rx_format = combo(("JSON",), rx.message_format)
        self._td_schema = combo(TD_SCHEMAS, rx.schema)
        self._td_elev_meaning = combo(TD_ELEVATION_MEANINGS, rx.elevation_meaning)
        self._td_polar_origin = combo(TD_POLAR_ORIGINS, rx.polar_origin)
        units = QLabel("lengths: metres, angles: degrees (fixed; other units are rejected)\n"
                       "bearing 0° = true North, clockwise; elevation angle above horizontal")
        units.setWordWrap(True)
        schema_group = self._make_form_group(
            "Input Schema",
            [
                ("Message format", self._td_rx_format),
                ("Schema", self._td_schema),
                ("GEO 'elevation' means", self._td_elev_meaning),
                ("Polar data origin", self._td_polar_origin),
                ("Units", units),
            ],
        )

        # Reference positions (static datum origin)
        self._td_datum = combo(TD_DATUMS, ref.datum)
        self._td_ref_lat = opt_spin(ref.ref_latitude, self._TD_LAT_UNSET, 90.0, 7, "Reference latitude (deg)")
        self._td_ref_lon = opt_spin(ref.ref_longitude, self._TD_LON_UNSET, 180.0, 7, "Reference longitude (deg)")
        self._td_ref_alt = opt_spin(ref.ref_altitude_m, self._TD_ALT_UNSET, 100_000.0, 2, "Reference altitude (m, WGS84 HAE)")
        self._td_ref_desc = QLineEdit(str(ref.description))
        btn_clear_ref = QPushButton("Clear")
        btn_clear_ref.clicked.connect(lambda: self._td_clear_position(self._td_ref_lat, self._td_ref_lon, self._td_ref_alt))
        reference_group = self._make_pair_grid_group(
            "Reference Position (datum origin, static)",
            [
                [("Datum", self._td_datum), ("Description", self._td_ref_desc)],
                [("Ref. latitude", self._td_ref_lat), ("Ref. longitude", self._td_ref_lon)],
                [("Ref. altitude (m)", self._td_ref_alt), ("", btn_clear_ref)],
            ],
        )

        # Ship heading / position sources (live IMU or static)
        self._td_heading_source = combo(TD_POSE_SOURCES, ref.heading_source)
        self._td_heading_source.setToolTip("IMU: live NAV_PARA1 heading. STATIC: the static heading below.")
        self._td_position_source = combo(TD_POSE_SOURCES, ref.position_source)
        self._td_position_source.setToolTip("IMU: live NAV_PARA1 position + lever arm. STATIC: the static mount position.")
        self._td_fallback = QCheckBox("Static fallback if IMU stale")
        self._td_fallback.setToolTip("Fall back to static values when the IMU is stale/invalid (flagged STATIC FALLBACK)")
        self._td_fallback.setChecked(bool(ref.fallback_to_static))
        self._td_require_fix = QCheckBox("Require GPS fix")
        self._td_require_fix.setToolTip("Require GPS fix for IMU position (unknown fix state blocks use)")
        self._td_require_fix.setChecked(bool(ref.require_gps_fix))
        self._td_imu_max_age = spin_int(ref.imu_max_age_ms, 50, 10_000, "IMU NAV_PARA1 older than this is stale (ms)")
        self._td_heading = spin_float(ref.static_heading_deg, -360.0, 360.0, 2, "Static ship heading, true, clockwise from North (deg)")
        self._td_orig_lat = opt_spin(ref.static_latitude, self._TD_LAT_UNSET, 90.0, 7, "Static mount latitude (deg)")
        self._td_orig_lon = opt_spin(ref.static_longitude, self._TD_LON_UNSET, 180.0, 7, "Static mount longitude (deg)")
        self._td_orig_alt = opt_spin(ref.static_altitude_m, self._TD_ALT_UNSET, 100_000.0, 2, "Static mount altitude (m, WGS84 HAE)")
        btn_clear_orig = QPushButton("Clear")
        btn_clear_orig.clicked.connect(lambda: self._td_clear_position(self._td_orig_lat, self._td_orig_lon, self._td_orig_alt))
        self._td_clear_buttons = [btn_clear_ref, btn_clear_orig]
        self._td_static_widgets: list[QWidget] = [self._td_heading, self._td_orig_lat, self._td_orig_lon,
                                                  self._td_orig_alt, btn_clear_orig]
        for signal in (self._td_heading_source.currentTextChanged, self._td_position_source.currentTextChanged,
                       self._td_fallback.toggled):
            signal.connect(self._td_update_static_enable)
        source_group = self._make_pair_grid_group(
            "Ship Heading / Position Source",
            [
                [("Heading source", self._td_heading_source), ("Position source", self._td_position_source)],
                [("", self._td_fallback), ("", self._td_require_fix)],
                [("IMU max age (ms)", self._td_imu_max_age), ("Static heading (deg)", self._td_heading)],
                [("Static mount lat", self._td_orig_lat), ("Static mount lon", self._td_orig_lon)],
                [("Static mount alt (m)", self._td_orig_alt), ("", btn_clear_orig)],
            ],
        )

        # Mount geometry / conventions
        self._td_off_up = spin_float(ref.mount_offset_up_m, -200.0, 200.0, 3, "Mount centre above the IMU (m)")
        self._td_off_fwd = spin_float(ref.mount_offset_forward_m, -200.0, 200.0, 3, "Mount centre forward of the IMU (m)")
        self._td_off_stbd = spin_float(ref.mount_offset_starboard_m, -200.0, 200.0, 3, "Mount centre to starboard of the IMU (m)")
        self._td_yaw_offset = spin_float(ref.mount_yaw_offset_deg, -360.0, 360.0, 3, "PAN 0 direction relative to the bow, clockwise (deg)")
        self._td_heading_offset = spin_float(ref.heading_offset_deg, -360.0, 360.0, 3, "Added to the IMU heading: installation yaw / magnetic declination (deg)")
        self._td_heading_sign = combo(("1", "-1"), str(int(ref.heading_sign)))
        self._td_heading_sign.setToolTip("-1 if the IMU heading increases anticlockwise")
        self._td_pan_sign = combo(("1", "-1"), str(int(ref.pan_sign)))
        self._td_pan_sign.setToolTip("1: positive PAN is clockwise seen from above")
        self._td_attitude = QCheckBox("Compensate roll/pitch")
        self._td_attitude.setToolTip("Compensate ship roll/pitch (Z-Y-X rotation; IMU Euler convention unverified)")
        self._td_attitude.setChecked(bool(ref.use_attitude_compensation))
        self._td_polar_bearing_ref = combo(TD_POLAR_BEARING_REFERENCES, ref.polar_bearing_reference)
        self._td_polar_bearing_ref.setToolTip("TRUE_NORTH: radar bearing is true (heading used). SHIP_RELATIVE: from the bow.")
        self._td_lever_warning = QLabel("")
        self._td_lever_warning.setWordWrap(True)
        self._td_lever_warning.setStyleSheet("color: #ffb300; font-weight: bold;")
        self._td_off_fwd.valueChanged.connect(self._td_update_lever_warning)
        self._td_off_stbd.valueChanged.connect(self._td_update_lever_warning)
        geometry_group = self._make_pair_grid_group(
            "Mount Geometry / Conventions",
            [
                [("Lever arm up / fwd / stbd (m)",
                  self._stack_row([self._td_off_up, self._td_off_fwd, self._td_off_stbd]))],
                [("", self._td_lever_warning)],
                [("Mount yaw offset (deg)", self._td_yaw_offset), ("Heading offset (deg)", self._td_heading_offset)],
                [("Heading sign", self._td_heading_sign), ("PAN sign", self._td_pan_sign)],
                [("Polar bearing ref.", self._td_polar_bearing_ref), ("", self._td_attitude)],
            ],
        )

        # LIVE read-only labels (refreshed ~2 Hz from the TD IMU adapter)
        self._td_live_labels: dict[str, QLabel] = {}
        live_rows = []
        for key, title in (
            ("imu_link", "IMU link"),
            ("heading", "Ship heading"),
            ("imu_position", "IMU lat / lon / alt"),
            ("mount_position", "Mount lat / lon / alt"),
            ("gps_fix", "GPS fix"),
            ("pose", "TD pose status"),
        ):
            label = QLabel("-")
            label.setWordWrap(True)
            label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            self._td_live_labels[key] = label
            live_rows.append([(title, label)])
        live_group = self._make_pair_grid_group("LIVE (read-only, from IMU)", live_rows, vertical_spacing=4)
        self._td_live_provider = None
        self._td_live_timer = QTimer(self)
        self._td_live_timer.setInterval(500)
        self._td_live_timer.timeout.connect(self._td_refresh_live)
        self._td_live_timer.start()

        # Panel monitor
        self._td_panel_enabled = QCheckBox("Monitor panel button for TD ON/OFF")
        self._td_panel_enabled.setChecked(bool(td.panel_monitor_enabled))
        self._td_panel_id = spin_int(td.panel_button_id, 1, 65535, "Panel button ID that toggles TD ON/OFF")
        self._td_panel_debounce = spin_int(td.button_debounce_ms, 0, 5000, "Button debounce (ms)")
        self._td_conflict_label = QLabel("")
        self._td_conflict_label.setWordWrap(True)
        self._td_panel_id.valueChanged.connect(self._td_refresh_conflict_label)
        panel_group = self._make_form_group(
            "Panel Monitor",
            [
                ("", self._td_panel_enabled),
                ("Button ID", self._td_panel_id),
                ("Debounce (ms)", self._td_panel_debounce),
                ("", self._td_conflict_label),
            ],
        )

        # Motion
        pan_drive = self._cfg.drive_pan
        tilt_drive = self._cfg.drive_tilt
        self._td_pan_vel = spin_float(td.pan_velocity, 1.0, 1000.0, 0, f"PAN velocity deg/s (<= drive {pan_drive.velocity:g})")
        self._td_pan_acc = spin_float(td.pan_accel, 1.0, 1000.0, 0, f"PAN accel deg/s^2 (<= drive {pan_drive.accel:g})")
        self._td_pan_dec = spin_float(td.pan_decel, 1.0, 1000.0, 0, f"PAN decel deg/s^2 (<= drive {pan_drive.decel:g})")
        self._td_tilt_vel = spin_float(td.tilt_velocity, 1.0, 1000.0, 0, f"TILT velocity deg/s (<= drive {tilt_drive.velocity:g})")
        self._td_tilt_acc = spin_float(td.tilt_accel, 1.0, 1000.0, 0, f"TILT accel deg/s^2 (<= drive {tilt_drive.accel:g})")
        self._td_tilt_dec = spin_float(td.tilt_decel, 1.0, 1000.0, 0, f"TILT decel deg/s^2 (<= drive {tilt_drive.decel:g})")
        self._td_default_tilt = spin_float(td.default_tilt_deg, -90.0, 90.0, 2, "Tilt used for 2D targets (shown as 'tilt assumed')")
        self._td_arrival_tol = spin_float(td.arrival_tolerance_deg, 0.0, 10.0, 3, "Arrival tolerance per axis (deg)")
        self._td_move_timeout = spin_float(td.move_timeout_s, 1.0, 600.0, 1, "Release drive-busy after this many seconds (s)")
        motion_group = self._make_form_group(
            "Motion (whole numbers; limited by Drive Limits & Motion)",
            [
                ("PAN velocity / accel / decel", self._stack_row([self._td_pan_vel, self._td_pan_acc, self._td_pan_dec])),
                ("TILT velocity / accel / decel", self._stack_row([self._td_tilt_vel, self._td_tilt_acc, self._td_tilt_dec])),
                ("Default tilt (deg)", self._td_default_tilt),
                ("Arrival tolerance (deg)", self._td_arrival_tol),
                ("Move timeout (s)", self._td_move_timeout),
            ],
        )

        # Diagnostics
        self._td_diag_enabled = QCheckBox("Publish TD diagnostics (heartbeat + reject events)")
        self._td_diag_enabled.setChecked(bool(dg.enabled))
        self._td_diag_group = line(dg.multicast_group, "TD diagnostics multicast group", ip=True)
        self._td_diag_port = spin_int(dg.multicast_port, 1, 65535, "TD diagnostics port")
        self._td_diag_hz = spin_float(dg.heartbeat_hz, 0.1, 10.0, 1, "Heartbeat rate (Hz)")
        self._td_diag_iface = line(dg.iface, "TD diagnostics interface IP (optional)", ip=True)
        self._td_diag_ttl = spin_int(dg.ttl, 0, 255, "Multicast TTL")
        diag_group = self._make_form_group(
            "Diagnostics",
            [
                ("", self._td_diag_enabled),
                ("Multicast group", self._td_diag_group),
                ("Port", self._td_diag_port),
                ("Heartbeat (Hz)", self._td_diag_hz),
                ("Interface (optional)", self._td_diag_iface),
                ("TTL", self._td_diag_ttl),
            ],
        )

        self._td_lock_label = QLabel("")
        self._td_lock_label.setStyleSheet("color: #ffb300; font-weight: bold;")
        self._td_lockable_widgets: list[QWidget] = [receiver_group, schema_group, reference_group, source_group,
                                                    geometry_group, motion_group]

        w = QWidget()
        lay = QVBoxLayout()
        note = QLabel(
            "Target Designator: receives target positions, presents the nearest one for ACCEPT/REJECT and, on "
            "ACCEPT, sends one PAN+TILT position move through the normal guarded command path. Changes apply on Apply."
        )
        note.setWordWrap(True)
        lay.addWidget(note)
        lay.addWidget(self._td_lock_label)
        sub_tabs = QTabWidget()
        sub_tabs.addTab(self._make_grid_page([[general_group, panel_group]]), "General / Panel")
        sub_tabs.addTab(self._make_grid_page([[receiver_group, schema_group]]), "Receiver / Schema")
        sub_tabs.addTab(self._make_column_page([[reference_group, source_group], [geometry_group, live_group]]), "Reference")
        sub_tabs.addTab(self._make_grid_page([[motion_group, diag_group]]), "Motion / Diagnostics")
        lay.addWidget(sub_tabs)
        lay.addStretch(1)
        w.setLayout(lay)
        self._td_refresh_conflict_label()
        self._td_update_static_enable()
        self._td_update_lever_warning()
        self._td_apply_lock(False, "TD OFF")
        return w

    def _td_update_static_enable(self, *_args) -> None:
        """Static heading/position are editable only for STATIC sources or with fallback."""
        use_static = (
            self._td_heading_source.currentText() == "STATIC"
            or self._td_position_source.currentText() == "STATIC"
            or self._td_fallback.isChecked()
        )
        for widget in self._td_static_widgets:
            widget.setEnabled(use_static)

    def _td_update_lever_warning(self, *_args) -> None:
        if float(self._td_off_fwd.value()) == 0.0 and float(self._td_off_stbd.value()) == 0.0:
            self._td_lever_warning.setText("WARNING: lever arm forward/starboard = 0 (not measured?)")
        else:
            self._td_lever_warning.setText("")
        # Display only: an empty warning row takes no space.
        self._td_lever_warning.setVisible(bool(self._td_lever_warning.text()))

    def set_td_live_provider(self, provider) -> None:
        """provider() -> dict of LIVE label texts (keys as in _td_live_labels)."""
        self._td_live_provider = provider
        self._td_refresh_live()

    def _td_refresh_live(self) -> None:
        provider = self._td_live_provider
        if provider is None or not self.isVisible():
            return
        try:
            texts = provider() or {}
        except Exception as exc:  # noqa: BLE001 - display only
            texts = {"pose": f"live view failed: {exc}"}
        for key, label in self._td_live_labels.items():
            label.setText(str(texts.get(key, "-")))

    def _td_clear_position(self, lat: QDoubleSpinBox, lon: QDoubleSpinBox, alt: QDoubleSpinBox) -> None:
        lat.setValue(lat.minimum())
        lon.setValue(lon.minimum())
        alt.setValue(alt.minimum())

    @staticmethod
    def _td_opt_value(spin: QDoubleSpinBox):
        value = float(spin.value())
        return None if value <= float(spin.minimum()) else value

    def set_td_reserved_panel_ids(self, reserved: dict[int, str]) -> None:
        self._td_reserved_panel_ids = {int(k): str(v) for k, v in dict(reserved or {}).items()}
        self._td_refresh_conflict_label()

    def _td_refresh_conflict_label(self, *_args) -> None:
        button_id = int(self._td_panel_id.value())
        owner = self._td_reserved_panel_ids.get(button_id)
        if owner:
            self._td_conflict_label.setText(
                f"CONFLICT: button ID {button_id} is already assigned to {owner}. The TD button monitor will not run."
            )
            self._td_conflict_label.setStyleSheet("color: #ff5252; font-weight: bold;")
        else:
            self._td_conflict_label.setText(f"Button ID {button_id}: no conflict with existing panel mappings.")
            self._td_conflict_label.setStyleSheet("")

    def _td_apply_lock(self, locked: bool, text: str) -> None:
        self._td_locked = bool(locked)
        for widget in self._td_lockable_widgets:
            widget.setEnabled(not locked)
        self._td_lock_label.setText("Settings locked while TD is active" if locked else "")
        self._td_onoff_label.setText(text)

    def set_td_status(self, status) -> None:
        """Called by the main window with the latest TdStatus (GUI thread)."""
        if status is None:
            return
        if not bool(getattr(status, "feature_enabled", False)):
            text = "MODULE DISABLED"
        else:
            text = f"TD {'ON' if status.td_on else 'OFF'} | {status.mode} | {status.state}"
            text += f" | RX {'OK' if status.receiver_connected else 'DOWN'}"
            if status.config_errors:
                text += f" | CONFIG ERRORS: {len(status.config_errors)}"
            if status.panel_conflict:
                text += " | PANEL CONFLICT"
        locked = bool(getattr(status, "feature_enabled", False)) and bool(getattr(status, "td_on", False))
        self._td_apply_lock(locked, text)
        tip = "\n".join(list(getattr(status, "config_errors", ()) or ()) + [str(getattr(status, "receiver_description", ""))])
        self._td_onoff_label.setToolTip(tip)

    def _td_signature(self, cfg: AppConfig) -> tuple:
        return (
            tuple(sorted(vars(cfg.target_designator).items())),
            tuple(sorted(vars(cfg.td_receiver).items())),
            tuple(sorted(vars(cfg.td_reference).items())),
            tuple(sorted(vars(cfg.td_diagnostics).items())),
        )

    def _apply_td_widget_values(self, cfg: AppConfig) -> None:
        td = cfg.target_designator
        td.feature_enabled = bool(self._td_feature_enabled.isChecked())
        td.mode = self._td_mode.currentText().strip().upper()
        td.drive_output_enabled = bool(self._td_drive_output.isChecked())
        td.dry_run = bool(self._td_dry_run.isChecked())
        td.popup_enabled = bool(self._td_popup_enabled.isChecked())
        td.selection_metric = self._td_selection_metric.currentText().strip()
        td.selection_debounce_ms = int(self._td_selection_debounce.value())
        td.target_suppress_s = float(self._td_suppress.value())
        td.panel_monitor_enabled = bool(self._td_panel_enabled.isChecked())
        td.panel_button_id = int(self._td_panel_id.value())
        td.button_debounce_ms = int(self._td_panel_debounce.value())
        dg = cfg.td_diagnostics
        dg.enabled = bool(self._td_diag_enabled.isChecked())
        dg.multicast_group = self._td_diag_group.text().strip()
        dg.multicast_port = int(self._td_diag_port.value())
        dg.heartbeat_hz = float(self._td_diag_hz.value())
        dg.iface = self._td_diag_iface.text().strip()
        dg.ttl = int(self._td_diag_ttl.value())
        if self._td_locked:
            # Receiver, schema, reference and motion settings are locked while TD is ON.
            return
        rx = cfg.td_receiver
        rx.enabled = bool(self._td_rx_enabled.isChecked())
        rx.source_name = self._td_rx_source.text().strip()
        rx.receiver_mode = self._td_rx_mode.currentText().strip().upper()
        rx.bind_ip = self._td_rx_bind.text().strip()
        rx.port = int(self._td_rx_port.value())
        rx.multicast_group = self._td_rx_group.text().strip()
        rx.iface = self._td_rx_iface.text().strip()
        rx.loopback = bool(self._td_rx_loopback.isChecked())
        rx.max_packet_bytes = int(self._td_rx_max_packet.value())
        rx.auto_reconnect = bool(self._td_rx_reconnect.isChecked())
        rx.reconnect_delay_ms = int(self._td_rx_reconnect_ms.value())
        rx.message_format = self._td_rx_format.currentText().strip().upper()
        rx.schema = self._td_schema.currentText().strip().upper()
        rx.elevation_meaning = self._td_elev_meaning.currentText().strip()
        rx.polar_origin = self._td_polar_origin.currentText().strip().upper()
        td.data_timeout_ms = int(self._td_data_timeout.value())
        td.max_targets = int(self._td_max_targets.value())
        ref = cfg.td_reference
        ref.datum = self._td_datum.currentText().strip().upper()
        ref.ref_latitude = self._td_opt_value(self._td_ref_lat)
        ref.ref_longitude = self._td_opt_value(self._td_ref_lon)
        ref.ref_altitude_m = self._td_opt_value(self._td_ref_alt)
        ref.static_latitude = self._td_opt_value(self._td_orig_lat)
        ref.static_longitude = self._td_opt_value(self._td_orig_lon)
        ref.static_altitude_m = self._td_opt_value(self._td_orig_alt)
        ref.orig_latitude, ref.orig_longitude, ref.orig_altitude_m = (
            ref.static_latitude, ref.static_longitude, ref.static_altitude_m)  # legacy aliases
        ref.description = self._td_ref_desc.text().strip()
        ref.heading_source = self._td_heading_source.currentText().strip().upper()
        ref.position_source = self._td_position_source.currentText().strip().upper()
        ref.fallback_to_static = bool(self._td_fallback.isChecked())
        ref.require_gps_fix = bool(self._td_require_fix.isChecked())
        ref.imu_max_age_ms = int(self._td_imu_max_age.value())
        ref.static_heading_deg = float(self._td_heading.value())
        ref.mount_heading_deg = ref.static_heading_deg  # legacy alias
        ref.mount_offset_up_m = float(self._td_off_up.value())
        ref.mount_offset_forward_m = float(self._td_off_fwd.value())
        ref.mount_offset_starboard_m = float(self._td_off_stbd.value())
        ref.mount_yaw_offset_deg = float(self._td_yaw_offset.value())
        ref.heading_offset_deg = float(self._td_heading_offset.value())
        ref.heading_sign = int(self._td_heading_sign.currentText())
        ref.pan_sign = int(self._td_pan_sign.currentText())
        ref.pan_clockwise_positive = ref.pan_sign > 0  # legacy alias
        ref.use_attitude_compensation = bool(self._td_attitude.isChecked())
        ref.polar_bearing_reference = self._td_polar_bearing_ref.currentText().strip().upper()
        td.pan_velocity = float(self._td_pan_vel.value())
        td.pan_accel = float(self._td_pan_acc.value())
        td.pan_decel = float(self._td_pan_dec.value())
        td.tilt_velocity = float(self._td_tilt_vel.value())
        td.tilt_accel = float(self._td_tilt_acc.value())
        td.tilt_decel = float(self._td_tilt_dec.value())
        td.default_tilt_deg = float(self._td_default_tilt.value())
        td.arrival_tolerance_deg = float(self._td_arrival_tol.value())
        td.move_timeout_s = float(self._td_move_timeout.value())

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

    def _make_pair_grid_group(
        self,
        title: str,
        rows: list[list[tuple[str, QWidget]]],
        *,
        vertical_spacing: int = 8,
    ) -> QGroupBox:
        """Group with up to two (label, field) pairs per row; layout only.

        A pair with an empty label lets its widget use both label and field cells;
        the last item of a row spans the remaining columns.
        """
        grp = QGroupBox(title)
        grid = QGridLayout()
        grid.setContentsMargins(10, 10, 10, 10)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(vertical_spacing)
        pairs_per_row = max((len(row) for row in rows), default=1)
        total_cols = 2 * pairs_per_row
        for r, row in enumerate(rows):
            col = 0
            for i, (label, widget) in enumerate(row):
                last = i == len(row) - 1
                if label:
                    grid.addWidget(QLabel(label), r, col)
                    field_col = col + 1
                else:
                    field_col = col
                span = (total_cols - field_col) if last else (col + 2 - field_col)
                grid.addWidget(widget, r, field_col, 1, span)
                col += 2
        for c in range(1, total_cols, 2):
            grid.setColumnStretch(c, 1)
        grp.setLayout(grid)
        return grp

    def _make_column_page(self, columns: list[list[QWidget]]) -> QWidget:
        """Side-by-side columns of stacked groups, all aligned to the top (layout only)."""
        page = QWidget()
        outer = QHBoxLayout()
        outer.setContentsMargins(6, 6, 6, 6)
        outer.setSpacing(14)
        for groups in columns:
            col = QVBoxLayout()
            col.setSpacing(10)
            for grp in groups:
                col.addWidget(grp)
            col.addStretch(1)
            outer.addLayout(col, 1)
        page.setLayout(outer)
        return page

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
            self._tracker_enabled: "Enable or disable the tracker telemetry receiver.",
            self._tracker_group: "Multicast group used for tracker telemetry packets.",
            self._tracker_port: "UDP port used for tracker telemetry packets.",
            self._tracker_iface: "Optional local interface/IP for tracker multicast join.",
            self._tracker_loopback: "Receive this host's multicast tracker traffic as well as remote traffic.",
            self._tracker_stale: "Tracker telemetry is treated as stale after this many milliseconds.",
            self._tracking_guard_enabled: "Gate tracker updates when the target is lost, reacquired, or jumps implausibly.",
            self._tracking_reacquire_frames: "Number of consecutive valid tracker frames required before tracker motion resumes.",
            self._tracking_max_divergence: "Maximum accepted frame-to-frame vector error jump before the tracker is held.",
            self._tracking_max_axis_divergence: "Maximum accepted frame-to-frame jump on either single axis.",
            self._tracking_max_divergence_rate: "Maximum accepted apparent tracker jump rate derived from consecutive valid frames.",
            self._tracking_reacquire_rate_scale: "Temporary scale applied to vector max rate immediately after tracker reacquisition.",
            self._tracking_reacquire_accel_scale: "Temporary scale applied to vector accel/decel limits immediately after tracker reacquisition.",
            self._tracking_reacquire_ramp: "Duration of the reduced-authority ramp after tracker reacquisition.",
            self._feedback_latency_ms: "Downstream delay between feedback query and feedback response arrival. Applied only as tracker feedback timestamp compensation, not drive settle latency.",
            self._tracker_settle_alert_enabled: "Enable a one-shot audible cue when tracker slew settles near target.",
            self._tracker_settle_alert_error: "Tracker settle beep arms when vector error stays at or below this threshold.",
            self._tracker_settle_alert_dwell_ms: "Time the vector error must continuously remain inside the threshold before the beep fires.",
            self._tracker_settle_alert_hz: "Frequency of the tracker settle beep in hertz.",
            self._tracker_settle_alert_duration_ms: "Duration of the tracker settle beep in milliseconds.",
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
            self._tracking_mode,
            self._tracking_runtime_enabled,
            self._tracking_control_hz,
            self._tracking_guard_enabled,
            self._tracking_reacquire_frames,
            self._tracking_max_divergence,
            self._tracking_max_axis_divergence,
            self._tracking_max_divergence_rate,
            self._tracking_reacquire_rate_scale,
            self._tracking_reacquire_accel_scale,
            self._tracking_reacquire_ramp,
            self._tracker_emit_min_period,
            self._tracker_emit_max_period,
            self._tracker_emit_on_quantum,
            self._tracker_pair_axis,
            self._vector_kp,
            self._vector_kd_opening,
            self._vector_ff,
            self._vector_max_rate,
            self._vector_max_accel,
            self._vector_max_decel,
            self._vector_max_jerk,
            self._feedback_latency_ms,
            self._angle_quantum,
            self._velocity_quantum,
            self._accel_quantum,
            self._min_effective_angle,
            self._min_effective_velocity,
            self._min_effective_accel,
            self._settle_enter,
            self._settle_fine,
            self._settle_hold_enter,
            self._settle_rate,
            self._settle_fine_rate,
            self._settle_accel,
            self._settle_fine_accel,
            self._settle_jerk,
            self._direction_freeze,
            self._tracker_settle_alert_enabled,
            self._tracker_settle_alert_error,
            self._tracker_settle_alert_dwell_ms,
            self._tracker_settle_alert_hz,
            self._tracker_settle_alert_duration_ms,
            self._tracking_log_ticks,
            self._tracking_log_no_emit,
            self._tracking_log_feedback,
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
            bool(cfg.tracker_telemetry.enabled),
            str(cfg.tracker_telemetry.group_addr),
            int(cfg.tracker_telemetry.port),
            str(cfg.tracker_telemetry.iface),
            bool(cfg.tracker_telemetry.loopback),
            int(cfg.tracker_telemetry.staleness_ms),
            str(cfg.tracking.mode),
            bool(cfg.tracking.enabled),
            int(cfg.tracking.control_loop_hz),
            bool(cfg.tracking_guard.enabled),
            int(cfg.tracking_guard.reacquire_valid_frames),
            float(cfg.tracking_guard.max_divergence_deg),
            float(cfg.tracking_guard.max_axis_divergence_deg),
            float(cfg.tracking_guard.max_divergence_rate_deg_s),
            float(cfg.tracking_guard.reacquire_rate_scale),
            float(cfg.tracking_guard.reacquire_accel_scale),
            float(cfg.tracking_guard.reacquire_ramp_sec),
            float(cfg.command_output.command_emit_min_period_sec),
            float(cfg.command_output.command_emit_max_period_sec),
            bool(cfg.command_output.emit_only_on_quantum),
            bool(cfg.command_output.pair_axis_commands),
            float(cfg.vector_control.vector_kp),
            float(cfg.vector_control.vector_kd_opening),
            float(cfg.vector_control.vector_ff),
            float(cfg.vector_control.vector_max_rate_deg_s),
            float(cfg.vector_control.vector_max_accel_deg_s2),
            float(cfg.vector_control.vector_max_decel_deg_s2),
            float(cfg.vector_control.vector_max_jerk_deg_s3),
            float(cfg.vector_control.feedback_latency_ms),
            float(cfg.quantization.angle_quantum_deg),
            float(cfg.quantization.velocity_quantum_deg_s),
            float(cfg.quantization.accel_quantum_deg_s2),
            float(cfg.quantization.min_effective_angle_deg),
            float(cfg.quantization.min_effective_velocity_deg_s),
            float(cfg.quantization.min_effective_accel_deg_s2),
            float(cfg.vector_settle.settle_enter_error_deg),
            float(cfg.vector_settle.fine_settle_error_deg),
            float(cfg.vector_settle.hold_enter_error_deg),
            float(cfg.vector_settle.settle_rate_deg_s),
            float(cfg.vector_settle.fine_settle_rate_deg_s),
            float(cfg.vector_settle.settle_accel_deg_s2),
            float(cfg.vector_settle.fine_settle_accel_deg_s2),
            float(cfg.vector_settle.settle_jerk_deg_s3),
            float(cfg.vector_settle.direction_freeze_below_error_deg),
            float(cfg.vector_settle.direction_reversal_confirm_deg),
            float(cfg.vector_settle.direction_max_rate_deg_s),
            float(cfg.vector_settle.direction_max_accel_deg_s2),
            float(cfg.vector_settle.centre_hold_target_blend_ratio),
            float(cfg.vector_settle.precision_track_rate_floor_deg_s),
            float(cfg.vector_settle.recovery_track_rate_floor_deg_s),
            float(cfg.vector_settle.reversal_confirm_error_gate_deg),
            float(cfg.vector_settle.reversal_confirm_error_gate_multiplier),
            bool(cfg.tracker_settle_alert.enabled),
            float(cfg.tracker_settle_alert.error_threshold_deg),
            int(cfg.tracker_settle_alert.stable_dwell_ms),
            int(cfg.tracker_settle_alert.beep_hz),
            int(cfg.tracker_settle_alert.beep_duration_ms),
            bool(cfg.tracking_diagnostics.log_control_ticks),
            bool(cfg.tracking_diagnostics.log_no_emit_reasons),
            bool(cfg.tracking_diagnostics.log_feedback_samples),
            int(cfg.tracking.feedback_lost_timeout_ms),
            int(cfg.tracking.feedback_degraded_timeout_ms),
            float(cfg.tracking.required_max_rate_deg_s),
            int(cfg.command_dispatch.vector_window_ms),
            float(cfg.command_dispatch.vector_priority_rate_deg_s),
            int(cfg.command_dispatch.vector_max_wait_cycles),
            int(cfg.command_dispatch.vector_plan_hold_cycles),
            float(cfg.command_dispatch.vector_plan_hold_min_error_deg),
            float(cfg.command_dispatch.vector_command_delta_scale),
            int(cfg.command_dispatch.vector_command_delta_recent_ms),
            float(cfg.command_dispatch.vector_max_target_offset_deg),
            int(cfg.command_dispatch.dispatch_rebalance_streak_threshold),
            float(cfg.command_dispatch.dispatch_rebalance_score_margin),
            int(cfg.command_dispatch.feedback_slew_min_interval_ms),
        )

    def _test_tracker_settle_beep(self) -> None:
        hz = max(1, int(self._tracker_settle_alert_hz.value()))
        duration_ms = max(1, int(self._tracker_settle_alert_duration_ms.value()))

        def _play() -> None:
            try:
                import winsound

                winsound.Beep(hz, duration_ms)
                return
            except Exception:
                pass
            try:
                QApplication.beep()
            except Exception:
                pass

        threading.Thread(target=_play, name="settings-test-beep", daemon=True).start()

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
        prev_td = self._td_signature(self._cfg)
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
        self._apply_td_widget_values(candidate)
        td_changed = prev_td != self._td_signature(candidate)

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
            live_applied_sections.append("Tracker telemetry settings")
        if td_changed:
            live_applied_sections.append("Target Designator (TD receiver/publisher only)")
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
                "td_changed": bool(td_changed),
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
        cfg.tracking.mode = "vector"
        cfg.tracking.enabled = bool(self._tracking_runtime_enabled.isChecked())
        cfg.tracking.control_loop_hz = int(self._tracking_control_hz.value())
        cfg.tracking_guard.enabled = bool(self._tracking_guard_enabled.isChecked())
        cfg.tracking_guard.reacquire_valid_frames = int(self._tracking_reacquire_frames.value())
        cfg.tracking_guard.max_divergence_deg = float(self._tracking_max_divergence.value())
        cfg.tracking_guard.max_axis_divergence_deg = float(self._tracking_max_axis_divergence.value())
        cfg.tracking_guard.max_divergence_rate_deg_s = float(self._tracking_max_divergence_rate.value())
        cfg.tracking_guard.reacquire_rate_scale = float(self._tracking_reacquire_rate_scale.value())
        cfg.tracking_guard.reacquire_accel_scale = float(self._tracking_reacquire_accel_scale.value())
        cfg.tracking_guard.reacquire_ramp_sec = float(self._tracking_reacquire_ramp.value())
        cfg.command_output.command_emit_min_period_sec = float(self._tracker_emit_min_period.value())
        cfg.command_output.command_emit_max_period_sec = float(self._tracker_emit_max_period.value())
        cfg.command_output.emit_only_on_quantum = bool(self._tracker_emit_on_quantum.isChecked())
        cfg.command_output.pair_axis_commands = bool(self._tracker_pair_axis.isChecked())
        cfg.vector_control.vector_kp = float(self._vector_kp.value())
        cfg.vector_control.vector_kd_opening = float(self._vector_kd_opening.value())
        cfg.vector_control.vector_ff = float(self._vector_ff.value())
        cfg.vector_control.vector_max_rate_deg_s = float(self._vector_max_rate.value())
        cfg.vector_control.vector_max_accel_deg_s2 = float(self._vector_max_accel.value())
        cfg.vector_control.vector_max_decel_deg_s2 = float(self._vector_max_decel.value())
        cfg.vector_control.vector_max_jerk_deg_s3 = float(self._vector_max_jerk.value())
        cfg.vector_control.feedback_latency_ms = float(self._feedback_latency_ms.value())
        cfg.quantization.angle_quantum_deg = float(self._angle_quantum.value())
        cfg.quantization.velocity_quantum_deg_s = float(self._velocity_quantum.value())
        cfg.quantization.accel_quantum_deg_s2 = float(self._accel_quantum.value())
        cfg.quantization.min_effective_angle_deg = float(self._min_effective_angle.value())
        cfg.quantization.min_effective_velocity_deg_s = float(self._min_effective_velocity.value())
        cfg.quantization.min_effective_accel_deg_s2 = float(self._min_effective_accel.value())
        cfg.vector_settle.settle_enter_error_deg = float(self._settle_enter.value())
        cfg.vector_settle.fine_settle_error_deg = float(self._settle_fine.value())
        cfg.vector_settle.hold_enter_error_deg = float(self._settle_hold_enter.value())
        cfg.vector_settle.settle_rate_deg_s = float(self._settle_rate.value())
        cfg.vector_settle.fine_settle_rate_deg_s = float(self._settle_fine_rate.value())
        cfg.vector_settle.settle_accel_deg_s2 = float(self._settle_accel.value())
        cfg.vector_settle.fine_settle_accel_deg_s2 = float(self._settle_fine_accel.value())
        cfg.vector_settle.settle_jerk_deg_s3 = float(self._settle_jerk.value())
        cfg.vector_settle.direction_freeze_below_error_deg = float(self._direction_freeze.value())
        cfg.vector_settle.centre_hold_target_blend_ratio = float(self._centre_hold_blend.value())
        cfg.vector_settle.precision_track_rate_floor_deg_s = float(self._precision_track_rate_floor.value())
        cfg.vector_settle.recovery_track_rate_floor_deg_s = float(self._recovery_track_rate_floor.value())
        cfg.vector_settle.reversal_confirm_error_gate_deg = float(self._reversal_confirm_gate.value())
        cfg.vector_settle.reversal_confirm_error_gate_multiplier = float(self._reversal_confirm_gate_multiplier.value())
        cfg.tracker_settle_alert.enabled = bool(self._tracker_settle_alert_enabled.isChecked())
        cfg.tracker_settle_alert.error_threshold_deg = float(self._tracker_settle_alert_error.value())
        cfg.tracker_settle_alert.stable_dwell_ms = int(self._tracker_settle_alert_dwell_ms.value())
        cfg.tracker_settle_alert.beep_hz = int(self._tracker_settle_alert_hz.value())
        cfg.tracker_settle_alert.beep_duration_ms = int(self._tracker_settle_alert_duration_ms.value())
        cfg.tracking_diagnostics.log_control_ticks = bool(self._tracking_log_ticks.isChecked())
        cfg.tracking_diagnostics.log_no_emit_reasons = bool(self._tracking_log_no_emit.isChecked())
        cfg.tracking_diagnostics.log_feedback_samples = bool(self._tracking_log_feedback.isChecked())
        cfg.command_dispatch.vector_window_ms = int(self._dispatch_window_ms.value())
        cfg.command_dispatch.vector_priority_rate_deg_s = float(self._dispatch_priority_rate.value())
        cfg.command_dispatch.vector_max_wait_cycles = int(self._dispatch_max_wait_cycles.value())
        cfg.command_dispatch.vector_plan_hold_cycles = int(self._dispatch_plan_hold_cycles.value())
        cfg.command_dispatch.vector_plan_hold_min_error_deg = float(self._dispatch_plan_hold_min_error.value())
        cfg.command_dispatch.vector_command_delta_scale = float(self._dispatch_command_delta_scale.value())
        cfg.command_dispatch.vector_command_delta_recent_ms = int(self._dispatch_command_delta_recent_ms.value())
        cfg.command_dispatch.vector_max_target_offset_deg = float(self._dispatch_max_target_offset.value())
        cfg.command_dispatch.dispatch_rebalance_streak_threshold = int(self._dispatch_rebalance_streak.value())
        cfg.command_dispatch.dispatch_rebalance_score_margin = float(self._dispatch_rebalance_margin.value())
        cfg.command_dispatch.feedback_slew_min_interval_ms = int(self._dispatch_feedback_slew_interval_ms.value())

        cfg.ui.font_point_size = int(self._font.value())
        cfg.ui.theme = self._theme.currentText()

    def _start_learn(self) -> None:
        self._learn_active = True
        self._map_btn_idx.setText("Press a joystick button...")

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


