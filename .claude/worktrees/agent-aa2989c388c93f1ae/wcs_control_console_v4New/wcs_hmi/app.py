"""
@file       app.py
@brief      Application bootstrap for the WCS control console.
@details    This module wires together configuration loading, telemetry transports,
            the in-memory drive state model, safety policy, operator input devices,
            and the Qt main window. It is the central composition root for the
            application, meaning object creation happens here and the rest of the
            codebase mostly receives already-constructed collaborators.
@author
@date
@version
"""

from __future__ import annotations

from pathlib import Path

from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QApplication

from wcs_hmi.config import AppConfig
from wcs_hmi.controller.command_builder import CommandBuilder
from wcs_hmi.controller.joystick import JoystickController
from wcs_hmi.controller.panel_io import PanelIoController
from wcs_hmi.controller.safety_gate import SafetyGate
from wcs_hmi.model.drive_state import DriveStateModel
from wcs_hmi.sim.sim_telemetry import SimTelemetrySource
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.tracking.production_check import build_tracking_startup_messages
from wcs_hmi.transport.imu_multicast import ImuMulticastReceiver
from wcs_hmi.transport.multicast import MulticastTransport
from wcs_hmi.transport.tracker_telemetry import TrackerTelemetryReceiver
from wcs_hmi.transport.wcs_status_multicast import WcsStatusMulticastPublisher
from wcs_hmi.ui.main_window import MainWindow
from wcs_hmi.wcs_log.event_log import configure_logging, get_event_log


def run_app(app: QApplication) -> int:
    """
    @brief      Build the runtime object graph and start the operator interface.
    @details    The function loads persistent configuration, configures logging,
                constructs transports and controllers, connects Qt signals between
                producers and consumers, starts background telemetry sources, and
                finally enters the Qt event loop. When the event loop exits it stops
                all runtime services in reverse order.
    @param[in]  app QApplication Shared Qt application instance created by the
                process entry point.
    @return     int Qt event-loop exit status code.
    @note       This function acts as the application's composition root.
    @warning    Startup order matters: the model must be connected before telemetry
                receivers start, otherwise early packets could be dropped.
    @see        main.main
    """
    base_dir = Path(__file__).resolve().parents[1]
    cfg_path = base_dir / "config.ini"
    defaults_path = base_dir / "config.ultra_conservative.in"
    structs_path = base_dir / "multicast_telemetry_structs.json"

    cfg = AppConfig.load(str(cfg_path), defaults_path=str(defaults_path) if defaults_path.exists() else None)
    configure_logging(cfg)
    event_log = get_event_log()
    event_log.info(f"Config loaded from: {cfg_path}")
    if defaults_path.exists():
        event_log.info(f"Live-safe defaults layered from: {defaults_path}")
    for level, message in build_tracking_startup_messages(cfg):
        if level == "INFO":
            event_log.info(message)
        else:
            event_log.warn(message)

    structs = TelemetryStructs.load_from_file(str(structs_path))
    model = DriveStateModel(cfg, structs, event_log)
    safety_gate = SafetyGate(cfg, structs)
    command_builder = CommandBuilder(cfg, structs)

    transport = MulticastTransport(cfg, structs, event_log)
    transport.telemetry_received.connect(model.on_telemetry)
    transport.rx_link_state_changed.connect(model.on_link_state_changed)
    tracker_transport = TrackerTelemetryReceiver(cfg.tracker_telemetry, cfg.transport, event_log)
    tracker_transport.telemetry_received.connect(model.on_tracker_telemetry)
    camera_transport = TrackerTelemetryReceiver(cfg.camera_telemetry, cfg.transport, event_log)
    camera_transport.telemetry_received.connect(model.on_camera_telemetry)
    imu_transport = ImuMulticastReceiver(cfg.imu_telemetry, cfg.transport, event_log)
    imu_transport.telemetry_received.connect(model.on_imu_telemetry)

    sim = SimTelemetrySource(cfg, structs, event_log)
    sim.telemetry_generated.connect(model.on_telemetry)

    joystick = JoystickController(cfg, event_log)
    panel_io = PanelIoController(cfg.panel_io, event_log)

    window = MainWindow(
        cfg=cfg,
        config_path=cfg_path,
        structs=structs,
        model=model,
        safety_gate=safety_gate,
        command_builder=command_builder,
        transport=transport,
        sim_source=sim,
        joystick=joystick,
        panel_io=panel_io,
        tracker_transport=tracker_transport,
        camera_transport=camera_transport,
        imu_transport=imu_transport,
        status_publisher=None,
        status_timer=None,
        event_log=event_log,
    )
    status_publisher = WcsStatusMulticastPublisher(
        cfg=cfg,
        structs=structs,
        model=model,
        status_provider=window.wcs_status_snapshot,
        event_log=event_log,
    )
    window.show_locked()

    housekeeping_timer = QTimer()
    housekeeping_timer.setInterval(500)
    housekeeping_timer.timeout.connect(window.on_heartbeat)
    housekeeping_timer.start()

    control_timer = QTimer()
    control_timer.setInterval(max(10, int(getattr(cfg.tracker_control, "update_period_ms", 50))))
    control_timer.timeout.connect(window.on_control_tick)
    control_timer.start()

    if cfg.app.simulated_telemetry:
        sim.start()
    else:
        transport.start()
    tracker_transport.start()
    camera_transport.start()
    imu_transport.start()

    joystick.command_requested.connect(window.on_command_requested_from_joystick)
    joystick.start()
    panel_io.start()
    status_publisher.start()

    status_timer = QTimer()
    status_timer.setInterval(max(50, int(cfg.wcs_status_multicast.cadence_ms)))
    status_timer.timeout.connect(status_publisher.publish_now)
    window.status_publisher = status_publisher
    window.status_timer = status_timer
    if bool(cfg.wcs_status_multicast.enabled):
        status_timer.start()
        status_publisher.publish_now()

    rc = app.exec()

    status_timer.stop()
    control_timer.stop()
    housekeeping_timer.stop()
    joystick.stop()
    panel_io.stop()
    sim.stop()
    tracker_transport.stop()
    camera_transport.stop()
    imu_transport.stop()
    status_publisher.stop()
    transport.stop()
    return rc



