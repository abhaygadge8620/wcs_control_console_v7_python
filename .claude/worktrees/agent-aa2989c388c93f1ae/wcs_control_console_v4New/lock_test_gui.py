from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Any

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QColor
from PyQt6.QtWidgets import (
    QApplication,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from wcs_hmi.config import AppConfig
from wcs_hmi.controller.command_builder import CommandBuilder
from wcs_hmi.model.drive_state import DriveState, DriveStateModel
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.multicast import MulticastTransport
from wcs_hmi.ui.styles import build_stylesheet
from wcs_hmi.wcs_log.event_log import Event, configure_logging, get_event_log


class LockTestWindow(QMainWindow):
    def __init__(
        self,
        cfg: AppConfig,
        model: DriveStateModel,
        transport: MulticastTransport,
        command_builder: CommandBuilder,
    ) -> None:
        super().__init__()
        self.cfg = cfg
        self.model = model
        self.transport = transport
        self.command_builder = command_builder
        self.event_log = get_event_log()
        self._pending_feedback: dict[str, dict[str, Any]] = {}
        self._last_state_seen: dict[str, str] = {"PAN": "", "TILT": ""}
        self._refresh_timer = QTimer(self)
        self._refresh_timer.setSingleShot(True)
        self._refresh_timer.setInterval(33)
        self._refresh_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._refresh_timer.timeout.connect(self.refresh_view)

        self.setWindowTitle("Lock / Unlock Test Console")
        self.resize(980, 700)
        self.setStyleSheet(build_stylesheet(cfg))

        self._status_link = QLabel("LINK: STARTUP")
        self._status_link.setObjectName("mono")
        self._status_cmd = QLabel("COMMAND: IDLE")
        self._status_cmd.setObjectName("mono")
        self._status_tx = QLabel("")
        self._status_tx.setObjectName("mono")
        self._status_tx.setWordWrap(True)

        self._axis_widgets = {
            "PAN": self._build_axis_box("PAN"),
            "TILT": self._build_axis_box("TILT"),
        }

        self._events = QTextEdit()
        self._events.setReadOnly(True)
        self._events.setLineWrapMode(QTextEdit.LineWrapMode.NoWrap)

        top = QVBoxLayout()
        status_row = QVBoxLayout()
        status_row.addWidget(self._status_link)
        status_row.addWidget(self._status_cmd)
        status_row.addWidget(self._status_tx)
        top.addLayout(status_row)

        axes_row = QGridLayout()
        axes_row.setHorizontalSpacing(12)
        axes_row.addWidget(self._axis_widgets["PAN"]["group"], 0, 0)
        axes_row.addWidget(self._axis_widgets["TILT"]["group"], 0, 1)
        top.addLayout(axes_row)

        log_box = QGroupBox("Event Log")
        log_layout = QVBoxLayout()
        log_layout.addWidget(self._events)
        log_box.setLayout(log_layout)
        top.addWidget(log_box, 1)

        root = QWidget()
        root.setLayout(top)
        self.setCentralWidget(root)

        self.model.changed.connect(self._schedule_refresh)
        self.model.axis_feedback_changed.connect(self._on_axis_feedback_changed)
        self.transport.rx_link_state_changed.connect(self._on_link_state_changed)
        self.event_log.event_added.connect(self._on_event_added)

        for ev in self.event_log.events():
            self._append_event(ev)

        self._set_tx_status()
        self.refresh_view()

    def _schedule_refresh(self) -> None:
        if self._refresh_timer.isActive():
            return
        self._refresh_timer.start()

    def _build_axis_box(self, axis: str) -> dict[str, Any]:
        box = QGroupBox(axis)
        layout = QVBoxLayout()

        state = QLabel("UNKNOWN")
        state.setAlignment(Qt.AlignmentFlag.AlignCenter)
        state.setMinimumHeight(48)
        state.setObjectName("mono")

        detail = QLabel("-")
        detail.setWordWrap(True)
        detail.setObjectName("mono")

        feedback = QLabel("No pending command")
        feedback.setWordWrap(True)
        feedback.setObjectName("mono")

        btn_lock = QPushButton("LOCK")
        btn_unlock = QPushButton("UNLOCK")
        btn_lock.clicked.connect(lambda: self._send_lock_command(axis, True))
        btn_unlock.clicked.connect(lambda: self._send_lock_command(axis, False))

        btn_lock_all = None
        btn_unlock_all = None
        if axis == "PAN":
            btn_lock_all = QPushButton("LOCK BOTH")
            btn_unlock_all = QPushButton("UNLOCK BOTH")
            btn_lock_all.clicked.connect(lambda: self._send_both(True))
            btn_unlock_all.clicked.connect(lambda: self._send_both(False))

        row = QHBoxLayout()
        row.addWidget(btn_lock)
        row.addWidget(btn_unlock)

        layout.addWidget(state)
        layout.addWidget(detail)
        layout.addWidget(feedback)
        layout.addLayout(row)

        if btn_lock_all is not None and btn_unlock_all is not None:
            both_row = QHBoxLayout()
            both_row.addWidget(btn_lock_all)
            both_row.addWidget(btn_unlock_all)
            layout.addLayout(both_row)

        box.setLayout(layout)
        return {
            "group": box,
            "state": state,
            "detail": detail,
            "feedback": feedback,
            "btn_lock": btn_lock,
            "btn_unlock": btn_unlock,
        }

    def _send_both(self, lock: bool) -> None:
        self._send_lock_command("PAN", lock)
        self._send_lock_command("TILT", lock)

    def _send_lock_command(self, axis: str, lock: bool) -> None:
        axis_name = str(axis or "").upper().strip()
        try:
            if axis_name == "PAN":
                req = self.command_builder.cmd_pan_lock() if lock else self.command_builder.cmd_pan_unlock()
            else:
                req = self.command_builder.cmd_tilt_lock() if lock else self.command_builder.cmd_tilt_unlock()
            payload = self.command_builder.build(req)
            payload.setdefault("meta", {})
            payload["meta"]["pri_kind"] = "LOCK" if lock else "UNLOCK"
            payload["meta"]["axis"] = axis_name
            self.transport.send_command(payload)
        except Exception as exc:
            detail = f"{axis_name} {'LOCK' if lock else 'UNLOCK'} failed: {exc}"
            self._set_command_status(detail, tone="error")
            self.event_log.error(detail)
            return

        self._pending_feedback[axis_name] = {
            "action": "LOCK" if lock else "UNLOCK",
            "expected": "LOCKED" if lock else "UNLOCKED",
            "sent_ms": int(time.time() * 1000),
        }
        detail = f"{axis_name} {'LOCK' if lock else 'UNLOCK'} sent; waiting for telemetry"
        self._set_command_status(detail, tone="good")
        self._axis_widgets[axis_name]["feedback"].setText(detail)

    def _on_link_state_changed(self, state: str) -> None:
        link = str(state or "LOST").upper().strip()
        tone = "good" if link == "OK" else ("warn" if link == "STALE" else "error")
        self._set_label_tone(self._status_link, f"LINK: {link}", tone)
        self._schedule_refresh()

    def _on_axis_feedback_changed(self, axis: str) -> None:
        self._resolve_feedback(str(axis or "").upper().strip())
        self._schedule_refresh()

    def refresh_view(self) -> None:
        self._resolve_feedback()
        self._set_tx_status()
        for axis_name, state in (("PAN", self.model.pan), ("TILT", self.model.tilt)):
            self._update_axis_ui(axis_name, state)
        link = str(self.model.link_state or "LOST").upper().strip()
        tone = "good" if link == "OK" else ("warn" if link == "STALE" else "error")
        self._set_label_tone(self._status_link, f"LINK: {link}", tone)

    def _update_axis_ui(self, axis_name: str, state: DriveState) -> None:
        widgets = self._axis_widgets[axis_name]
        lock_text = str(state.lock_state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
        if lock_text == "UNLOCKED":
            tone = "good"
        elif lock_text == "INTERMEDIATE":
            tone = "warn"
        elif lock_text == "LOCKED":
            tone = "error"
        else:
            tone = "neutral"

        self._set_label_tone(widgets["state"], lock_text, tone)
        widgets["detail"].setText(
            "\n".join(
                [
                    f"telemetry={'STALE' if state.comms.stale else 'LIVE'}",
                    f"valid={'YES' if state.lock_state_valid else 'NO'}",
                    f"sensor_a={state.lock_sensor_a if state.lock_sensor_a is not None else '-'}",
                    f"sensor_b={state.lock_sensor_b if state.lock_sensor_b is not None else '-'}",
                    f"last_rx_seq={state.comms.last_seq if state.comms.last_seq is not None else '-'}",
                ]
            )
        )
        widgets["btn_lock"].setEnabled(not bool(state.comms.stale))
        widgets["btn_unlock"].setEnabled(not bool(state.comms.stale))
        self._log_state_transition(axis_name, lock_text)

    def _resolve_feedback(self, axis: str | None = None) -> None:
        axes = (axis,) if axis else ("PAN", "TILT")
        now_ms = int(time.time() * 1000)
        for axis_name in axes:
            if axis_name not in ("PAN", "TILT"):
                continue
            pending = self._pending_feedback.get(axis_name)
            if not pending:
                continue
            state = self.model.pan if axis_name == "PAN" else self.model.tilt
            rx_ms = state.comms.last_rx_time_ms
            if rx_ms is None or int(rx_ms) < int(pending["sent_ms"]):
                continue
            actual = str(state.lock_state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
            expected = str(pending["expected"])
            action = str(pending["action"])
            if actual == expected:
                detail = f"{axis_name} {action} confirmed by telemetry"
                self._axis_widgets[axis_name]["feedback"].setText(detail)
                self._set_command_status(detail, tone="good")
                self.event_log.info(detail)
                self._pending_feedback.pop(axis_name, None)
                continue
            if (now_ms - int(pending["sent_ms"])) < 2500:
                continue
            detail = f"{axis_name} {action} mismatch: telemetry={actual}"
            self._axis_widgets[axis_name]["feedback"].setText(detail)
            self._set_command_status(detail, tone="error")
            self.event_log.error(f"LOCK TEST: {detail}")
            self._pending_feedback.pop(axis_name, None)

    def _log_state_transition(self, axis: str, state_text: str) -> None:
        if self._last_state_seen.get(axis) == state_text:
            return
        self._last_state_seen[axis] = state_text
        if state_text == "LOCKED":
            self.event_log.error(f"LOCK TEST: {axis} mechanically LOCKED")
        elif state_text == "INTERMEDIATE":
            self.event_log.warn(f"LOCK TEST: {axis} lock INTERMEDIATE")
        elif state_text == "UNLOCKED":
            self.event_log.info(f"LOCK TEST: {axis} mechanically UNLOCKED")

    def _set_tx_status(self) -> None:
        if not bool(self.cfg.command_tcp.enabled):
            self._set_label_tone(
                self._status_tx,
                "TX: DISABLED in config.ini [command_tcp].enabled=false",
                "error",
            )
            return
        dest = f"{self.cfg.command_tcp.lcu_ip}:{self.cfg.command_tcp.lcu_port}"
        self._set_label_tone(self._status_tx, f"TX: TCP command client enabled -> {dest}", "good")

    def _set_command_status(self, text: str, *, tone: str) -> None:
        self._set_label_tone(self._status_cmd, f"COMMAND: {text}", tone)

    def _set_label_tone(self, label: QLabel, text: str, tone: str) -> None:
        palette = {
            "good": ("#0b3b22", "#2ecc71"),
            "warn": ("#7c4a03", "#f1c40f"),
            "error": ("#4c1520", "#ff7b8a"),
            "neutral": ("#1f2937", "#cbd5e1"),
        }
        bg, fg = palette.get(tone, palette["neutral"])
        label.setText(text)
        label.setStyleSheet(
            f"background: {bg}; color: {fg}; border: 1px solid {fg}; border-radius: 8px; padding: 8px 10px;"
        )

    def _on_event_added(self, ev: Event) -> None:
        self._append_event(ev)

    def _append_event(self, ev: Event) -> None:
        colors = {
            "INFO": QColor("#dbeafe"),
            "WARN": QColor("#fef3c7"),
            "ERROR": QColor("#fecaca"),
        }
        self._events.setTextColor(colors.get(ev.level, QColor("#e5e7eb")))
        self._events.append(f"{ev.ts.strftime('%H:%M:%S')} {ev.level:<5} {ev.message}")

    def closeEvent(self, event) -> None:  # type: ignore[override]
        try:
            self.transport.stop()
        finally:
            super().closeEvent(event)


def run_lock_test_gui() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("WCS Lock Test GUI")

    base_dir = Path(__file__).resolve().parent
    defaults_path = base_dir / "config.ultra_conservative.in"
    cfg = AppConfig.load(
        str(base_dir / "config.ini"),
        defaults_path=str(defaults_path) if defaults_path.exists() else None,
    )
    configure_logging(cfg)
    event_log = get_event_log()
    structs = TelemetryStructs.load_from_file(str(base_dir / "multicast_telemetry_structs.json"))
    model = DriveStateModel(cfg, structs, event_log)
    command_builder = CommandBuilder(cfg, structs)
    transport = MulticastTransport(cfg, structs, event_log)

    transport.telemetry_received.connect(model.on_telemetry)
    transport.rx_link_state_changed.connect(model.on_link_state_changed)

    window = LockTestWindow(cfg, model, transport, command_builder)
    window.show()

    transport.start()

    heartbeat = QTimer()
    heartbeat.setInterval(100)
    heartbeat.setTimerType(Qt.TimerType.PreciseTimer)
    heartbeat.timeout.connect(model.tick)
    heartbeat.timeout.connect(window._schedule_refresh)
    heartbeat.start()

    rc = app.exec()
    heartbeat.stop()
    transport.stop()
    return rc


if __name__ == "__main__":
    raise SystemExit(run_lock_test_gui())
