from __future__ import annotations

import sys
import time
from pathlib import Path

from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from modules.multicast_telemetry import MulticastTelemetryReceiver
from modules.panel_io import PanelIoController


CONFIG_PATH = Path(__file__).resolve().parent / "config.ini"
REFRESH_INTERVAL_MS = 100


def _format_age_ms(updated_ms: float) -> str:
    if not updated_ms:
        return "n/a"
    age_ms = max(0.0, (time.time() * 1000.0) - float(updated_ms))
    return f"{age_ms:.0f} ms"


def _camera_name_from_id(camera_id: int) -> str:
    if int(camera_id) == 1:
        return "THERMAL"
    if int(camera_id) == 2:
        return "LOW_LIGHT"
    if int(camera_id) == 3:
        return "DAY"
    return f"UNKNOWN ({camera_id})"


class ValueGrid(QGroupBox):
    def __init__(self, title: str, fields: list[tuple[str, str]], parent: QWidget | None = None) -> None:
        super().__init__(title, parent)
        self._labels: dict[str, QLabel] = {}

        layout = QGridLayout()
        layout.setColumnStretch(1, 1)
        row = 0
        for key, label_text in fields:
            label = QLabel(label_text)
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextSelectableByMouse)
            value.setFont(QFont("Consolas", 10))
            layout.addWidget(label, row, 0)
            layout.addWidget(value, row, 1)
            self._labels[key] = value
            row += 1
        self.setLayout(layout)

    def set_value(self, key: str, value: object) -> None:
        widget = self._labels.get(key)
        if widget is not None:
            widget.setText(str(value))


class TelemetryDebugWindow(QMainWindow):
    def __init__(self, config_path: Path) -> None:
        super().__init__()
        self.setWindowTitle("Telemetry Debug")
        self.resize(1380, 900)

        self._telemetry = MulticastTelemetryReceiver(config_path=config_path, axis_tilt=1, axis_pan=2)
        self._panel = PanelIoController()
        self._telemetry.start()
        self._panel.start()

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        top_row = QHBoxLayout()
        root.addLayout(top_row, stretch=0)

        self.drive_grid = ValueGrid(
            "Drive Telemetry",
            [
                ("pan_deg", "Pan Deg"),
                ("tilt_deg", "Tilt Deg"),
                ("updated_ms", "Last Update Age"),
            ],
        )
        top_row.addWidget(self.drive_grid)

        self.tracker_grid = ValueGrid(
            "Tracker Telemetry",
            [
                ("active", "Active"),
                ("track_cam_id", "Track Cam ID"),
                ("track_cam_name", "Track Cam Name"),
                ("tracker_ret", "Tracker Ret"),
                ("tracker_box", "Tracker Box"),
                ("updated_ms", "Last Update Age"),
            ],
        )
        top_row.addWidget(self.tracker_grid)

        self.camera_grid = ValueGrid(
            "Camera Telemetry",
            [
                ("lrf_range_m", "LRF Range"),
                ("thermal", "Thermal"),
                ("low_light", "Low Light"),
                ("day", "Day"),
            ],
        )
        top_row.addWidget(self.camera_grid)

        bottom_row = QHBoxLayout()
        root.addLayout(bottom_row, stretch=1)

        self.drive_state_text = self._make_text_box("Drive State Mirror")
        bottom_row.addWidget(self.drive_state_text)

        self.panel_text = self._make_text_box("Panel Snapshot")
        bottom_row.addWidget(self.panel_text)

        self.raw_text = self._make_text_box("Raw Tracker Snapshot")
        bottom_row.addWidget(self.raw_text)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh_view)
        self._timer.start(REFRESH_INTERVAL_MS)
        self.refresh_view()

    def _make_text_box(self, title: str) -> QGroupBox:
        box = QGroupBox(title)
        layout = QVBoxLayout(box)
        text = QPlainTextEdit()
        text.setReadOnly(True)
        text.setLineWrapMode(QPlainTextEdit.NoWrap)
        text.setFont(QFont("Consolas", 10))
        text.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout.addWidget(text)
        box.text_widget = text  # type: ignore[attr-defined]
        return box

    def refresh_view(self) -> None:
        snapshot = self._telemetry.get_snapshot()
        tracker = self._telemetry.get_tracker_snapshot()
        drive_state = self._telemetry.get_drive_axis_states()
        panel = self._panel.snapshot()

        self.drive_grid.set_value("pan_deg", f"{snapshot.pan_deg:.3f}")
        self.drive_grid.set_value("tilt_deg", f"{snapshot.tilt_deg:.3f}")
        self.drive_grid.set_value("updated_ms", _format_age_ms(snapshot.updated_ms))

        self.tracker_grid.set_value("active", tracker.active)
        self.tracker_grid.set_value("track_cam_id", tracker.track_cam_id)
        self.tracker_grid.set_value("track_cam_name", _camera_name_from_id(tracker.track_cam_id))
        self.tracker_grid.set_value("tracker_ret", f"({tracker.tracker_ret_x}, {tracker.tracker_ret_y})")
        self.tracker_grid.set_value("tracker_box", f"{tracker.tracker_bb_w} x {tracker.tracker_bb_h}")
        self.tracker_grid.set_value("updated_ms", _format_age_ms(tracker.updated_ms))

        self.camera_grid.set_value(
            "lrf_range_m",
            f"{tracker.lrf_range_m:.1f} m" if tracker.lrf_range_m > 0 else "-",
        )
        self.camera_grid.set_value(
            "thermal",
            f"ret=({tracker.thermal_ret_x}, {tracker.thermal_ret_y})  hfov={tracker.thermal_fov_deg:.3f}",
        )
        self.camera_grid.set_value(
            "low_light",
            f"ret=({tracker.low_light_ret_x}, {tracker.low_light_ret_y})  hfov={tracker.low_light_fov_deg:.3f}",
        )
        self.camera_grid.set_value(
            "day",
            f"ret=({tracker.day_ret_x}, {tracker.day_ret_y})  hfov={tracker.day_fov_deg:.3f}",
        )

        self.drive_state_text.text_widget.setPlainText(  # type: ignore[attr-defined]
            "\n".join(
                [
                    "pan:",
                    f"  {drive_state.get('pan', {})}",
                    "",
                    "tilt:",
                    f"  {drive_state.get('tilt', {})}",
                ]
            )
        )

        panel_lines = [
            f"connected: {panel.connected}",
            f"description: {panel.description}",
            f"last_rx_time_ms: {panel.last_rx_time_ms}",
            "",
            "inputs_by_id:",
        ]
        for panel_id in sorted(panel.inputs_by_id):
            state = panel.inputs_by_id[panel_id]
            panel_lines.append(f"  {panel_id}: {state.name}={state.value}")
        self.panel_text.text_widget.setPlainText("\n".join(panel_lines))  # type: ignore[attr-defined]

        raw_lines = [
            f"active={tracker.active}",
            f"track_cam_id={tracker.track_cam_id}",
            f"tracker_ret_x={tracker.tracker_ret_x}",
            f"tracker_ret_y={tracker.tracker_ret_y}",
            f"tracker_bb_w={tracker.tracker_bb_w}",
            f"tracker_bb_h={tracker.tracker_bb_h}",
            f"thermal_ret_x={tracker.thermal_ret_x}",
            f"thermal_ret_y={tracker.thermal_ret_y}",
            f"thermal_fov_deg={tracker.thermal_fov_deg}",
            f"low_light_ret_x={tracker.low_light_ret_x}",
            f"low_light_ret_y={tracker.low_light_ret_y}",
            f"low_light_fov_deg={tracker.low_light_fov_deg}",
            f"day_ret_x={tracker.day_ret_x}",
            f"day_ret_y={tracker.day_ret_y}",
            f"day_fov_deg={tracker.day_fov_deg}",
            f"lrf_range_m={tracker.lrf_range_m}",
            f"updated_ms={tracker.updated_ms}",
        ]
        self.raw_text.text_widget.setPlainText("\n".join(raw_lines))  # type: ignore[attr-defined]

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self._timer.stop()
        self._panel.stop()
        self._telemetry.stop()
        super().closeEvent(event)


def main() -> int:
    config_path = CONFIG_PATH
    if len(sys.argv) > 1:
        config_path = Path(sys.argv[1]).resolve()

    app = QApplication(sys.argv)
    window = TelemetryDebugWindow(config_path=config_path)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
