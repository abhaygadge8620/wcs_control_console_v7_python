from __future__ import annotations

import json
import socket
import statistics
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Optional

from PyQt6.QtCore import QTimer, Qt, pyqtSignal
from PyQt6.QtGui import QColor
from PyQt6.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig  # noqa: E402


class TrackerTelemetryListener(QFrame):
    payload_received = pyqtSignal(object, float, tuple)
    connection_changed = pyqtSignal(bool, str)

    def __init__(self, cfg: AppConfig) -> None:
        super().__init__()
        self._cfg = cfg
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock: Optional[socket.socket] = None
        self._last_rx_wallclock_ms: Optional[int] = None

    def start(self) -> None:
        self._stop.clear()
        self._setup_socket()
        self._thread = threading.Thread(target=self._rx_loop, name="tracker-telemetry-viewer", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None

    def _setup_socket(self) -> None:
        if self._sock is not None:
            return
        section = self._cfg.tracker_telemetry
        iface = str(section.iface).strip() or str(self._cfg.transport.iface).strip()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(section.loopback) else 0)
        except OSError:
            pass
        try:
            sock.bind((str(section.group_addr), int(section.port)))
        except OSError:
            sock.bind(("", int(section.port)))
        group = socket.inet_aton(str(section.group_addr))
        if iface:
            mreq = group + socket.inet_aton(iface)
        else:
            mreq = group + struct.pack("=I", socket.INADDR_ANY)
        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        except OSError:
            fallback = group + struct.pack("=I", socket.INADDR_ANY)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, fallback)
        sock.settimeout(0.25)
        self._sock = sock

    def _set_connected(self, connected: bool, description: str) -> None:
        self.connection_changed.emit(connected, description)

    def _rx_loop(self) -> None:
        assert self._sock is not None
        section = self._cfg.tracker_telemetry
        description = f"{section.group_addr}:{section.port}"
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(65535)
            except socket.timeout:
                last = self._last_rx_wallclock_ms
                if last is None:
                    self._set_connected(False, f"WAITING {description}")
                else:
                    age_ms = int(time.time() * 1000) - int(last)
                    if age_ms > int(section.staleness_ms):
                        self._set_connected(False, f"STALE {description} age={age_ms}ms")
                    else:
                        self._set_connected(True, f"LIVE {description} age={age_ms}ms")
                continue
            except OSError:
                if not self._stop.is_set():
                    self._set_connected(False, f"ERROR {description}")
                break

            rx_time = time.time()
            self._last_rx_wallclock_ms = int(rx_time * 1000)
            self._set_connected(True, f"LIVE {description} age=0ms")
            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            if not isinstance(payload, dict):
                continue
            if str(payload.get("type") or "").strip() != "tracker_telemetry":
                continue
            self.payload_received.emit(payload, rx_time, addr)


class TrackerTelemetryViewer(QMainWindow):
    def __init__(self, cfg: AppConfig) -> None:
        super().__init__()
        self._cfg = cfg
        self._listener = TrackerTelemetryListener(cfg)
        self._listener.payload_received.connect(self._on_payload_received)
        self._listener.connection_changed.connect(self._on_connection_changed)

        self._packet_count = 0
        self._valid_count = 0
        self._invalid_count = 0
        self._last_rx_time: Optional[float] = None
        self._last_interval_ms: Optional[float] = None
        self._intervals_ms: deque[float] = deque(maxlen=120)
        self._last_payload: dict[str, Any] = {}
        self._last_addr: Optional[tuple] = None

        self.setWindowTitle("Tracker Telemetry Viewer")
        self.resize(1200, 860)

        self._status = QLabel("WAITING")
        self._source = QLabel("-")
        self._packets = QLabel("0")
        self._validity = QLabel("valid=0 invalid=0")
        self._cadence_now = QLabel("-")
        self._cadence_avg = QLabel("-")
        self._fps = QLabel("-")
        self._age = QLabel("-")
        self._state = QLabel("-")
        self._reason = QLabel("-")
        self._offsets = QLabel("-")

        for label in (
            self._status,
            self._source,
            self._packets,
            self._validity,
            self._cadence_now,
            self._cadence_avg,
            self._fps,
            self._age,
            self._state,
            self._reason,
            self._offsets,
        ):
            label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)

        self._field_table = QTableWidget(0, 2)
        self._field_table.setHorizontalHeaderLabels(["Field", "Value"])
        self._field_table.verticalHeader().setVisible(False)
        self._field_table.setAlternatingRowColors(True)
        self._field_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self._field_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self._field_table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self._field_table.horizontalHeader().setStretchLastSection(True)
        self._field_table.setSortingEnabled(False)

        self._json_view = QPlainTextEdit()
        self._json_view.setReadOnly(True)
        self._json_view.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)

        summary_box = QGroupBox("Live Summary")
        summary_layout = QGridLayout()
        summary_layout.addWidget(QLabel("Connection"), 0, 0)
        summary_layout.addWidget(self._status, 0, 1)
        summary_layout.addWidget(QLabel("Source"), 0, 2)
        summary_layout.addWidget(self._source, 0, 3)
        summary_layout.addWidget(QLabel("Packets"), 1, 0)
        summary_layout.addWidget(self._packets, 1, 1)
        summary_layout.addWidget(QLabel("Validity"), 1, 2)
        summary_layout.addWidget(self._validity, 1, 3)
        summary_layout.addWidget(QLabel("Cadence now"), 2, 0)
        summary_layout.addWidget(self._cadence_now, 2, 1)
        summary_layout.addWidget(QLabel("Cadence avg"), 2, 2)
        summary_layout.addWidget(self._cadence_avg, 2, 3)
        summary_layout.addWidget(QLabel("Derived fps"), 3, 0)
        summary_layout.addWidget(self._fps, 3, 1)
        summary_layout.addWidget(QLabel("Last packet age"), 3, 2)
        summary_layout.addWidget(self._age, 3, 3)
        summary_layout.addWidget(QLabel("Tracker state"), 4, 0)
        summary_layout.addWidget(self._state, 4, 1)
        summary_layout.addWidget(QLabel("Rejected reason"), 4, 2)
        summary_layout.addWidget(self._reason, 4, 3)
        summary_layout.addWidget(QLabel("Offsets"), 5, 0)
        summary_layout.addWidget(self._offsets, 5, 1, 1, 3)
        summary_box.setLayout(summary_layout)

        table_box = QGroupBox("All Tracker Fields")
        table_layout = QVBoxLayout()
        table_layout.addWidget(self._field_table)
        table_box.setLayout(table_layout)

        json_box = QGroupBox("Raw JSON")
        json_layout = QVBoxLayout()
        json_layout.addWidget(self._json_view)
        json_box.setLayout(json_layout)

        splitter = QSplitter(Qt.Orientation.Vertical)
        splitter.addWidget(table_box)
        splitter.addWidget(json_box)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)

        central = QWidget()
        root = QVBoxLayout()
        root.addWidget(summary_box)
        root.addWidget(splitter, 1)
        central.setLayout(root)
        self.setCentralWidget(central)

        self._age_timer = QTimer(self)
        self._age_timer.setInterval(200)
        self._age_timer.timeout.connect(self._refresh_age)
        self._age_timer.start()

        self._listener.start()

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self._listener.stop()
        super().closeEvent(event)

    def _set_label_tone(self, label: QLabel, text: str, tone: str) -> None:
        palette = {
            "good": "#1f7a1f",
            "warn": "#9a6700",
            "bad": "#b42318",
            "neutral": "#344054",
        }
        color = palette.get(tone, palette["neutral"])
        label.setText(text)
        label.setStyleSheet(f"color: {color}; font-weight: 600;")

    def _on_connection_changed(self, connected: bool, description: str) -> None:
        tone = "good" if connected else "bad"
        self._set_label_tone(self._status, description, tone)

    def _on_payload_received(self, payload: dict[str, Any], rx_time: float, addr: tuple) -> None:
        self._packet_count += 1
        self._last_payload = dict(payload)
        self._last_addr = addr

        tracker_valid = payload.get("tracker_valid") is True
        if tracker_valid:
            self._valid_count += 1
        else:
            self._invalid_count += 1

        if self._last_rx_time is not None:
            self._last_interval_ms = max(0.0, (rx_time - self._last_rx_time) * 1000.0)
            self._intervals_ms.append(self._last_interval_ms)
        self._last_rx_time = rx_time

        self._source.setText(f"{addr[0]}:{addr[1]}")
        self._packets.setText(str(self._packet_count))
        self._validity.setText(f"valid={self._valid_count} invalid={self._invalid_count}")
        self._state.setText(str(payload.get('tracker_state') or payload.get('tracker_status') or "-"))
        self._reason.setText(str(payload.get("measurement_rejected_reason") or "-"))
        self._offsets.setText(
            "pan={0} tilt={1} raw_pan={2} raw_tilt={3}".format(
                self._fmt_value(payload.get("tracker_pan_offset_deg")),
                self._fmt_value(payload.get("tracker_tilt_offset_deg")),
                self._fmt_value(payload.get("raw_pan_error_deg")),
                self._fmt_value(payload.get("raw_tilt_error_deg")),
            )
        )

        if self._last_interval_ms is not None:
            self._cadence_now.setText(f"{self._last_interval_ms:.2f} ms")
        if self._intervals_ms:
            avg_ms = statistics.mean(self._intervals_ms)
            self._cadence_avg.setText(f"{avg_ms:.2f} ms")
            if avg_ms > 0.0:
                self._fps.setText(f"{1000.0 / avg_ms:.2f} Hz")

        self._update_field_table(payload)
        self._json_view.setPlainText(json.dumps(payload, indent=2, sort_keys=True))
        self._refresh_age()

        validity_tone = "good" if tracker_valid else "bad"
        state_text = str(payload.get("tracker_state") or payload.get("tracker_status") or "-")
        self._set_label_tone(self._state, state_text, validity_tone)
        self._set_label_tone(self._reason, str(payload.get("measurement_rejected_reason") or "-"), validity_tone)

    def _refresh_age(self) -> None:
        if self._last_rx_time is None:
            self._age.setText("-")
            return
        age_ms = max(0.0, (time.time() - self._last_rx_time) * 1000.0)
        self._age.setText(f"{age_ms:.0f} ms")

    def _update_field_table(self, payload: dict[str, Any]) -> None:
        items = sorted(payload.items(), key=lambda item: str(item[0]))
        self._field_table.setRowCount(len(items))
        for row, (key, value) in enumerate(items):
            key_item = QTableWidgetItem(str(key))
            value_item = QTableWidgetItem(self._fmt_value(value))
            if key == "tracker_valid":
                valid = value is True
                color = QColor("#ecfdf3" if valid else "#fef3f2")
                key_item.setBackground(color)
                value_item.setBackground(color)
            self._field_table.setItem(row, 0, key_item)
            self._field_table.setItem(row, 1, value_item)
        self._field_table.resizeColumnToContents(0)

    def _fmt_value(self, value: Any) -> str:
        if value is None:
            return "-"
        if isinstance(value, float):
            return f"{value:.6f}"
        if isinstance(value, (list, dict)):
            return json.dumps(value, sort_keys=True)
        return str(value)


def main() -> int:
    app = QApplication(sys.argv)
    cfg = AppConfig.load(str(REPO_ROOT / "config.ini"))
    window = TrackerTelemetryViewer(cfg)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
