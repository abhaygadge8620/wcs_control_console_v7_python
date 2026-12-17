from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QDialog, QGridLayout, QGroupBox, QLabel, QTextEdit, QVBoxLayout

from wcs_hmi.model.drive_state import DriveState


class DriveHealthDialog(QDialog):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Drive Health")
        self.setModal(False)
        self.resize(820, 520)

        root = QVBoxLayout()
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)
        grid.addWidget(self._build_axis_box("PAN"), 0, 0)
        grid.addWidget(self._build_axis_box("TILT"), 0, 1)
        root.addLayout(grid)

        self.setLayout(root)

    def _build_axis_box(self, axis: str) -> QGroupBox:
        box = QGroupBox(axis)
        layout = QGridLayout()
        layout.setHorizontalSpacing(10)
        layout.setVerticalSpacing(8)

        labels = (
            ("telemetry", "Telemetry"),
            ("drive_connected", "Drive"),
            ("enabled", "Enabled"),
            ("system_ok", "System OK"),
            ("dc_bus", "DC Bus"),
            ("motor_current", "Motor Current"),
            ("actual_deg", "Actual Deg"),
            ("angle_feedback", "Angle Feedback"),
            ("angle_feedback_register", "Angle Register"),
            ("fault_raw", "Fault Raw"),
        )

        for row, (key, title) in enumerate(labels):
            layout.addWidget(QLabel(title), row, 0, Qt.AlignmentFlag.AlignTop)
            value = QLabel("-")
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            value.setWordWrap(True)
            setattr(self, f"_{axis.lower()}_{key}", value)
            layout.addWidget(value, row, 1)

        layout.addWidget(QLabel("Active Faults"), len(labels), 0, Qt.AlignmentFlag.AlignTop)
        faults = QTextEdit()
        faults.setReadOnly(True)
        faults.setMinimumHeight(180)
        setattr(self, f"_{axis.lower()}_faults", faults)
        layout.addWidget(faults, len(labels), 1)

        box.setLayout(layout)
        return box

    def update_from(self, pan: DriveState, tilt: DriveState) -> None:
        self._update_axis("pan", pan)
        self._update_axis("tilt", tilt)

    def _update_axis(self, prefix: str, state: DriveState) -> None:
        getattr(self, f"_{prefix}_telemetry").setText("STALE" if state.comms.stale else "LIVE")
        getattr(self, f"_{prefix}_drive_connected").setText(_fmt_bool(state.drive_connected))
        getattr(self, f"_{prefix}_enabled").setText(_fmt_bool(state.enabled))
        getattr(self, f"_{prefix}_system_ok").setText(_fmt_system_ok(state))
        getattr(self, f"_{prefix}_dc_bus").setText(_fmt_float(state.dc_bus, " V"))
        getattr(self, f"_{prefix}_motor_current").setText(_fmt_float(state.motor_current, " A"))
        getattr(self, f"_{prefix}_actual_deg").setText(_fmt_float(state.actual_deg, " deg"))
        getattr(self, f"_{prefix}_angle_feedback").setText(_fmt_float(state.angle_feedback_deg, " deg"))
        getattr(self, f"_{prefix}_angle_feedback_register").setText(state.angle_feedback_register or "-")
        getattr(self, f"_{prefix}_fault_raw").setText(_fmt_fault_raw(state.fault_raw_code))
        getattr(self, f"_{prefix}_faults").setPlainText(_fmt_faults(state))


def _fmt_bool(value: bool | None) -> str:
    if value is None:
        return "-"
    return "YES" if bool(value) else "NO"


def _fmt_float(value: float | None, suffix: str = "") -> str:
    if value is None:
        return "-"
    return f"{float(value):.2f}{suffix}"


def _fmt_fault_raw(value: int | None) -> str:
    if value is None:
        return "-"
    return f"0x{int(value) & 0xFFFF:04X}"


def _fmt_system_ok(state: DriveState) -> str:
    healthy = state.system_healthy()
    if healthy is None:
        return "-"
    return "YES" if healthy else "NO"


def _fmt_faults(state: DriveState) -> str:
    faults = state.faults or {}
    active = []
    for key in sorted(faults.keys()):
        try:
            if int(faults.get(key) or 0) != 0 and key != "system_ok":
                active.append(key)
        except Exception:
            continue
    if not active:
        return "No active faults"
    return "\n".join(active)
