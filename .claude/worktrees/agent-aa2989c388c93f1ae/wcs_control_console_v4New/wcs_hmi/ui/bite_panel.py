from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Tuple

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QGridLayout, QGroupBox, QLabel, QSizePolicy, QWidget

from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.telemetry.structs import TelemetryStructs


@dataclass(frozen=True)
class BiteRow:
    field: str
    label: str
    active_is_fault: bool = True


def _default_rows(structs: TelemetryStructs) -> List[BiteRow]:
    fields = set(structs.fault_status_fields())
    rows = [
        BiteRow("short_circuit", "Short Circuit"),
        BiteRow("system_ok", "System Healthy", active_is_fault=False),
        BiteRow("rated_current", "Rated Current Fault"),
        BiteRow("over_temp", "Over Temp Fault"),
        BiteRow("over_volt", "Over Volt Fault"),
        BiteRow("under_volt", "Under Volt Fault"),
        BiteRow("motion_error", "Motion Error"),
        BiteRow("drive_disable", "Drive Disable"),
        BiteRow("eeprom_error", "EEPROM Error"),
        BiteRow("commutation_err", "Commutation Error"),
        BiteRow("lock_rotor", "Rotor Lock Error"),
        BiteRow("emergency_err", "Emergency Error"),
        BiteRow("command_error", "Command Error"),
        BiteRow("motion_complete", "Motion Complete", active_is_fault=False),
    ]
    return [r for r in rows if r.field in fields]


class BitePanel(QGroupBox):
    def __init__(self, structs: TelemetryStructs) -> None:
        super().__init__("BITE / Fault Status")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumWidth(560)
        self._rows = _default_rows(structs)
        self._cells: Dict[Tuple[str, str], QLabel] = {}
        self._raw_pan = QLabel("")
        self._raw_tilt = QLabel("")
        self._raw_pan.setObjectName("mono")
        self._raw_tilt.setObjectName("mono")
        self._raw_pan.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._raw_tilt.setAlignment(Qt.AlignmentFlag.AlignCenter)
        raw_style = _cell_style("#111827", "#d1d5db", min_height=34)
        self._raw_pan.setStyleSheet(raw_style)
        self._raw_tilt.setStyleSheet(raw_style)

        grid = QGridLayout()
        grid.setContentsMargins(12, 16, 12, 12)
        grid.setHorizontalSpacing(18)
        grid.setVerticalSpacing(12)
        grid.setColumnStretch(0, 3)
        grid.setColumnStretch(1, 2)
        grid.setColumnStretch(2, 2)
        grid.addWidget(QLabel(""), 0, 0)
        grid.addWidget(_hdr("PAN"), 0, 1)
        grid.addWidget(_hdr("TILT"), 0, 2)

        r = 1
        for row in self._rows:
            label = QLabel(row.label)
            label.setMinimumWidth(210)
            label.setWordWrap(True)
            grid.addWidget(label, r, 0)
            for axis in ("PAN", "TILT"):
                cell = QLabel("-")
                cell.setMinimumWidth(132)
                cell.setMinimumHeight(34)
                cell.setStyleSheet(_cell_style("#1f2937", "#9ca3af", min_height=34))
                cell.setAlignment(Qt.AlignmentFlag.AlignCenter)
                self._cells[(axis, row.field)] = cell
                grid.addWidget(cell, r, 1 if axis == "PAN" else 2)
            r += 1

        grid.addWidget(QLabel("RAW CODE"), r, 0)
        grid.addWidget(self._raw_pan, r, 1)
        grid.addWidget(self._raw_tilt, r, 2)
        self.setLayout(grid)

    def update_from(self, pan: DriveState, tilt: DriveState) -> None:
        for axis, state in (("PAN", pan), ("TILT", tilt)):
            for row in self._rows:
                cell = self._cells[(axis, row.field)]
                if state.comms.stale:
                    cell.setText("NO TELEMETRY")
                    cell.setStyleSheet(_cell_style("#7c4a03", "#f1c40f", min_height=34))
                    continue

                v = int(state.faults.get(row.field, 0) or 0)
                is_error = (v != 0) if row.active_is_fault else (v == 0)
                if is_error:
                    cell.setText("ERROR")
                    cell.setStyleSheet(_cell_style("#4c1520", "#ffb4bf", min_height=34))
                else:
                    cell.setText("GOOD")
                    cell.setStyleSheet(_cell_style("#0b3b22", "#c5f7d4", min_height=34))

        self._raw_pan.setText(_fmt_raw(pan.fault_raw_code))
        self._raw_tilt.setText(_fmt_raw(tilt.fault_raw_code))


def _hdr(s: str) -> QLabel:
    lab = QLabel(s)
    lab.setObjectName("title")
    lab.setAlignment(Qt.AlignmentFlag.AlignCenter)
    return lab


def _fmt_raw(v: int | None) -> str:
    if v is None:
        return "-"
    return f"0x{int(v) & 0xFFFF:04X}"


def _cell_style(bg: str, fg: str, *, min_height: int = 0) -> str:
    return (
        f"background: {bg};"
        f"color: {fg};"
        "border: 1px solid #4b5563;"
        "border-radius: 7px;"
        "padding: 6px 12px;"
        "font-weight: 700;"
        f"min-height: {int(min_height)}px;"
    )

