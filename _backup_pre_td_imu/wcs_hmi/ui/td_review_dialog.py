"""
@file       td_review_dialog.py
@brief      Modeless Accept/Reject popup for one Target Designator review.
@details    Created and updated on the GUI thread only (driven by TdManager signals).
            The dialog only reports the operator's choice with the review's
            session/review ids; the manager decides what (if anything) happens.
"""

from __future__ import annotations

import time
from datetime import datetime, timezone
from typing import Optional

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import QDialog, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from wcs_hmi.td.models import ReviewInfo
from wcs_hmi.ui.styles import build_stylesheet

TITLE = "TARGET DESIGNATOR — NEW TARGET"
DEG = "°"


def _fmt(value: Optional[float], fmt: str, unit: str = "") -> str:
    if value is None:
        return "-"
    return f"{format(float(value), fmt)}{unit}"


class TdReviewDialog(QDialog):
    accept_requested = pyqtSignal(int, int)  # session_id, review_id
    reject_requested = pyqtSignal(int, int)

    def __init__(self, cfg, review: ReviewInfo, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setModal(False)
        self.setWindowModality(Qt.WindowModality.NonModal)
        self.setWindowTitle(TITLE)
        self.setWindowFlags(
            Qt.WindowType.Dialog | Qt.WindowType.FramelessWindowHint | Qt.WindowType.WindowStaysOnTopHint
        )
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose, True)
        try:
            self.setStyleSheet(build_stylesheet(cfg))
        except Exception:
            pass
        self._review = review
        self._answered = False

        title = QLabel(TITLE)
        title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        title.setStyleSheet("font-weight: bold; font-size: 14pt;")
        self._fields: dict[str, QLabel] = {}
        grid = QGridLayout()
        grid.setHorizontalSpacing(18)
        grid.setVerticalSpacing(6)
        rows = (
            ("target_id", "Target ID"),
            ("source", "Source"),
            ("timestamp", "Timestamp (UTC)"),
            ("age", "Data age"),
            ("quality", "Quality"),
            ("ctype", "Coordinate type"),
            ("position", "Reported position"),
            ("local", "Local (from mount)"),
            ("pan", "PAN command"),
            ("tilt", "TILT command"),
            ("distance", "Distance"),
            ("notes", "Notes"),
        )
        for row, (key, label) in enumerate(rows):
            name = QLabel(label + ":")
            value = QLabel("-")
            value.setWordWrap(True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(name, row, 0, alignment=Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop)
            grid.addWidget(value, row, 1)
            self._fields[key] = value
        self._block_label = QLabel("")
        self._block_label.setWordWrap(True)
        self._block_label.setStyleSheet("color: #ff5252; font-weight: bold;")

        self._btn_accept = QPushButton("ACCEPT")
        self._btn_reject = QPushButton("REJECT")
        self._btn_reject.setObjectName("danger")
        for btn in (self._btn_accept, self._btn_reject):
            btn.setMinimumHeight(56)
            btn.setMinimumWidth(180)
        self._btn_accept.clicked.connect(self._on_accept)
        self._btn_reject.clicked.connect(self._on_reject)
        buttons = QHBoxLayout()
        buttons.addStretch(1)
        buttons.addWidget(self._btn_accept)
        buttons.addSpacing(24)
        buttons.addWidget(self._btn_reject)
        buttons.addStretch(1)

        lay = QVBoxLayout()
        lay.setContentsMargins(18, 18, 18, 18)
        lay.setSpacing(12)
        lay.addWidget(title)
        lay.addLayout(grid)
        lay.addWidget(self._block_label)
        lay.addLayout(buttons)
        self.setLayout(lay)
        self.setMinimumWidth(560)

        self._age_timer = QTimer(self)
        self._age_timer.setInterval(250)
        self._age_timer.timeout.connect(self._refresh_age)
        self._age_timer.start()
        self.update_review(review)

    @property
    def session_id(self) -> int:
        return self._review.session_id

    @property
    def review_id(self) -> int:
        return self._review.review_id

    def update_review(self, review: ReviewInfo) -> None:
        if review.session_id != self._review.session_id or review.review_id != self._review.review_id:
            return
        self._review = review
        cand = review.candidate
        rec = cand.record
        sol = cand.solution
        f = self._fields
        f["target_id"].setText(rec.target_id)
        f["source"].setText(rec.source_id or "-")
        f["timestamp"].setText(
            datetime.fromtimestamp(rec.timestamp, timezone.utc).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        )
        f["quality"].setText(_fmt(rec.quality, "g"))
        f["ctype"].setText(rec.coordinate_type.value)
        if rec.coordinate_type.is_geographic:
            pos = f"lat {_fmt(rec.latitude, '.6f')}  lon {_fmt(rec.longitude, '.6f')}"
            if rec.elevation_height_m is not None:
                pos += f"  elevation {_fmt(rec.elevation_height_m, '.1f', ' m')} ({rec.elevation_meaning})"
            if rec.altitude_m is not None:
                pos += f"  alt {_fmt(rec.altitude_m, '.1f', ' m')} (WGS84 HAE)"
        else:
            pos = f"range {_fmt(rec.range_m, '.1f', ' m')}  bearing {_fmt(rec.bearing_deg, '.2f', DEG)}"
            if rec.elevation_deg is not None:
                pos += f"  elevation angle {_fmt(rec.elevation_deg, '.2f', DEG)}"
        f["position"].setText(pos)
        if sol is not None:
            f["local"].setText(
                f"bearing {sol.bearing_deg:.2f}{DEG}  elev angle {_fmt(sol.elevation_deg, '.2f', DEG)}  "
                f"slant {_fmt(sol.range_m, '.1f', ' m')}  horizontal {_fmt(sol.horizontal_m, '.1f', ' m')}  "
                f"local height {_fmt(sol.up_m, '.1f', ' m')}  [origin {sol.origin_label}]"
            )
            f["pan"].setText(f"{sol.pan_deg:+.2f}{DEG}")
            f["tilt"].setText(f"{sol.tilt_deg:+.2f}{DEG}" + ("  (tilt assumed)" if sol.tilt_assumed else ""))
            f["notes"].setText("; ".join(sol.notes) or "-")
        else:
            for key in ("local", "pan", "tilt"):
                f[key].setText("-")
            f["notes"].setText(cand.reason or "-")
        if cand.distance_value is not None:
            f["distance"].setText(f"{cand.distance_value:.2f}  [{cand.distance_label}]")
        else:
            f["distance"].setText("-")
        self._btn_accept.setEnabled(bool(review.accept_allowed) and not self._answered)
        self._block_label.setText(
            "" if review.accept_allowed else f"ACCEPT disabled: {review.accept_block_reason or 'not allowed'}"
        )
        self._refresh_age()

    def _refresh_age(self) -> None:
        age = time.time() - float(self._review.candidate.record.timestamp)
        self._fields["age"].setText(f"{age:.1f} s")

    def _on_accept(self) -> None:
        if self._answered:
            return
        self._answered = True
        self._btn_accept.setEnabled(False)
        self._btn_reject.setEnabled(False)
        self.accept_requested.emit(self._review.session_id, self._review.review_id)

    def _on_reject(self) -> None:
        if self._answered:
            return
        self._answered = True
        self._btn_accept.setEnabled(False)
        self._btn_reject.setEnabled(False)
        self.reject_requested.emit(self._review.session_id, self._review.review_id)

    def close_review(self) -> None:
        self._age_timer.stop()
        self.close()
