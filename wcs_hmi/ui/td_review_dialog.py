"""
@file       td_review_dialog.py
@brief      Modeless Accept/Reject popup for one Target Designator review.
@details    Created and updated on the GUI thread only (driven by TdManager signals).
            The dialog only reports the operator's choice with the review's
            session/review ids; the manager decides what (if anything) happens.
"""

from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QDialog, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from wcs_hmi.td.models import ReviewInfo
from wcs_hmi.ui.styles import build_stylesheet

TITLE = "TARGET DESIGNATOR — NEW TARGET"
DEG = "°"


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
        rows = (("pan", "PAN"), ("tilt", "TILT"))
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
        sol = review.candidate.solution
        if sol is not None:
            self._fields["pan"].setText(f"{sol.pan_deg:+.2f}{DEG}")
            self._fields["tilt"].setText(f"{sol.tilt_deg:+.2f}{DEG}")
        else:
            self._fields["pan"].setText("-")
            self._fields["tilt"].setText("-")
        self._btn_accept.setEnabled(bool(review.accept_allowed) and not self._answered)
        self._block_label.setText(
            "" if review.accept_allowed else f"ACCEPT disabled: {review.accept_block_reason or 'not allowed'}"
        )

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
        self.close()
