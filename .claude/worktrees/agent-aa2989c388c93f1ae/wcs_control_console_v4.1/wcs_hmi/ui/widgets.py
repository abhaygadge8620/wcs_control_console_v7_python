from __future__ import annotations

from collections import deque
import time

import math

from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PyQt6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QSizePolicy, QWidget


class LedIndicator(QWidget):
    def __init__(self, diameter: int = 18) -> None:
        super().__init__()
        self._on = False
        self._color_on = QColor("#2ecc71")
        self._color_off = QColor("#374151")
        self._diameter = diameter
        self.setFixedSize(diameter + 4, diameter + 4)

    def set_on(self, on: bool, color_on: str | None = None) -> None:
        self._on = bool(on)
        if color_on:
            self._color_on = QColor(color_on)
        self.update()

    def paintEvent(self, _evt) -> None:  # type: ignore[override]
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        color = self._color_on if self._on else self._color_off
        pen = QPen(QColor("#0b0f14"))
        pen.setWidth(2)
        p.setPen(pen)
        p.setBrush(color)
        d = self._diameter
        p.drawEllipse(2, 2, d, d)


class StatusBadge(QWidget):
    def __init__(self, text: str, diameter: int = 22) -> None:
        super().__init__()
        self._text = str(text)
        self._diameter = int(diameter)
        self._bg = QColor("#374151")
        self._fg = QColor("#f2f4f7")
        self.setFixedSize(self._diameter + 4, self._diameter + 4)
        self.setToolTipDuration(8000)

    def set_state(self, bg: str, fg: str | None = None, tooltip: str | None = None) -> None:
        self._bg = QColor(bg)
        if fg is not None:
            self._fg = QColor(fg)
        if tooltip is not None:
            self.setToolTip(tooltip)
        self.update()

    def set_text(self, text: str) -> None:
        self._text = str(text)
        self.update()

    def paintEvent(self, _evt) -> None:  # type: ignore[override]
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

        pen = QPen(QColor("#0b0f14"))
        pen.setWidth(2)
        p.setPen(pen)
        p.setBrush(self._bg)
        d = self._diameter
        p.drawEllipse(2, 2, d, d)

        f = QFont(self.font())
        f.setBold(True)
        f.setPointSize(max(7, int(self.font().pointSize() - 1)))
        p.setFont(f)
        p.setPen(QPen(self._fg))
        p.drawText(2, 2, d, d, int(Qt.AlignmentFlag.AlignCenter), self._text)


class StatusField(QWidget):
    def __init__(self, title: str, width: int = 240) -> None:
        super().__init__()
        self.setObjectName("status_field")
        self.setFixedWidth(int(width))
        self.setMinimumHeight(44)

        lay = QHBoxLayout()
        lay.setContentsMargins(10, 6, 10, 6)
        lay.setSpacing(10)

        self._title = QLabel(str(title).upper())
        self._title.setObjectName("status_field_title")
        self._value = QLabel("-")
        self._value.setObjectName("status_field_value")
        self._value.setAlignment(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft)

        lay.addWidget(self._title, 0)
        lay.addWidget(self._value, 1)
        self.setLayout(lay)
        self.set_status("-", tone="neutral")

    def set_status(self, text: str, tone: str = "neutral", tooltip: str | None = None) -> None:
        palette = {
            "good": ("#0b3b22", "#2ecc71"),
            "error": ("#4c1520", "#ff7b8a"),
            "neutral": ("#1f2937", "#9ca3af"),
        }
        bg, fg = palette.get(str(tone), palette["neutral"])
        self._value.setText(str(text or "-"))
        self._value.setStyleSheet(
            f"background: {bg}; color: {fg}; border: 1px solid {fg}; border-radius: 7px; padding: 4px 10px;"
        )
        self.setToolTip(str(tooltip if tooltip is not None else text or "-"))


class BearingGauge(QWidget):
    def __init__(self, axis_label: str) -> None:
        super().__init__()
        self.setObjectName("bearing_gauge")
        self.setMinimumSize(320, 320)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._axis_label = str(axis_label).upper().strip()
        self._commanded_deg: float | None = None
        self._actual_deg: float | None = None
        self._tracker_deg: float | None = None
        self._feedback_velocity_deg_s: float | None = None
        self._feedback_accel_deg_s2: float | None = None
        self._min_deg: float = -180.0
        self._max_deg: float = 180.0
        self._connected = False
        self._limit_min_active = False
        self._limit_max_active = False
        self._joystick_raw = 0.0
        self._joystick_filtered = 0.0
        self._joystick_deadband = 0.0
        self._lock_state_text = "UNKNOWN"
        self._lock_state_valid = False
        self._lock_sensor_a: int | None = None
        self._lock_sensor_b: int | None = None
        self._tooltip_lock_text = ""
        self._tooltip_joystick_text = ""

    def set_range(self, min_deg: float, max_deg: float) -> None:
        self._min_deg = float(min_deg)
        self._max_deg = float(max_deg)
        self.update()

    def set_angles(self, commanded_deg: float | None, actual_deg: float | None) -> None:
        self._commanded_deg = 0.0 if commanded_deg is None else float(commanded_deg)
        self._actual_deg = 0.0 if actual_deg is None else float(actual_deg)
        self.update()

    def set_tracker_angle(self, tracker_deg: float | None) -> None:
        self._tracker_deg = None if tracker_deg is None else float(tracker_deg)
        self.update()

    def set_motion_feedback(self, velocity_deg_s: float | None, accel_deg_s2: float | None) -> None:
        self._feedback_velocity_deg_s = None if velocity_deg_s is None else float(velocity_deg_s)
        self._feedback_accel_deg_s2 = None if accel_deg_s2 is None else float(accel_deg_s2)
        self.update()

    def set_connected(self, connected: bool, state_text: str = "") -> None:
        self._connected = bool(connected)
        self.update()

    def set_limit_switches(self, limit_min: bool | None, limit_max: bool | None) -> None:
        self._limit_min_active = bool(limit_min)
        self._limit_max_active = bool(limit_max)
        self.update()

    def set_lock_status(
        self,
        state_text: str,
        valid: bool,
        *,
        sensor_a: int | None = None,
        sensor_b: int | None = None,
    ) -> None:
        self._lock_state_text = str(state_text or "UNKNOWN").upper().strip() or "UNKNOWN"
        self._lock_state_valid = bool(valid)
        self._lock_sensor_a = sensor_a
        self._lock_sensor_b = sensor_b
        tooltip_lines = [
            f"{self._axis_label} lock",
            f"state={self._lock_state_text}",
            f"valid={'YES' if self._lock_state_valid else 'NO'}",
        ]
        if sensor_a is not None or sensor_b is not None:
            tooltip_lines.append(f"sensor_a={sensor_a if sensor_a is not None else '-'}")
            tooltip_lines.append(f"sensor_b={sensor_b if sensor_b is not None else '-'}")
        self._tooltip_lock_text = "\n".join(tooltip_lines)
        self._sync_tooltip()
        self.update()

    def set_joystick_state(self, raw_value: float, filtered_value: float, deadband: float) -> None:
        self._joystick_raw = max(-1.0, min(1.0, float(raw_value)))
        self._joystick_filtered = max(-1.0, min(1.0, float(filtered_value)))
        self._joystick_deadband = max(0.0, min(0.95, float(deadband)))
        active = 0.0
        if abs(self._joystick_raw) > self._joystick_deadband and self._joystick_deadband < 1.0:
            active = (abs(self._joystick_raw) - self._joystick_deadband) / max(1e-6, 1.0 - self._joystick_deadband)
        self._tooltip_joystick_text = (
            f"{self._axis_label} joystick\n"
            f"raw={self._joystick_raw:+.2f}\n"
            f"effective={self._joystick_filtered:+.2f}\n"
            f"deadband={self._joystick_deadband:.2f}\n"
            f"active={active * 100.0:.0f}%"
        )
        self._sync_tooltip()
        self.update()

    def _sync_tooltip(self) -> None:
        parts = [part for part in (self._tooltip_lock_text, self._tooltip_joystick_text) if part]
        self.setToolTip("\n\n".join(parts))

    def paintEvent(self, _evt) -> None:  # type: ignore[override]
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

        rect = self.rect().adjusted(10, 10, -10, -10)
        p.fillRect(rect, QColor("#091018"))

        border_pen = QPen(QColor("#203244"))
        border_pen.setWidth(2)
        p.setPen(border_pen)
        p.drawRect(QRectF(rect))

        cx = rect.center().x()
        cy = rect.top() + rect.height() * 0.50
        radius = min(rect.width(), rect.height()) * 0.40
        dial_rect = QRectF(cx - radius, cy - radius, radius * 2.0, radius * 2.0)

        p.setPen(QPen(QColor("#0d1722"), 18))
        p.drawEllipse(dial_rect)
        p.setPen(QPen(QColor("#162330"), 2))
        p.setBrush(QColor("#0b0f14"))
        p.drawEllipse(dial_rect)

        start_deg = self._min_deg
        end_deg = self._max_deg
        self._draw_ticks(p, cx, cy, radius, start_deg, end_deg)
        self._draw_endpoint_labels(p, cx, cy, radius, start_deg, end_deg)

        p.setBrush(QColor("#111827"))
        p.setPen(QPen(QColor("#d6dde6"), 1.2))
        p.drawEllipse(QPointF(cx, cy), 4.0, 4.0)

        self._draw_labels(p, rect, cx, cy, radius)
        if self._commanded_deg is not None:
            self._draw_bearing_line(p, cx, cy, radius, self._commanded_deg, "#f8fafc", 3.2)
        if self._actual_deg is not None:
            self._draw_actual_marker(p, cx, cy, radius, self._actual_deg)
        self._draw_joystick_meter(p, rect, cx, cy, radius)
        self._draw_lock_badge(p, rect)

    def _draw_ticks(
        self,
        p: QPainter,
        cx: float,
        cy: float,
        radius: float,
        start_deg: float,
        end_deg: float,
    ) -> None:
        tick = start_deg
        end = end_deg + (0.001 if end_deg >= start_deg else -0.001)
        step = 1.0 if end_deg >= start_deg else -1.0
        while (step > 0 and tick <= end) or (step < 0 and tick >= end):
            disp_tick = self._display_deg(tick)
            is_major = self._is_interval_tick(disp_tick, 10.0)
            is_minor = self._is_interval_tick(disp_tick, 5.0)
            ang = self._bearing_to_radians(tick)
            outer = radius + (10.0 if is_major else (7.0 if is_minor else 4.0))
            inner = radius - (18.0 if is_major else (13.0 if is_minor else 9.0))
            color = QColor("#f97316") if disp_tick < 0 else QColor("#22c55e")
            pen = QPen(color, 2.2 if is_major else (1.6 if is_minor else 1.0))
            p.setPen(pen)
            p.drawLine(self._point(cx, cy, inner, ang), self._point(cx, cy, outer, ang))
            if is_major and not self._is_endpoint_tick(tick, start_deg, end_deg):
                self._draw_tick_label(p, cx, cy, radius, disp_tick, ang)
            tick += step

    def _draw_tick_label(self, p: QPainter, cx: float, cy: float, radius: float, tick_deg: float, ang: float) -> None:
        text = self._format_tick_text(tick_deg)
        pos = self._point(cx, cy, radius + 28.0, ang)
        label_rect = QRectF(pos.x() - 18.0, pos.y() - 10.0, 36.0, 20.0)
        p.setPen(QColor("#d7dee8"))
        font = QFont(self.font())
        font.setPointSize(max(7, int(self.font().pointSize()) - 2))
        font.setBold(True)
        p.setFont(font)
        p.drawText(label_rect, int(Qt.AlignmentFlag.AlignCenter), text)

    def _draw_endpoint_labels(self, p: QPainter, cx: float, cy: float, radius: float, start_deg: float, end_deg: float) -> None:
        font = QFont(self.font())
        font.setPointSize(max(7, int(self.font().pointSize()) - 2))
        font.setBold(True)
        p.setFont(font)

        endpoints = (
            (start_deg, Qt.AlignmentFlag.AlignCenter, 0.0),
            (end_deg, Qt.AlignmentFlag.AlignCenter, 0.0),
        )
        for tick_deg, align, x_bias in endpoints:
            ang = self._bearing_to_radians(tick_deg)
            pos = self._point(cx, cy, radius + 28.0, ang)
            text = self._format_tick_text(self._display_deg(tick_deg))
            label_rect = QRectF(pos.x() - 18.0 + x_bias, pos.y() - 10.0, 36.0, 20.0)
            p.setPen(QColor("#d7dee8"))
            p.drawText(label_rect, int(Qt.AlignmentFlag.AlignVCenter | align), text)

    def _draw_bearing_line(self, p: QPainter, cx: float, cy: float, radius: float, bearing_deg: float, color: str, width: float) -> None:
        ang = self._bearing_to_radians(bearing_deg)
        shaft_start = self._point(cx, cy, 22.0, ang)
        shaft_end = self._point(cx, cy, radius - 18.0, ang)
        p.setPen(QPen(QColor(color), max(4.0, width)))
        p.drawLine(shaft_start, shaft_end)
        self._draw_center_arrowhead(p, cx, cy, ang, fill="#ffffff", outline="#dfe6ee", tip_radius=24.0, base_radius=6.0, half_width=7.0)

    def _draw_actual_marker(self, p: QPainter, cx: float, cy: float, radius: float, bearing_deg: float) -> None:
        ang = self._bearing_to_radians(bearing_deg)
        shaft_start = self._point(cx, cy, 24.0, ang)
        shaft_end = self._point(cx, cy, radius - 12.0, ang)
        p.setPen(QPen(QColor("#facc15"), 5.0))
        p.drawLine(shaft_start, shaft_end)
        self._draw_center_arrowhead(p, cx, cy, ang, fill="#ffffff", outline="#facc15", tip_radius=26.0, base_radius=7.0, half_width=7.5)

    def _draw_labels(self, p: QPainter, rect, cx: float, cy: float, radius: float) -> None:
        fg = QColor("#e5e7eb" if self._connected else "#94a3b8")
        p.setPen(fg)

        title_font = QFont(self.font())
        title_font.setPointSize(max(9, int(self.font().pointSize())))
        title_font.setBold(True)
        p.setFont(title_font)
        p.drawText(QRectF(rect.left() + 14, rect.top() + 10, rect.width() - 28, 24), int(Qt.AlignmentFlag.AlignLeft), self._axis_label)

        sub_font = QFont(self.font())
        sub_font.setPointSize(max(7, int(self.font().pointSize()) - 2))
        sub_font.setBold(True)
        p.setFont(sub_font)

        box_w = min(128.0, max(98.0, rect.width() * 0.28))
        box_h = 68.0
        side_margin = 14.0
        top = rect.bottom() - box_h - 16.0
        left_rect = QRectF(rect.left() + side_margin, top, box_w, box_h)
        right_rect = QRectF(rect.right() - side_margin - box_w, top, box_w, box_h)
        tracker_rect = QRectF(left_rect.left(), left_rect.top() - box_h - 8.0, box_w, box_h)
        self._draw_value_box(p, tracker_rect, "TRK", _fmt_angle(self._tracker_deg), "#60a5fa", fg)
        self._draw_value_box(p, left_rect, "CMD", _fmt_angle(self._commanded_deg), "#f8fafc", fg)
        self._draw_value_box(
            p,
            right_rect,
            "ACT",
            _fmt_angle(self._actual_deg),
            "#facc15",
            fg,
            footer=f"V{_fmt_signed_scalar(self._feedback_velocity_deg_s)} A{_fmt_signed_scalar(self._feedback_accel_deg_s2)}",
        )

    def _draw_lock_badge(self, p: QPainter, rect: QRectF) -> None:
        state = self._lock_state_text
        if state == "UNLOCKED":
            bg = QColor("#0b3b22")
            fg = QColor("#2ecc71")
            locked_shape = False
        elif state == "INTERMEDIATE":
            bg = QColor("#7c4a03")
            fg = QColor("#f1c40f")
            locked_shape = True
        elif state == "LOCKED":
            bg = QColor("#4c1520")
            fg = QColor("#ff7b8a")
            locked_shape = True
        else:
            bg = QColor("#1f2937")
            fg = QColor("#9ca3af")
            locked_shape = True

        badge_w = 118.0
        badge_h = 34.0
        badge_rect = QRectF(rect.center().x() - (badge_w / 2.0), rect.bottom() - badge_h - 16.0, badge_w, badge_h)
        p.setPen(QPen(fg, 1.4))
        p.setBrush(bg)
        p.drawRoundedRect(badge_rect, 10.0, 10.0)

        icon_box = QRectF(badge_rect.left() + 10.0, badge_rect.top() + 5.0, 22.0, 24.0)
        self._draw_lock_icon(p, icon_box, fg, locked_shape, state == "INTERMEDIATE")

        font = QFont(self.font())
        font.setPointSize(max(7, int(self.font().pointSize()) - 2))
        font.setBold(True)
        p.setFont(font)
        p.setPen(fg)
        p.drawText(
            QRectF(badge_rect.left() + 36.0, badge_rect.top(), badge_rect.width() - 42.0, badge_rect.height()),
            int(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft),
            state,
        )

    def _draw_lock_icon(
        self,
        p: QPainter,
        rect: QRectF,
        color: QColor,
        locked_shape: bool,
        intermediate: bool,
    ) -> None:
        body_rect = QRectF(rect.left() + 4.0, rect.top() + 10.0, rect.width() - 8.0, rect.height() - 12.0)
        shackle_rect = QRectF(body_rect.left() + 3.0, rect.top() + 2.0, body_rect.width() - 6.0, 12.0)
        p.setPen(QPen(color, 2.0))
        p.setBrush(Qt.BrushStyle.NoBrush)
        if locked_shape:
            p.drawArc(shackle_rect, 0, 180 * 16)
        else:
            path = QPainterPath()
            path.arcMoveTo(shackle_rect, 0)
            path.arcTo(shackle_rect, 0, 180)
            end_point = path.currentPosition()
            path.lineTo(QPointF(end_point.x() + 5.0, end_point.y() + 2.5))
            p.drawPath(path)
        p.setBrush(color)
        p.drawRoundedRect(body_rect, 3.0, 3.0)
        if intermediate:
            p.setPen(QPen(QColor("#1b1b1b"), 2.0))
            p.drawLine(
                QPointF(body_rect.center().x(), body_rect.top() + 2.5),
                QPointF(body_rect.center().x(), body_rect.bottom() - 2.5),
            )

    def _draw_value_box(
        self,
        p: QPainter,
        rect: QRectF,
        title: str,
        value: str,
        accent: str,
        text_color: QColor,
        footer: str = "",
    ) -> None:
        p.setPen(QPen(QColor("#243140"), 1.2))
        p.setBrush(QColor("#0d1722"))
        p.drawRoundedRect(rect, 8.0, 8.0)

        title_font = QFont(self.font())
        title_font.setPointSize(max(8, int(self.font().pointSize()) - 2))
        title_font.setBold(True)
        p.setFont(title_font)
        p.setPen(QColor(accent))
        p.drawText(
            QRectF(rect.left() + 10.0, rect.top() + 7.0, rect.width() - 20.0, 16.0),
            int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
            title,
        )

        value_font = QFont(self.font())
        value_font.setPointSize(max(13 if footer else 16, int(self.font().pointSize()) + (3 if footer else 5)))
        value_font.setBold(True)
        p.setFont(value_font)
        p.setPen(text_color)
        p.drawText(
            QRectF(rect.left() + 10.0, rect.top() + 22.0, rect.width() - 20.0, 26.0 if footer else rect.height() - 30.0),
            int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
            value,
        )
        if footer:
            footer_font = QFont(self.font())
            footer_font.setPointSize(max(7, int(self.font().pointSize()) - 3))
            footer_font.setBold(True)
            p.setFont(footer_font)
            p.setPen(QColor("#94a3b8"))
            p.drawText(
                QRectF(rect.left() + 10.0, rect.bottom() - 20.0, rect.width() - 20.0, 14.0),
                int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
                footer,
            )

    def _draw_joystick_meter(self, p: QPainter, rect: QRectF, cx: float, cy: float, radius: float) -> None:
        if self._axis_label == "PAN":
            bar = QRectF(cx - radius * 0.72, cy + radius * 0.52, radius * 1.44, 16.0)
            label_rect = QRectF(bar.left(), bar.bottom() + 6.0, bar.width(), 18.0)
            self._draw_joystick_meter_horizontal(p, bar)
            self._draw_joystick_meter_label(p, label_rect)
            return
        bar_center_x = cx - radius * 0.52
        bar = QRectF(bar_center_x - 8.0, cy - radius * 0.72, 16.0, radius * 1.44)
        label_rect = QRectF(bar.center().x() - 26.0, bar.bottom() + 6.0, 52.0, 18.0)
        self._draw_joystick_meter_vertical(p, bar)
        self._draw_joystick_meter_label(p, label_rect)

    def _draw_joystick_meter_horizontal(self, p: QPainter, bar: QRectF) -> None:
        p.setPen(QPen(QColor("#243140"), 1.2))
        p.setBrush(QColor("#0d1722"))
        p.drawRoundedRect(bar, 6.0, 6.0)

        center_x = bar.center().x()
        if self._joystick_raw < 0.0:
            left = center_x - (bar.width() * 0.5 * abs(self._joystick_raw))
            fill = QRectF(left, bar.top() + 1.0, center_x - left, bar.height() - 2.0)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#f97316"))
            p.drawRoundedRect(fill, 5.0, 5.0)
        elif self._joystick_raw > 0.0:
            width = bar.width() * 0.5 * abs(self._joystick_raw)
            fill = QRectF(center_x, bar.top() + 1.0, width, bar.height() - 2.0)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#22c55e"))
            p.drawRoundedRect(fill, 5.0, 5.0)

        p.setPen(QPen(QColor("#64748b"), 1.4))
        p.drawLine(QPointF(center_x, bar.top() - 2.0), QPointF(center_x, bar.bottom() + 2.0))
        db_half = bar.width() * 0.5 * self._joystick_deadband
        p.setPen(QPen(QColor("#facc15"), 1.2, Qt.PenStyle.DashLine))
        p.drawLine(QPointF(center_x - db_half, bar.top() - 1.0), QPointF(center_x - db_half, bar.bottom() + 1.0))
        p.drawLine(QPointF(center_x + db_half, bar.top() - 1.0), QPointF(center_x + db_half, bar.bottom() + 1.0))

    def _draw_joystick_meter_vertical(self, p: QPainter, bar: QRectF) -> None:
        p.setPen(QPen(QColor("#243140"), 1.2))
        p.setBrush(QColor("#0d1722"))
        p.drawRoundedRect(bar, 6.0, 6.0)

        center_y = bar.center().y()
        if self._joystick_raw < 0.0:
            height = bar.height() * 0.5 * abs(self._joystick_raw)
            fill = QRectF(bar.left() + 1.0, center_y, bar.width() - 2.0, height)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#f97316"))
            p.drawRoundedRect(fill, 5.0, 5.0)
        elif self._joystick_raw > 0.0:
            top = center_y - (bar.height() * 0.5 * abs(self._joystick_raw))
            fill = QRectF(bar.left() + 1.0, top, bar.width() - 2.0, center_y - top)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#22c55e"))
            p.drawRoundedRect(fill, 5.0, 5.0)

        p.setPen(QPen(QColor("#64748b"), 1.4))
        p.drawLine(QPointF(bar.left() - 2.0, center_y), QPointF(bar.right() + 2.0, center_y))
        db_half = bar.height() * 0.5 * self._joystick_deadband
        p.setPen(QPen(QColor("#facc15"), 1.2, Qt.PenStyle.DashLine))
        p.drawLine(QPointF(bar.left() - 1.0, center_y - db_half), QPointF(bar.right() + 1.0, center_y - db_half))
        p.drawLine(QPointF(bar.left() - 1.0, center_y + db_half), QPointF(bar.right() + 1.0, center_y + db_half))

    def _draw_joystick_meter_label(self, p: QPainter, rect: QRectF) -> None:
        active = 0.0
        if abs(self._joystick_raw) > self._joystick_deadband and self._joystick_deadband < 1.0:
            active = (abs(self._joystick_raw) - self._joystick_deadband) / max(1e-6, 1.0 - self._joystick_deadband)
        font = QFont(self.font())
        font.setPointSize(max(7, int(self.font().pointSize()) - 2))
        font.setBold(True)
        p.setFont(font)
        p.setPen(QColor("#cbd5e1"))
        p.drawText(rect, int(Qt.AlignmentFlag.AlignCenter), f"JS {active * 100.0:.0f}%")

    def _bearing_to_radians(self, bearing_deg: float) -> float:
        disp_deg = self._display_deg(bearing_deg)
        if self._axis_label == "TILT":
            return math.radians(-disp_deg)
        return math.radians(disp_deg - 90.0)

    def _point(self, cx: float, cy: float, radius: float, angle_rad: float) -> QPointF:
        return QPointF(cx + (math.cos(angle_rad) * radius), cy + (math.sin(angle_rad) * radius))

    def _is_interval_tick(self, tick_deg: float, interval: float) -> bool:
        if interval <= 0.0:
            return False
        return abs(float(tick_deg) / float(interval) - round(float(tick_deg) / float(interval))) < 0.001

    def _is_endpoint_tick(self, tick_deg: float, start_deg: float, end_deg: float) -> bool:
        return abs(float(tick_deg) - float(start_deg)) < 0.001 or abs(float(tick_deg) - float(end_deg)) < 0.001

    def _display_deg(self, raw_deg: float) -> float:
        return float(raw_deg)

    def _format_tick_text(self, tick_deg: float) -> str:
        v = int(round(float(tick_deg)))
        if self._axis_label == "TILT":
            if v > 0:
                return f"+{v}"
            if v < 0:
                return f"{v}"
            return "0"
        return f"{abs(v)}"

    def _draw_center_arrowhead(
        self,
        p: QPainter,
        cx: float,
        cy: float,
        angle_rad: float,
        *,
        fill: str,
        outline: str,
        tip_radius: float,
        base_radius: float,
        half_width: float,
    ) -> None:
        tip = self._point(cx, cy, tip_radius, angle_rad)
        base_center = self._point(cx, cy, base_radius, angle_rad)
        left = self._point(base_center.x(), base_center.y(), half_width, angle_rad - (math.pi / 2.0))
        right = self._point(base_center.x(), base_center.y(), half_width, angle_rad + (math.pi / 2.0))
        p.setPen(QPen(QColor(outline), 1.6))
        p.setBrush(QColor(fill))
        p.drawPolygon(QPolygonF([tip, left, right]))


def _fmt_angle(v: float | None) -> str:
    if v is None:
        return "NA"
    return f"{float(v):+.1f}\N{DEGREE SIGN}"


def _fmt_signed_scalar(v: float | None) -> str:
    if v is None:
        return "NA"
    return f"{float(v):+.1f}"


class ActionButton(QPushButton):
    def __init__(self, text: str) -> None:
        super().__init__(text)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        self.setMinimumHeight(64)
        self._flash_timer = QTimer(self)
        self._flash_timer.setSingleShot(True)
        self._flash_timer.timeout.connect(self._end_flash)
        self._flashing = False

    def flash_green(self, ms: int = 180) -> None:
        self._flashing = True
        self.setProperty("flash", True)
        self.style().unpolish(self)
        self.style().polish(self)
        self._flash_timer.start(ms)

    def _end_flash(self) -> None:
        self._flashing = False
        self.setProperty("flash", False)
        self.style().unpolish(self)
        self.style().polish(self)


class NetworkGraph(QWidget):
    def __init__(self, max_seconds: float = 30.0) -> None:
        super().__init__()
        self._max_seconds = float(max_seconds)
        self._samples: deque[tuple[int, float, float, float]] = deque(maxlen=2000)  # (t_ms, rx_s, loss_pct, lat_ms)
        self.setMinimumHeight(120)
        self.setToolTipDuration(8000)

    def add_sample(self, rx_per_s: float, loss_pct: float, latency_ms: float) -> None:
        now_ms = int(time.time() * 1000)
        self._samples.append((now_ms, float(rx_per_s), float(loss_pct), float(latency_ms)))
        self._trim(now_ms)
        self.update()

    def clear(self) -> None:
        self._samples.clear()
        self.update()

    def _trim(self, now_ms: int) -> None:
        cutoff = int(now_ms - (self._max_seconds * 1000.0))
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def paintEvent(self, _evt) -> None:  # type: ignore[override]
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

        w = int(self.width())
        h = int(self.height())
        pad = 8

        bg = QColor("#0b0f14")
        p.fillRect(0, 0, w, h, bg)

        rect_x = pad
        rect_y = pad
        rect_w = max(1, w - pad * 2)
        rect_h = max(1, h - pad * 2)

        # Border + grid.
        p.setPen(QPen(QColor("#1f2937")))
        p.drawRect(rect_x, rect_y, rect_w, rect_h)
        grid_pen = QPen(QColor("#111827"))
        p.setPen(grid_pen)
        for i in range(1, 5):
            y = rect_y + int(rect_h * i / 5)
            p.drawLine(rect_x, y, rect_x + rect_w, y)

        if not self._samples:
            p.setPen(QPen(QColor("#9ca3af")))
            p.drawText(rect_x + 10, rect_y + 22, "No telemetry samples")
            return

        now_ms = int(time.time() * 1000)
        self._trim(now_ms)
        if not self._samples:
            return

        # Compute per-series max for normalization.
        max_rx = max(s[1] for s in self._samples) if self._samples else 1.0
        max_loss = max(s[2] for s in self._samples) if self._samples else 1.0
        max_lat = max(s[3] for s in self._samples) if self._samples else 1.0
        max_rx = max(1.0, float(max_rx))
        max_loss = max(1.0, float(max_loss))
        max_lat = max(1.0, float(max_lat))

        t0 = self._samples[0][0]
        t1 = self._samples[-1][0]
        span = max(1, int(t1 - t0))

        def x_for(t_ms: int) -> int:
            return rect_x + int((int(t_ms - t0) / float(span)) * rect_w)

        def y_for(v: float) -> int:
            return rect_y + rect_h - int(float(v) * rect_h)

        def draw_series(color: str, idx: int, vmax: float) -> None:
            pen = QPen(QColor(color))
            pen.setWidth(2)
            p.setPen(pen)
            last = None
            for t_ms, rx_s, loss, lat in self._samples:
                vv = (rx_s, loss, lat)[idx]
                xn = x_for(t_ms)
                yn = y_for(min(1.0, max(0.0, float(vv) / float(vmax))))
                if last is not None:
                    p.drawLine(last[0], last[1], xn, yn)
                last = (xn, yn)

        # rx/s (green), latency (blue), loss% (red)
        draw_series("#2ecc71", 0, max_rx)
        draw_series("#2d89ef", 2, max_lat)
        draw_series("#b00020", 1, max_loss)

        # Legend (current values).
        _t, rx_s, loss, lat = self._samples[-1]
        p.setPen(QPen(QColor("#e5e7eb")))
        f = QFont(self.font())
        f.setPointSize(max(8, int(self.font().pointSize())))
        p.setFont(f)
        p.drawText(rect_x + 10, rect_y + 20, f"rx/s {rx_s:.0f}   lat {lat:.0f}ms   loss {loss:.1f}%")
