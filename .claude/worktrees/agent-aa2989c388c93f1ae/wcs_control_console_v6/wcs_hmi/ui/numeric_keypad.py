from __future__ import annotations

from PyQt6.QtCore import QEvent, QObject, Qt
from PyQt6.QtWidgets import (
    QAbstractSpinBox,
    QDialog,
    QGridLayout,
    QHBoxLayout,
    QLineEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


class NumericKeypadDialog(QDialog):
    def __init__(
        self,
        title: str,
        initial_text: str,
        allow_decimal: bool,
        allow_negative: bool,
        extra_chars: list[str] | None = None,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(str(title or "Enter Value"))
        self.setModal(True)
        self.resize(420, 520)

        self._allow_decimal = bool(allow_decimal)
        self._allow_negative = bool(allow_negative)
        self._extra_chars = [str(ch) for ch in (extra_chars or []) if str(ch)]

        root = QVBoxLayout()
        root.setContentsMargins(14, 14, 14, 14)
        root.setSpacing(10)

        self._display = QLineEdit()
        self._display.setReadOnly(True)
        self._display.setAlignment(Qt.AlignmentFlag.AlignRight)
        self._display.setText(str(initial_text or ""))
        self._display.setMinimumHeight(54)
        self._display.setObjectName("mono")
        root.addWidget(self._display)

        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(8)
        buttons = self._button_layout()
        for item in buttons:
            if len(item) == 3:
                text, row, col = item
                row_span, col_span = 1, 1
            else:
                text, row, col, row_span, col_span = item
            btn = QPushButton(text)
            btn.setMinimumHeight(64)
            btn.clicked.connect(lambda _checked=False, t=text: self._press(t))
            if text == ".":
                btn.setEnabled(self._allow_decimal or ("." in self._extra_chars))
            if text == "-":
                btn.setEnabled(self._allow_negative)
            grid.addWidget(btn, row, col, row_span, col_span)
        root.addLayout(grid)

        actions = QHBoxLayout()
        self._btn_cancel = QPushButton("Cancel")
        self._btn_ok = QPushButton("OK")
        self._btn_cancel.setMinimumHeight(52)
        self._btn_ok.setMinimumHeight(52)
        self._btn_cancel.clicked.connect(self.reject)
        self._btn_ok.clicked.connect(self.accept)
        actions.addWidget(self._btn_cancel)
        actions.addWidget(self._btn_ok)
        root.addLayout(actions)

        self.setLayout(root)

    def value_text(self) -> str:
        return self._display.text().strip()

    def _button_layout(self) -> list[tuple]:
        buttons: list[tuple] = [
            ("7", 0, 0),
            ("8", 0, 1),
            ("9", 0, 2),
            ("Back", 0, 3),
            ("4", 1, 0),
            ("5", 1, 1),
            ("6", 1, 2),
            ("Clear", 1, 3),
            ("1", 2, 0),
            ("2", 2, 1),
            ("3", 2, 2),
            ("-", 2, 3),
        ]
        last_keys = ["0"]
        if self._allow_decimal:
            last_keys.append(".")
        last_keys.extend(ch for ch in self._extra_chars if ch not in last_keys)
        if len(last_keys) == 1:
            buttons.append(("0", 3, 0, 1, 3))
        else:
            buttons.append(("0", 3, 0))
            for idx, key in enumerate(last_keys[1:], start=1):
                buttons.append((key, 3, min(3, idx)))
        return buttons

    def _press(self, key: str) -> None:
        text = self._display.text()
        if key == "Back":
            self._display.setText(text[:-1])
            return
        if key == "Clear":
            self._display.clear()
            return
        if key == ".":
            if "." in self._extra_chars:
                self._display.setText(text + ".")
                return
            if not self._allow_decimal or "." in text:
                return
            self._display.setText((text or "0") + ".")
            return
        if key == "-":
            if not self._allow_negative:
                return
            if text.startswith("-"):
                self._display.setText(text[1:])
            else:
                self._display.setText("-" + text)
            return
        if key in self._extra_chars:
            self._display.setText(text + key)
            return
        self._display.setText(text + key)


class NumericSpinBoxTouchAdapter(QObject):
    def __init__(self, spinbox: QAbstractSpinBox) -> None:
        super().__init__(spinbox)
        self._spinbox = spinbox
        self._opening = False
        self._spinbox.installEventFilter(self)
        line_edit = self._spinbox.lineEdit()
        if line_edit is not None:
            line_edit.setReadOnly(True)
            line_edit.installEventFilter(self)

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        etype = event.type()
        if etype == QEvent.Type.MouseButtonPress:
            if self._opening:
                return True
            self._opening = True
            try:
                self._open_keypad()
            finally:
                self._opening = False
            return True
        if etype == QEvent.Type.Wheel:
            return True
        return super().eventFilter(watched, event)

    def _open_keypad(self) -> None:
        spin = self._spinbox
        decimals = 0
        if hasattr(spin, "decimals"):
            try:
                decimals = int(spin.decimals())
            except Exception:
                decimals = 0
        try:
            minimum = float(spin.minimum())
            maximum = float(spin.maximum())
        except Exception:
            minimum = None
            maximum = None
        title = spin.toolTip().strip() or spin.whatsThis().strip() or spin.objectName().strip() or "Enter Value"
        dialog = NumericKeypadDialog(
            title=title,
            initial_text=spin.text().replace(spin.suffix(), "").strip(),
            allow_decimal=decimals > 0,
            allow_negative=(minimum is not None and minimum < 0),
            extra_chars=[],
            parent=spin.window(),
        )
        if dialog.exec() != int(QDialog.DialogCode.Accepted):
            return
        raw = dialog.value_text()
        if raw in ("", "-", ".", "-."):
            return
        try:
            if decimals > 0:
                value = float(raw)
                if minimum is not None:
                    value = max(minimum, value)
                if maximum is not None:
                    value = min(maximum, value)
                spin.setValue(value)
            else:
                value = int(float(raw))
                if minimum is not None:
                    value = max(int(minimum), value)
                if maximum is not None:
                    value = min(int(maximum), value)
                spin.setValue(value)
        except Exception:
            return
        spin.editingFinished.emit()


class TouchLineEditAdapter(QObject):
    def __init__(self, line_edit: QLineEdit) -> None:
        super().__init__(line_edit)
        self._line_edit = line_edit
        self._opening = False
        self._line_edit.installEventFilter(self)
        self._line_edit.setCursorMoveStyle(Qt.CursorMoveStyle.VisualMoveStyle)

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        etype = event.type()
        if etype == QEvent.Type.MouseButtonPress:
            if self._opening or self._line_edit.isReadOnly():
                return self._line_edit.isReadOnly()
            self._opening = True
            try:
                self._open_keypad()
            finally:
                self._opening = False
            return True
        return super().eventFilter(watched, event)

    def _open_keypad(self) -> None:
        line = self._line_edit
        mode = str(line.property("touch_input_mode") or "").strip().lower()
        title = line.toolTip().strip() or line.placeholderText().strip() or line.objectName().strip() or "Enter Value"
        allow_decimal = mode == "decimal_text"
        allow_negative = mode == "signed_numeric_text"
        extra_chars: list[str] = []
        if mode == "ip":
            extra_chars = ["."]
        elif mode == "numeric_list":
            extra_chars = [","]
        dialog = NumericKeypadDialog(
            title=title,
            initial_text=line.text(),
            allow_decimal=allow_decimal,
            allow_negative=allow_negative,
            extra_chars=extra_chars,
            parent=line.window(),
        )
        if dialog.exec() != int(QDialog.DialogCode.Accepted):
            return
        line.setText(dialog.value_text())
        line.editingFinished.emit()


def install_touch_numeric_input(root: QWidget) -> None:
    adapters = []
    for spin in root.findChildren(QAbstractSpinBox):
        spin.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        spin.setAccelerated(False)
        adapter = NumericSpinBoxTouchAdapter(spin)
        spin.setProperty("_touch_numeric_adapter", adapter)
        adapters.append(adapter)
    for line in root.findChildren(QLineEdit):
        mode = str(line.property("touch_input_mode") or "").strip()
        if not mode:
            continue
        adapter = TouchLineEditAdapter(line)
        line.setProperty("_touch_numeric_adapter", adapter)
        adapters.append(adapter)
    root.setProperty("_touch_numeric_adapters", adapters)
