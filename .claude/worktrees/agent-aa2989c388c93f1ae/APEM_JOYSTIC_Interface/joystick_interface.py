import argparse
import json
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

try:
    import fcntl
except ImportError:
    fcntl = None

import can
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)


ID_BJM1 = 0x0CFDD610
ID_EJM1 = 0x0CFDD710
ID_EJM2 = 0x0CFDD910

DEFAULT_BITRATE = 250000
DEFAULT_INTERFACE = "socketcan"
DEFAULT_CHANNEL = "can0"
RECONNECT_INTERVAL_SECONDS = 5.0

AXIS_X = 0
AXIS_Y = 1
AXIS_A = 2
AXIS_B = 3
AXIS_C = 4

PRIMARY_AXIS_NAMES = {
    "x": AXIS_X,
    "y": AXIS_Y,
}

THUMBWHEEL_AXIS_NAMES = {
    "thumb_a": AXIS_A,
    "thumb_b": AXIS_B,
    "thumb_c": AXIS_C,
}

BUTTON_NAMES = {
    "button_1": 0,
    "button_2": 1,
    "button_3": 2,
    "button_4": 3,
    "button_5": 4,
    "trigger_up": 5,
    "trigger_down": 6,
    "button_6": 7,
    "reserved_2": 8,
    "reserved_3": 9,
    "reserved_4": 10,
}

HAT_NAMES = {
    "hat_0": 0,
}

SIOCGIFADDR = 0x8915


def axis10(byte_lo: int, byte_hi: int) -> int:
    return ((byte_lo >> 6) & 0x03) | (byte_hi << 2)


def status2(byte_val: int, shift: int) -> int:
    return (byte_val >> shift) & 0x03


def is_active_2bit(value: int) -> bool:
    return value != 0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def signed_from_magnitude(mag: int, neg_active: bool, pos_active: bool) -> int:
    if neg_active and not pos_active:
        return -mag
    if pos_active and not neg_active:
        return mag
    return 0


def norm10_signed(value: int) -> float:
    return clamp(value / 1023.0, -1.0, 1.0)


@dataclass
class AxisState:
    raw_mag: int = 0
    signed_value: int = 0
    normalized: float = 0.0


@dataclass
class JoystickState:
    axes: List[AxisState] = field(default_factory=lambda: [AxisState() for _ in range(5)])
    buttons: List[int] = field(default_factory=lambda: [0] * 11)
    hats: List[Tuple[int, int]] = field(default_factory=lambda: [(0, 0)])
    redundant_xy: Dict[str, AxisState] = field(
        default_factory=lambda: {
            "x": AxisState(),
            "y": AxisState(),
        }
    )
    last_update_time: float = 0.0


class CanPygameJoystick:
    def __init__(
        self,
        interface: str = DEFAULT_INTERFACE,
        channel=DEFAULT_CHANNEL,
        bitrate: int = DEFAULT_BITRATE,
        use_redundant_axes: bool = False,
        invert_x: bool = False,
        invert_y: bool = False,
        invert_a: bool = False,
        invert_b: bool = False,
        invert_c: bool = False,
        deadband: float = 0.0,
        poll_timeout: float = 0.02,
        autostart: bool = True,
        name: str = "APEM XD CAN Joystick",
    ):
        self.interface = interface
        self.channel = channel
        self.bitrate = bitrate
        self.use_redundant_axes = use_redundant_axes
        self.invert_x = invert_x
        self.invert_y = invert_y
        self.invert_a = invert_a
        self.invert_b = invert_b
        self.invert_c = invert_c
        self.deadband = deadband
        self.poll_timeout = poll_timeout
        self.name = name

        self._bus: Optional[can.Bus] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._initialized = False
        self._connected = False
        self._lock = threading.Lock()

        self.state = JoystickState()

        if autostart:
            self.init()

    def _build_bus_kwargs(self) -> Dict[str, object]:
        kwargs: Dict[str, object] = {
            "interface": self.interface,
            "channel": self.channel,
        }

        if self.interface != "socketcan":
            kwargs["bitrate"] = self.bitrate

        return kwargs

    def init(self):
        if self._initialized:
            return
        self._running = True
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()
        self._initialized = True

    def quit(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._disconnect_bus()
        self._initialized = False

    def get_init(self) -> bool:
        return self._initialized

    def get_id(self) -> int:
        return 0

    def get_instance_id(self) -> int:
        return 0

    def get_name(self) -> str:
        return self.name

    def get_guid(self) -> str:
        return "CAN-APEM-XD-J1939"

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    def get_numaxes(self) -> int:
        return 5

    def get_numbuttons(self) -> int:
        return 11

    def get_numhats(self) -> int:
        return 1

    def get_axis(self, axis_index: int) -> float:
        with self._lock:
            if 0 <= axis_index < len(self.state.axes):
                return self.state.axes[axis_index].normalized
            return 0.0

    def get_button(self, button_index: int) -> int:
        with self._lock:
            if 0 <= button_index < len(self.state.buttons):
                return self.state.buttons[button_index]
            return 0

    def get_hat(self, hat_index: int) -> Tuple[int, int]:
        with self._lock:
            if 0 <= hat_index < len(self.state.hats):
                return self.state.hats[hat_index]
            return (0, 0)

    def update(self):
        return

    def _apply_deadband(self, value: float) -> float:
        if abs(value) < self.deadband:
            return 0.0
        return value

    def _set_axis(self, idx: int, signed_value: int, raw_mag: int, invert: bool):
        norm = norm10_signed(signed_value)
        if invert:
            norm = -norm
            signed_value = -signed_value

        norm = self._apply_deadband(norm)
        self.state.axes[idx].raw_mag = raw_mag
        self.state.axes[idx].signed_value = signed_value
        self.state.axes[idx].normalized = norm

    def _decode_bjm1(self, data: bytes):
        x_left = status2(data[0], 2)
        x_right = status2(data[0], 4)
        x_mag = axis10(data[0], data[1])

        y_down = status2(data[2], 2)
        y_up = status2(data[2], 4)
        y_mag = axis10(data[2], data[3])

        x_signed = signed_from_magnitude(
            x_mag,
            neg_active=is_active_2bit(x_left),
            pos_active=is_active_2bit(x_right),
        )
        y_signed = signed_from_magnitude(
            y_mag,
            neg_active=is_active_2bit(y_down),
            pos_active=is_active_2bit(y_up),
        )

        self.state.buttons[0] = 1 if data[5] & 0x04 else 0
        self.state.buttons[1] = 1 if data[5] & 0x01 else 0
        self.state.buttons[2] = 1 if data[6] & 0x40 else 0
        self.state.buttons[3] = 1 if data[5] & 0x40 else 0
        self.state.buttons[4] = 1 if data[5] & 0x10 else 0
        self.state.buttons[5] = 1 if data[7] & 0x10 else 0
        self.state.buttons[6] = 1 if data[7] & 0x04 else 0
        self.state.buttons[7] = 1 if data[7] & 0x01 else 0
        self.state.buttons[8] = 0
        self.state.buttons[9] = 0
        self.state.buttons[10] = 0

        hat_up = bool(data[6] & 0x04)
        hat_down = bool(data[7] & 0x40)
        hat_left = bool(data[6] & 0x01)
        hat_right = bool(data[6] & 0x10)

        hat_x = (-1 if hat_left else 0) + (1 if hat_right else 0)
        hat_y = (-1 if hat_down else 0) + (1 if hat_up else 0)
        self.state.hats[0] = (hat_x, hat_y)

        if not self.use_redundant_axes:
            self._set_axis(AXIS_X, x_signed, x_mag, self.invert_x)
            self._set_axis(AXIS_Y, y_signed, y_mag, self.invert_y)

    def _decode_ejm1(self, data: bytes):
        x_left = status2(data[0], 2)
        x_right = status2(data[0], 4)
        x_mag = axis10(data[0], data[1])

        y_down = status2(data[2], 2)
        y_up = status2(data[2], 4)
        y_mag = axis10(data[2], data[3])

        x_signed = signed_from_magnitude(
            x_mag,
            neg_active=is_active_2bit(x_left),
            pos_active=is_active_2bit(x_right),
        )
        y_signed = signed_from_magnitude(
            y_mag,
            neg_active=is_active_2bit(y_down),
            pos_active=is_active_2bit(y_up),
        )

        rx_norm = norm10_signed(x_signed)
        ry_norm = norm10_signed(y_signed)

        if self.invert_x:
            rx_norm = -rx_norm
            x_signed = -x_signed
        if self.invert_y:
            ry_norm = -ry_norm
            y_signed = -y_signed

        rx_norm = self._apply_deadband(rx_norm)
        ry_norm = self._apply_deadband(ry_norm)

        rx = AxisState(raw_mag=x_mag, signed_value=x_signed, normalized=rx_norm)
        ry = AxisState(raw_mag=y_mag, signed_value=y_signed, normalized=ry_norm)

        self.state.redundant_xy["x"] = rx
        self.state.redundant_xy["y"] = ry

        if self.use_redundant_axes:
            self.state.axes[AXIS_X] = rx
            self.state.axes[AXIS_Y] = ry

    def _decode_ejm2(self, data: bytes):
        a_left = status2(data[0], 2)
        a_right = status2(data[0], 4)
        a_mag = axis10(data[0], data[1])

        b_left = status2(data[2], 2)
        b_right = status2(data[2], 4)
        b_mag = axis10(data[2], data[3])

        c_left = status2(data[4], 2)
        c_right = status2(data[4], 4)
        c_mag = axis10(data[4], data[5])

        a_signed = signed_from_magnitude(
            a_mag,
            neg_active=is_active_2bit(a_left),
            pos_active=is_active_2bit(a_right),
        )
        b_signed = signed_from_magnitude(
            b_mag,
            neg_active=is_active_2bit(b_left),
            pos_active=is_active_2bit(b_right),
        )
        c_signed = signed_from_magnitude(
            c_mag,
            neg_active=is_active_2bit(c_left),
            pos_active=is_active_2bit(c_right),
        )

        self._set_axis(AXIS_A, a_signed, a_mag, self.invert_a)
        self._set_axis(AXIS_B, b_signed, b_mag, self.invert_b)
        self._set_axis(AXIS_C, c_signed, c_mag, self.invert_c)

    def _reader_loop(self):
        while self._running:
            try:
                if not self._ensure_bus_connected():
                    time.sleep(RECONNECT_INTERVAL_SECONDS)
                    continue

                msg = self._bus.recv(timeout=self.poll_timeout)
                if msg is None or not msg.is_extended_id:
                    continue

                with self._lock:
                    if msg.arbitration_id == ID_BJM1 and len(msg.data) >= 8:
                        self._decode_bjm1(msg.data)
                        self.state.last_update_time = time.time()
                    elif msg.arbitration_id == ID_EJM1 and len(msg.data) >= 4:
                        self._decode_ejm1(msg.data)
                        self.state.last_update_time = time.time()
                    elif msg.arbitration_id == ID_EJM2 and len(msg.data) >= 6:
                        self._decode_ejm2(msg.data)
                        self.state.last_update_time = time.time()
            except Exception:
                self._disconnect_bus()
                time.sleep(RECONNECT_INTERVAL_SECONDS)

    def _ensure_bus_connected(self) -> bool:
        with self._lock:
            if self._bus is not None and self._connected:
                return True

        try:
            bus = can.Bus(**self._build_bus_kwargs())
        except Exception:
            with self._lock:
                self._connected = False
                self._bus = None
            return False

        with self._lock:
            self._bus = bus
            self._connected = True
        return True

    def _disconnect_bus(self):
        with self._lock:
            bus = self._bus
            self._bus = None
            self._connected = False

        if bus is not None:
            try:
                bus.shutdown()
            except Exception:
                pass


class JoystickInterface:
    def __init__(self, multicast_addr="239.255.2.2", port=50101, gui=False):
        self.multicast_addr = multicast_addr
        self.port = port
        self.gui = gui
        self.state = self._empty_state()
        self.last_state = self.state.copy()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
        self.running = True
        self.heartbeat_timer = time.time()

        self.joystick = CanPygameJoystick()
        print(f"Initialized CAN joystick: {self.joystick.get_name()}")

        self.update_state()

        if self.gui:
            self.app = QApplication(sys.argv)
            self.window = JoystickGUI(self)
            self.window.show()
            self.timer = QTimer()
            self.timer.timeout.connect(self.window.update_gui)
            self.timer.start(100)

    def _get_interface_ipv4_address(self, interface_name):
        if fcntl is None:
            return None

        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe_sock:
                ifreq = struct.pack("256s", interface_name.encode("utf-8")[:15])
                response = fcntl.ioctl(probe_sock.fileno(), SIOCGIFADDR, ifreq)
        except OSError:
            return None

        return socket.inet_ntoa(response[20:24])

    def _multicast_interfaces(self):
        interface_ips = []

        for _, interface_name in socket.if_nameindex():
            if interface_name == "can0":
                continue

            ipv4_address = self._get_interface_ipv4_address(interface_name)
            if ipv4_address is None:
                continue

            interface_ips.append((interface_name, ipv4_address))

        return interface_ips

    def _empty_state(self):
        return {
            "axes": {name: 0.0 for name in PRIMARY_AXIS_NAMES},
            "thumbwheels": {name: 0.0 for name in THUMBWHEEL_AXIS_NAMES},
            "buttons": {name: 0 for name in BUTTON_NAMES},
            "hats": {name: {"x": 0, "y": 0} for name in HAT_NAMES},
            "connected": False,
        }

    def _read_axes(self):
        return {
            name: self.joystick.get_axis(index)
            for name, index in PRIMARY_AXIS_NAMES.items()
        }

    def _read_thumbwheels(self):
        return {
            name: self.joystick.get_axis(index)
            for name, index in THUMBWHEEL_AXIS_NAMES.items()
        }

    def _read_buttons(self):
        return {
            name: self.joystick.get_button(index)
            for name, index in BUTTON_NAMES.items()
        }

    def _read_hats(self):
        hats = {}
        for name, index in HAT_NAMES.items():
            x, y = self.joystick.get_hat(index)
            hats[name] = {"x": x, "y": y}
        return hats

    def update_state(self):
        self.state["axes"] = self._read_axes()
        self.state["thumbwheels"] = self._read_thumbwheels()
        self.state["buttons"] = self._read_buttons()
        self.state["hats"] = self._read_hats()
        self.state["connected"] = self.joystick.is_connected()

    def state_changed(self):
        return self.state != self.last_state

    def send_state(self):
        heartbeat = time.time()
        payload = {
            "axes": self.state["axes"],
            "thumbwheels": self.state["thumbwheels"],
            "buttons": self.state["buttons"],
            "hats": self.state["hats"],
            "connected": self.state["connected"],
            "heartbeat": heartbeat,
        }
        data = json.dumps(payload).encode("utf-8")

        interface_ips = self._multicast_interfaces()
        if not interface_ips:
            self.sock.sendto(data, (self.multicast_addr, self.port))
        else:
            for _, ipv4_address in interface_ips:
                self.sock.setsockopt(
                    socket.IPPROTO_IP,
                    socket.IP_MULTICAST_IF,
                    socket.inet_aton(ipv4_address),
                )
                self.sock.sendto(data, (self.multicast_addr, self.port))

        self.last_state = self.state.copy()

    def run(self):
        while self.running:
            self.joystick.update()
            self.update_state()

            if self.state_changed() or time.time() - self.heartbeat_timer >= 1.0:
                self.send_state()
                self.heartbeat_timer = time.time()

            time.sleep(0.01)

    def run_gui(self):
        return self.app.exec_()

    def stop(self):
        if not self.running:
            return
        self.running = False
        self.joystick.quit()
        self.sock.close()
        if self.gui:
            self.app.quit()


class JoystickGUI(QWidget):
    def __init__(self, interface):
        super().__init__()
        self.interface = interface
        self.initUI()

    def initUI(self):
        self.setWindowTitle("Joystick Interface")
        self.setFixedSize(800, 600)
        self.setStyleSheet(
            """
            QWidget {
                background-color: #f4f1ea;
                color: #1f252b;
                font-size: 14px;
            }
            QLabel[section="true"] {
                font-size: 16px;
                font-weight: bold;
                color: #243447;
                padding-top: 6px;
            }
            QLabel[status="connected"] {
                color: #1f6f43;
                font-weight: bold;
            }
            QLabel[status="disconnected"] {
                color: #9d3c2f;
                font-weight: bold;
            }
            QPushButton {
                background-color: #c9ced3;
                border: 1px solid #7d8691;
                border-radius: 6px;
                padding: 6px;
            }
            """
        )

        layout = QVBoxLayout()
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)

        self.connection_label = QLabel()
        layout.addWidget(self.connection_label)

        axes_layout = QVBoxLayout()
        axes_layout.setSpacing(8)
        axes_title = QLabel("Axes / Thumbwheels")
        axes_title.setProperty("section", True)
        axes_layout.addWidget(axes_title)
        self.axes_bars = []
        self.axis_value_labels = []
        self.axis_names = list(self.interface.state["axes"].keys())
        self.thumbwheel_names = list(self.interface.state["thumbwheels"].keys())
        self.button_names = list(self.interface.state["buttons"].keys())
        self.hat_names = list(self.interface.state["hats"].keys())

        for axis_name in self.axis_names + self.thumbwheel_names:
            row_layout = QHBoxLayout()
            row_layout.setSpacing(10)
            axis_label = QLabel(axis_name.replace("_", " ").title())
            axis_label.setFixedWidth(96)
            bar = AxisBarWidget()
            bar.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            axis_value = self._get_axis_value(axis_name)
            bar.set_value(axis_value)
            value_label = QLabel(self._format_axis_value(axis_value))
            value_label.setFixedWidth(60)
            value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.axes_bars.append(bar)
            self.axis_value_labels.append(value_label)
            row_layout.addWidget(axis_label)
            row_layout.addWidget(bar)
            row_layout.addWidget(value_label)
            axes_layout.addLayout(row_layout)
        layout.addLayout(axes_layout)

        buttons_layout = QGridLayout()
        buttons_layout.setHorizontalSpacing(18)
        buttons_layout.setVerticalSpacing(10)
        buttons_title = QLabel("Buttons / Triggers")
        buttons_title.setProperty("section", True)
        buttons_layout.addWidget(buttons_title, 0, 0, 1, 4)
        self.button_widgets = []
        cols = 4
        for i, button_name in enumerate(self.button_names):
            btn = QPushButton(button_name.replace("_", " ").title())
            btn.setFixedSize(92, 42)
            if self.interface.state["buttons"][button_name]:
                btn.setStyleSheet("background-color: green; color: white;")
            else:
                btn.setStyleSheet("background-color: #a8adb3; color: #101418;")
            self.button_widgets.append(btn)
            row = (i // cols) + 1
            col = i % cols
            buttons_layout.addWidget(btn, row, col)
        layout.addLayout(buttons_layout)

        hats_layout = QVBoxLayout()
        hats_layout.setSpacing(8)
        hats_title = QLabel("Hat Switch")
        hats_title.setProperty("section", True)
        hats_layout.addWidget(hats_title)
        self.hat_widgets = []
        for hat_name in self.hat_names:
            hats_layout.addWidget(QLabel(hat_name.replace("_", " ").title()))
            hat_widget = HatWidget()
            hat_widget.set_hat(self._get_hat_value(hat_name))
            self.hat_widgets.append(hat_widget)
            hats_layout.addWidget(hat_widget)
        layout.addLayout(hats_layout)

        self.setLayout(layout)

    def update_gui(self):
        if self.interface.state["connected"]:
            self.connection_label.setText("Device status: connected")
            self.connection_label.setProperty("status", "connected")
        else:
            self.connection_label.setText("Device status: disconnected, retrying every 5 seconds")
            self.connection_label.setProperty("status", "disconnected")
        self.connection_label.style().unpolish(self.connection_label)
        self.connection_label.style().polish(self.connection_label)
        for i, axis_name in enumerate(self.axis_names + self.thumbwheel_names):
            axis_value = self._get_axis_value(axis_name)
            self.axes_bars[i].set_value(axis_value)
            self.axis_value_labels[i].setText(self._format_axis_value(axis_value))
        for i, btn in enumerate(self.button_widgets):
            if self.interface.state["buttons"][self.button_names[i]]:
                btn.setStyleSheet("background-color: #1f6f43; color: white; border: 2px solid #0d4a28;")
            else:
                btn.setStyleSheet("background-color: #a8adb3; color: #101418; border: 1px solid #7d8691;")
        for i, hat_widget in enumerate(self.hat_widgets):
            hat_widget.set_hat(self._get_hat_value(self.hat_names[i]))

    def closeEvent(self, event):
        self.interface.stop()
        event.accept()

    @staticmethod
    def _format_axis_value(value):
        return f"{value:+.0%}"

    def _get_axis_value(self, axis_name):
        if axis_name in self.interface.state["axes"]:
            return self.interface.state["axes"][axis_name]
        return self.interface.state["thumbwheels"][axis_name]

    def _get_hat_value(self, hat_name):
        hat = self.interface.state["hats"][hat_name]
        return hat["x"], hat["y"]


class AxisBarWidget(QWidget):
    def __init__(self):
        super().__init__()
        self._value = 0.0
        self.setMinimumHeight(30)

    def set_value(self, value):
        self._value = max(-1.0, min(1.0, float(value)))
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        rect = self.rect().adjusted(1, 4, -1, -4)
        mid_x = rect.center().x()
        half_width = rect.width() // 2

        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor("#d8dde3"))
        painter.drawRoundedRect(rect, 6, 6)

        if self._value < 0:
            fill_width = max(3, int(half_width * abs(self._value)))
            fill_rect_x = mid_x - fill_width
            painter.setBrush(QColor("#2c8f4d"))
            painter.drawRoundedRect(fill_rect_x, rect.top(), fill_width, rect.height(), 6, 6)
        elif self._value > 0:
            fill_width = max(3, int(half_width * self._value))
            painter.setBrush(QColor("#cf4a3c"))
            painter.drawRoundedRect(mid_x, rect.top(), fill_width, rect.height(), 6, 6)

        painter.setPen(QPen(QColor("#50606f"), 2))
        painter.drawLine(mid_x, rect.top() - 2, mid_x, rect.bottom() + 2)

        marker_x = mid_x + int(half_width * self._value)
        painter.setPen(QPen(QColor("#11202d"), 2))
        painter.setBrush(QColor("#fffaf0"))
        painter.drawEllipse(marker_x - 7, rect.center().y() - 7, 14, 14)

        painter.setPen(QPen(QColor("#8a949e"), 1))
        painter.setBrush(Qt.NoBrush)
        painter.drawRoundedRect(rect, 6, 6)


class HatWidget(QFrame):
    def __init__(self):
        super().__init__()
        self._hat = (0, 0)
        self.setFrameShape(QFrame.StyledPanel)
        self.setStyleSheet("QFrame { background-color: #ebe6da; border: 1px solid #a9a291; border-radius: 10px; }")
        self.setFixedSize(180, 140)
        self.grid = QGridLayout()
        self.grid.setContentsMargins(18, 14, 18, 12)
        self.grid.setSpacing(6)
        self.cells = {}

        self.direction_positions = {
            "up": (0, 1),
            "left": (1, 0),
            "center": (1, 1),
            "right": (1, 2),
            "down": (2, 1),
        }
        self.direction_labels = {
            "up": "▲",
            "left": "◀",
            "center": "•",
            "right": "▶",
            "down": "▼",
        }

        for name, position in self.direction_positions.items():
            label = QLabel(self.direction_labels[name])
            label.setAlignment(Qt.AlignCenter)
            label.setFixedSize(42, 34)
            label.setStyleSheet("background-color: #d8dde3; border: 1px solid #7d8691; border-radius: 8px; font-size: 20px;")
            self.cells[name] = label
            self.grid.addWidget(label, *position)

        self.coord_label = QLabel("(0, 0)")
        self.coord_label.setAlignment(Qt.AlignCenter)
        self.coord_label.setStyleSheet("border: none; font-weight: bold; color: #36424f;")
        self.grid.addWidget(self.coord_label, 3, 0, 1, 3)
        self.setLayout(self.grid)

    def set_hat(self, hat_value):
        self._hat = tuple(hat_value)
        x, y = self._hat
        active = {"center"}
        if x < 0:
            active.add("left")
        elif x > 0:
            active.add("right")
        if y < 0:
            active.add("down")
        elif y > 0:
            active.add("up")

        for name, label in self.cells.items():
            if name == "center":
                base_style = "background-color: #ece3c6; border: 1px solid #9b8f66; border-radius: 8px; font-size: 20px;"
                active_style = "background-color: #d8b35a; border: 2px solid #705611; border-radius: 8px; font-size: 20px; font-weight: bold;"
            else:
                base_style = "background-color: #d8dde3; border: 1px solid #7d8691; border-radius: 8px; font-size: 20px;"
                active_style = "background-color: #2d6cdf; color: white; border: 2px solid #123a7a; border-radius: 8px; font-size: 20px; font-weight: bold;"
            label.setStyleSheet(active_style if name in active else base_style)

        self.coord_label.setText(f"{self._hat}")


def main():
    parser = argparse.ArgumentParser(description="Joystick Interface")
    parser.add_argument("--multicast", default="239.255.2.2", help="Multicast address")
    parser.add_argument("--port", type=int, default=50101, help="Port number")
    parser.add_argument("--gui", action="store_true", help="Enable GUI mode")

    args = parser.parse_args()
    interface = JoystickInterface(args.multicast, args.port, args.gui)

    if args.gui:
        poll_thread = threading.Thread(target=interface.run)
        poll_thread.start()
        try:
            exit_code = interface.run_gui()
        finally:
            interface.stop()
            poll_thread.join(timeout=1.0)
        sys.exit(exit_code)
    else:
        try:
            interface.run()
        except KeyboardInterrupt:
            interface.stop()


if __name__ == "__main__":
    main()
