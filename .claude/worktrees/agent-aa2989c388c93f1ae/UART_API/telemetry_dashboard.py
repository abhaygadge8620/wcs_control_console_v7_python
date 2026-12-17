#!/usr/bin/env python3
from __future__ import annotations

import argparse
import configparser
import ipaddress
import json
import re
import socket
import struct
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

from PyQt6 import QtCore, QtGui, QtWidgets


BUTTON_LED_BY_BUTTON = {
    "DRIVES_RESET": "DRIVES_RESET_LED",
    "OPTICS_RESET": "OPTICS_RESET_LED",
    "LRF_RESET": "LRF_RESET_LED",
    "CCE_RESET": "CCE_RESET_LED",
    "PARK": "PARK_LED",
    "ABORT": "ABORT_LED",
    "COMBAT": "COMBAT_LED",
    "BCU": "BCU_LED",
    "PREPAR": "PREPAR_LED",
    "UNCAG": "UNCAG_LED",
    "DAY": "DAY_LED",
    "LOW_LIGHT": "LOW_LIGHT_LED",
    "THERMAL": "THERMAL_LED",
    "DROP": "DROP_LED",
    "FIRE": "FIRE_LED",
    "LRF": "LRF_LED",
    "GButton1": "GBUTTON1_LED",
    "GButton2": "GBUTTON2_LED",
    "GButton3": "GBUTTON3_LED",
    "GButton4": "GBUTTON4_LED",
    "GButton5": "GBUTTON5_LED",
    "GButton6": "GBUTTON6_LED",
}

BUTTON_LED_ORDER = [
    "DRIVES_RESET_LED",
    "OPTICS_RESET_LED",
    "LRF_RESET_LED",
    "CCE_RESET_LED",
    "PARK_LED",
    "ABORT_LED",
    "COMBAT_LED",
    "BCU_LED",
    "PREPAR_LED",
    "UNCAG_LED",
    "DAY_LED",
    "LOW_LIGHT_LED",
    "THERMAL_LED",
    "DROP_LED",
    "FIRE_LED",
    "LRF_LED",
    "SW_LRF_LED",
    "GBUTTON1_LED",
    "GBUTTON2_LED",
    "GBUTTON3_LED",
    "GBUTTON4_LED",
    "GBUTTON5_LED",
    "GBUTTON6_LED",
    "SW_UnLOCK_Status_LED",
    "SW_STRELETS_CH1_Status_LED",
    "SW_STRELETS_CH2_Status_LED",
    "SW_CCE_Status_LED",
    "SW_Optics_Status_LED",
    "SW_Drives_Status_LED",
]

BUTTON_LED_ALIASES = {
    "SW_LRF_Status_LED": "SW_LRF_LED",
    "SW_UNLOCK_Status_LED": "SW_UnLOCK_Status_LED",
}


@dataclass
class SignalState:
    value: Optional[int] = None
    source_ip: str = "-"
    source_name: str = "-"
    last_update: float = 0.0
    seq: Optional[int] = None


@dataclass
class SignalDef:
    name: str
    signal_id: int


@dataclass
class LocalInterface:
    name: str
    ip: str
    netmask: str


@dataclass
class PanelConfig:
    iface_ip: str
    group_ip: str
    port: int
    buttons: List[SignalDef] = field(default_factory=list)
    button_leds: List[SignalDef] = field(default_factory=list)
    switches: List[SignalDef] = field(default_factory=list)
    leds: List[SignalDef] = field(default_factory=list)
    knobs: List[SignalDef] = field(default_factory=list)


def canonical_led_name(name: str) -> str:
    return BUTTON_LED_ALIASES.get(name, name)


def parse_entries(parser: configparser.ConfigParser, section: str) -> List[SignalDef]:
    if section not in parser:
        return []
    items: List[SignalDef] = []
    for name, value in parser[section].items():
        try:
            signal_id = int(value.strip(), 0)
        except ValueError:
            continue
        items.append(SignalDef(name=name.strip(), signal_id=signal_id))
    return items


def list_local_ipv4_interfaces() -> List[LocalInterface]:
    try:
        output = subprocess.check_output(
            ["ipconfig"],
            text=True,
            encoding="utf-8",
            errors="ignore",
        )
    except (OSError, subprocess.SubprocessError):
        return []

    interfaces: List[LocalInterface] = []
    current_name: Optional[str] = None
    current_ip: Optional[str] = None
    current_netmask: Optional[str] = None

    def flush_current() -> None:
        nonlocal current_ip, current_netmask
        if current_name and current_ip and current_netmask:
            interfaces.append(LocalInterface(current_name, current_ip, current_netmask))
        current_ip = None
        current_netmask = None

    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line:
            continue

        if raw_line == line and line.endswith(":") and "adapter" in line.lower():
            flush_current()
            current_name = line[:-1]
            continue

        ipv4_matches = re.findall(r"\b(?:\d{1,3}\.){3}\d{1,3}\b", line)
        if "IPv4" in line and ipv4_matches:
            current_ip = ipv4_matches[-1]
        elif "Subnet Mask" in line and ipv4_matches:
            current_netmask = ipv4_matches[-1]
            flush_current()

    flush_current()
    return interfaces


def select_matching_interface_ip(target_ip: str) -> str:
    if not target_ip or target_ip == "0.0.0.0":
        return "0.0.0.0"

    try:
        target_addr = ipaddress.IPv4Address(target_ip)
    except ipaddress.AddressValueError:
        return "0.0.0.0"

    interfaces = list_local_ipv4_interfaces()
    target_prefix = ".".join(target_ip.split(".")[:3])

    for iface in interfaces:
        if iface.ip == target_ip:
            return iface.ip

    for iface in interfaces:
        if ".".join(iface.ip.split(".")[:3]) == target_prefix:
            return iface.ip

    for iface in interfaces:
        try:
            network = ipaddress.IPv4Network(f"{iface.ip}/{iface.netmask}", strict=False)
        except (ipaddress.AddressValueError, ValueError):
            continue
        if target_addr in network:
            return iface.ip

    return "0.0.0.0"


def load_panel_config(path: Path) -> PanelConfig:
    parser = configparser.ConfigParser(interpolation=None)
    parser.optionxform = str
    with path.open("r", encoding="utf-8") as handle:
        parser.read_file(handle)

    iface_ip = parser.get("mcast_common", "iface_ip", fallback="0.0.0.0").strip()
    group_ip = parser.get("mcast_button_led", "group_ip", fallback="239.255.2.3").strip()
    port = parser.getint("mcast_button_led", "port", fallback=50103)

    button_leds = [
        SignalDef(name=canonical_led_name(entry.name), signal_id=entry.signal_id)
        for entry in parse_entries(parser, "BUTTON_LED_IDS")
    ]

    deduped_button_leds: Dict[str, SignalDef] = {}
    for entry in button_leds:
        deduped_button_leds[entry.name] = entry

    return PanelConfig(
        iface_ip=iface_ip,
        group_ip=group_ip,
        port=port,
        buttons=parse_entries(parser, "INPUT_BUTTON_IDS"),
        button_leds=[deduped_button_leds[name] for name in BUTTON_LED_ORDER if name in deduped_button_leds],
        switches=parse_entries(parser, "INPUT_SWITCH_IDS"),
        leds=parse_entries(parser, "LED_IDS"),
        knobs=parse_entries(parser, "KNOB_IDS"),
    )


class MulticastReceiver(QtCore.QThread):
    packet_received = QtCore.pyqtSignal(dict, str)
    receiver_error = QtCore.pyqtSignal(str)
    receiver_status = QtCore.pyqtSignal(str)

    def __init__(self, group_ip: str, port: int, iface_ip: str, parent: Optional[QtCore.QObject] = None) -> None:
        super().__init__(parent)
        self.group_ip = group_ip
        self.port = port
        self.iface_ip = iface_ip
        self.bound_iface_ip = "0.0.0.0"
        self._running = True
        self._sock: Optional[socket.socket] = None

    def stop(self) -> None:
        self._running = False
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass

    def _create_socket(self) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("", self.port))
        sock.settimeout(0.5)

        self.bound_iface_ip = select_matching_interface_ip(self.iface_ip)
        mreq = struct.pack("=4s4s", socket.inet_aton(self.group_ip), socket.inet_aton(self.bound_iface_ip))
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        return sock

    def run(self) -> None:
        while self._running:
            if self._sock is None:
                try:
                    self._sock = self._create_socket()
                    if self.iface_ip and self.iface_ip != "0.0.0.0" and self.bound_iface_ip == "0.0.0.0":
                        self.receiver_status.emit(
                            f"multicast receiver active on default interface; no subnet match for {self.iface_ip}"
                        )
                    else:
                        self.receiver_status.emit(f"multicast receiver active on {self.bound_iface_ip}")
                except OSError as exc:
                    if not self._running:
                        break
                    self.receiver_error.emit(f"multicast setup failed: {exc}; retrying")
                    self.msleep(1000)
                    continue

            try:
                packet, addr = self._sock.recvfrom(8192)
            except socket.timeout:
                continue
            except OSError as exc:
                if self._running:
                    self.receiver_error.emit(f"multicast socket error: {exc}; reconnecting")
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None
                self.msleep(500)
                continue

            try:
                payload = json.loads(packet.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue

            if not isinstance(payload, dict):
                continue

            self.packet_received.emit(payload, addr[0])


class StateLamp(QtWidgets.QFrame):
    def __init__(self, diameter: int = 16, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedSize(diameter, diameter)
        self.set_off()

    def set_color(self, color: str) -> None:
        radius = self.width() // 2
        self.setStyleSheet(
            f"background:{color}; border:1px solid #20262d; border-radius:{radius}px;"
        )

    def set_off(self) -> None:
        self.set_color("#545d66")

    def set_on(self) -> None:
        self.set_color("#2ec27e")

    def set_warn(self) -> None:
        self.set_color("#ffb000")


class ButtonRowWidget(QtWidgets.QFrame):
    def __init__(self, button_name: str, led_name: Optional[str], parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)
        self.button_name = button_name
        self.led_name = led_name

        self.setObjectName("card")
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setHorizontalSpacing(10)
        layout.setVerticalSpacing(4)

        title = QtWidgets.QLabel(button_name)
        title.setObjectName("title")
        layout.addWidget(title, 0, 0, 1, 3)

        self.button_lamp = StateLamp()
        self.button_value = QtWidgets.QLabel("Button: --")
        self.button_source = QtWidgets.QLabel("Src: -")
        layout.addWidget(self.button_lamp, 1, 0)
        layout.addWidget(self.button_value, 1, 1)
        layout.addWidget(self.button_source, 1, 2)

        self.led_lamp = StateLamp()
        self.led_value = QtWidgets.QLabel("LED: --")
        self.led_source = QtWidgets.QLabel("LED Src: -")
        layout.addWidget(self.led_lamp, 2, 0)
        layout.addWidget(self.led_value, 2, 1)
        layout.addWidget(self.led_source, 2, 2)

        if led_name is None:
            self.led_value.setText("LED: n/a")
            self.led_source.setText("LED Src: n/a")
            self.led_lamp.set_warn()

    def update_button(self, state: SignalState) -> None:
        self.button_lamp.set_on() if (state.value or 0) else self.button_lamp.set_off()
        self.button_value.setText(f"Button: {format_value(state)}")
        self.button_source.setText(f"Src: {format_source(state)}")
        self.button_source.setToolTip(build_tooltip(self.button_name, state))

    def update_led(self, state: Optional[SignalState]) -> None:
        if state is None:
            return
        self.led_lamp.set_on() if (state.value or 0) else self.led_lamp.set_off()
        self.led_value.setText(f"LED: {format_value(state)}")
        self.led_source.setText(f"LED Src: {format_source(state)}")
        self.led_source.setToolTip(build_tooltip(self.led_name or "LED", state))


class NamedStateWidget(QtWidgets.QFrame):
    def __init__(self, name: str, prefix: str, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)
        self.name = name
        self.prefix = prefix
        self.setObjectName("card")

        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setHorizontalSpacing(10)
        layout.setVerticalSpacing(4)

        title = QtWidgets.QLabel(name)
        title.setObjectName("title")
        layout.addWidget(title, 0, 0, 1, 2)

        self.lamp = StateLamp()
        self.value_label = QtWidgets.QLabel(f"{prefix}: --")
        self.source_label = QtWidgets.QLabel("Src: -")
        layout.addWidget(self.lamp, 1, 0)
        layout.addWidget(self.value_label, 1, 1)
        layout.addWidget(self.source_label, 2, 0, 1, 2)

    def update_state(self, state: SignalState) -> None:
        if state.value is None:
            self.lamp.set_warn()
        elif state.value != 0:
            self.lamp.set_on()
        else:
            self.lamp.set_off()
        self.value_label.setText(f"{self.prefix}: {format_value(state)}")
        self.source_label.setText(f"Src: {format_source(state)}")
        self.source_label.setToolTip(build_tooltip(self.name, state))


def format_value(state: SignalState) -> str:
    if state.value is None:
        return "--"
    return str(state.value)


def format_source(state: SignalState) -> str:
    if state.source_ip == "-" and state.source_name == "-":
        return "-"
    if state.source_name == "-" or not state.source_name:
        return state.source_ip
    return f"{state.source_ip} [{state.source_name}]"


def build_tooltip(name: str, state: SignalState) -> str:
    if state.last_update <= 0:
        return f"{name}\nNo packets received yet"
    stamp = time.strftime("%H:%M:%S", time.localtime(state.last_update))
    return (
        f"{name}\n"
        f"Value: {format_value(state)}\n"
        f"IP: {state.source_ip}\n"
        f"Source: {state.source_name}\n"
        f"Seq: {state.seq if state.seq is not None else '-'}\n"
        f"Updated: {stamp}"
    )


class TelemetryDashboard(QtWidgets.QMainWindow):
    def __init__(self, panel_config: PanelConfig) -> None:
        super().__init__()
        self.cfg = panel_config
        self.states: Dict[str, SignalState] = {}
        self.widgets_by_name: Dict[str, QtWidgets.QWidget] = {}
        self.button_rows: Dict[str, ButtonRowWidget] = {}
        self.last_packet_at = 0.0

        self.setWindowTitle("UART Telemetry Dashboard")
        self.resize(1500, 900)
        self._build_ui()
        self._receiver = MulticastReceiver(self.cfg.group_ip, self.cfg.port, self.cfg.iface_ip, self)
        self._receiver.packet_received.connect(self.handle_packet)
        self._receiver.receiver_error.connect(self.show_error)
        self._receiver.receiver_status.connect(self.show_status)
        self._receiver.start()

        self._refresh_timer = QtCore.QTimer(self)
        self._refresh_timer.timeout.connect(self.refresh_header)
        self._refresh_timer.start(500)

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self._receiver.stop()
        self._receiver.wait(1500)
        super().closeEvent(event)

    def _build_ui(self) -> None:
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)

        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(14, 14, 14, 14)
        outer.setSpacing(10)

        header = QtWidgets.QFrame()
        header.setObjectName("header")
        header_layout = QtWidgets.QGridLayout(header)
        header_layout.setContentsMargins(12, 10, 12, 10)
        header_layout.setHorizontalSpacing(18)
        header_layout.setVerticalSpacing(4)

        title = QtWidgets.QLabel("Scorpion UART Panel Telemetry")
        title.setObjectName("hero")
        self.link_label = QtWidgets.QLabel(
            f"Listening {self.cfg.group_ip}:{self.cfg.port} using subnet hint {self.cfg.iface_ip}"
        )
        self.status_label = QtWidgets.QLabel("Waiting for multicast traffic")
        self.packet_label = QtWidgets.QLabel("Last packet: --")
        header_layout.addWidget(title, 0, 0, 1, 2)
        header_layout.addWidget(self.link_label, 1, 0)
        header_layout.addWidget(self.status_label, 1, 1)
        header_layout.addWidget(self.packet_label, 2, 0, 1, 2)
        outer.addWidget(header)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        outer.addWidget(splitter, 1)

        left_scroll = QtWidgets.QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        left_wrap = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left_wrap)
        left_layout.setContentsMargins(0, 0, 4, 0)
        left_layout.setSpacing(10)

        pair_group = self._make_group_box("Buttons With LEDs")
        pair_layout = QtWidgets.QGridLayout(pair_group)
        pair_layout.setContentsMargins(10, 10, 10, 10)
        pair_layout.setSpacing(8)
        for index, entry in enumerate(self.cfg.buttons):
            led_name = BUTTON_LED_BY_BUTTON.get(entry.name)
            row_widget = ButtonRowWidget(entry.name, led_name)
            self.button_rows[entry.name] = row_widget
            self.widgets_by_name[entry.name] = row_widget
            if led_name is not None:
                self.widgets_by_name[led_name] = row_widget
            pair_layout.addWidget(row_widget, index // 2, index % 2)
        left_layout.addWidget(pair_group)

        switch_group = self._make_group_box("Switches")
        switch_layout = QtWidgets.QGridLayout(switch_group)
        switch_layout.setContentsMargins(10, 10, 10, 10)
        switch_layout.setSpacing(8)
        for index, entry in enumerate(self.cfg.switches):
            widget = NamedStateWidget(entry.name, "Val")
            self.widgets_by_name[entry.name] = widget
            switch_layout.addWidget(widget, index // 3, index % 3)
        left_layout.addWidget(switch_group)

        knob_group = self._make_group_box("Knobs")
        knob_layout = QtWidgets.QGridLayout(knob_group)
        knob_layout.setContentsMargins(10, 10, 10, 10)
        knob_layout.setSpacing(8)
        for index, entry in enumerate(self.cfg.knobs):
            widget = NamedStateWidget(entry.name, "Val")
            self.widgets_by_name[entry.name] = widget
            knob_layout.addWidget(widget, 0, index)
        left_layout.addWidget(knob_group)
        left_layout.addStretch(1)
        left_scroll.setWidget(left_wrap)

        right_scroll = QtWidgets.QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        right_wrap = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right_wrap)
        right_layout.setContentsMargins(4, 0, 0, 0)
        right_layout.setSpacing(10)

        status_leds = self._make_group_box("Status LEDs Tied To Switch Logic")
        status_leds_layout = QtWidgets.QGridLayout(status_leds)
        status_leds_layout.setContentsMargins(10, 10, 10, 10)
        status_leds_layout.setSpacing(8)

        extra_leds = self._make_group_box("Standalone LED Cluster")
        extra_leds_layout = QtWidgets.QGridLayout(extra_leds)
        extra_leds_layout.setContentsMargins(10, 10, 10, 10)
        extra_leds_layout.setSpacing(8)

        status_led_names = {
            "SW_LRF_LED",
            "SW_UnLOCK_Status_LED",
            "SW_STRELETS_CH1_Status_LED",
            "SW_STRELETS_CH2_Status_LED",
            "SW_CCE_Status_LED",
            "SW_Optics_Status_LED",
            "SW_Drives_Status_LED",
        }

        status_index = 0
        extra_index = 0
        for entry in self.cfg.button_leds:
            if entry.name in BUTTON_LED_BY_BUTTON.values():
                continue
            widget = NamedStateWidget(entry.name, "LED")
            self.widgets_by_name[entry.name] = widget
            if entry.name in status_led_names:
                status_leds_layout.addWidget(widget, status_index // 2, status_index % 2)
                status_index += 1
            else:
                extra_leds_layout.addWidget(widget, extra_index // 2, extra_index % 2)
                extra_index += 1

        plain_leds = self._make_group_box("Standalone Output LEDs")
        plain_leds_layout = QtWidgets.QGridLayout(plain_leds)
        plain_leds_layout.setContentsMargins(10, 10, 10, 10)
        plain_leds_layout.setSpacing(8)
        for index, entry in enumerate(self.cfg.leds):
            widget = NamedStateWidget(entry.name, "LED")
            self.widgets_by_name[entry.name] = widget
            plain_leds_layout.addWidget(widget, index // 2, index % 2)

        right_layout.addWidget(status_leds)
        right_layout.addWidget(extra_leds)
        right_layout.addWidget(plain_leds)
        right_layout.addStretch(1)
        right_scroll.setWidget(right_wrap)

        splitter.addWidget(left_scroll)
        splitter.addWidget(right_scroll)
        splitter.setSizes([900, 600])

        self.setStyleSheet(
            """
            QMainWindow { background: #0f1418; color: #ecf0f3; }
            QLabel { color: #ecf0f3; }
            QFrame#header {
                background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                                            stop:0 #18242d, stop:1 #0d3a45);
                border: 1px solid #284653;
                border-radius: 10px;
            }
            QLabel#hero { font-size: 24px; font-weight: 700; }
            QLabel#title { font-size: 14px; font-weight: 700; color: #f8fbfd; }
            QGroupBox {
                border: 1px solid #26323a;
                border-radius: 10px;
                margin-top: 14px;
                padding-top: 10px;
                font-weight: 700;
                color: #cdd6dd;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 4px 0 4px;
            }
            QFrame#card {
                background: #182026;
                border: 1px solid #2e3b45;
                border-radius: 8px;
            }
            QScrollArea { border: none; }
            """
        )

    def _make_group_box(self, title: str) -> QtWidgets.QGroupBox:
        return QtWidgets.QGroupBox(title)

    def show_error(self, message: str) -> None:
        self.status_label.setText(message)
        self.status_label.setStyleSheet("color:#ff7b72;")

    def show_status(self, message: str) -> None:
        self.status_label.setText(message)
        self.status_label.setStyleSheet("color:#2ec27e;")

    def refresh_header(self) -> None:
        if self.last_packet_at <= 0:
            return
        age = time.time() - self.last_packet_at
        self.packet_label.setText(f"Last packet: {age:0.1f}s ago")
        if age < 1.5:
            self.status_label.setText("Live traffic detected")
            self.status_label.setStyleSheet("color:#2ec27e;")
        elif age < 5.0:
            self.status_label.setText("Traffic idle")
            self.status_label.setStyleSheet("color:#ffb000;")
        else:
            self.status_label.setText("No recent packets")
            self.status_label.setStyleSheet("color:#ff7b72;")

    def handle_packet(self, payload: dict, source_ip: str) -> None:
        self.last_packet_at = time.time()
        packet_source = str(payload.get("source", "-"))
        packet_seq = self._coerce_int(payload.get("seq"))
        packet_type = str(payload.get("type", ""))

        if packet_type == "button_led_snapshot":
            self._handle_snapshot(payload, source_ip, packet_source, packet_seq)
        elif packet_type in {"button_led", "button_led_state"}:
            self._handle_single(payload, source_ip, packet_source, packet_seq)

    def _coerce_int(self, value: object) -> Optional[int]:
        if isinstance(value, bool):
            return int(value)
        if isinstance(value, (int, float)):
            return int(value)
        return None

    def _update_state(self, name: str, value: Optional[int], source_ip: str, source_name: str, seq: Optional[int]) -> None:
        state = self.states.setdefault(name, SignalState())
        changed = state.value != value
        state.value = value
        if changed or state.source_ip != source_ip or state.source_name != source_name:
            state.source_ip = source_ip
            state.source_name = source_name or "-"
            state.last_update = time.time()
            state.seq = seq
        self._refresh_widget(name)

    def _refresh_widget(self, name: str) -> None:
        state = self.states.get(name)
        if state is None:
            return
        if name in self.button_rows:
            self.button_rows[name].update_button(state)
            return
        button_name = next((button for button, led in BUTTON_LED_BY_BUTTON.items() if led == name), None)
        if button_name is not None and button_name in self.button_rows:
            self.button_rows[button_name].update_led(state)
            return
        widget = self.widgets_by_name.get(name)
        if isinstance(widget, NamedStateWidget):
            widget.update_state(state)

    def _handle_snapshot(self, payload: dict, source_ip: str, source_name: str, seq: Optional[int]) -> None:
        for section_name in ("buttons", "switches", "knobs", "leds"):
            section = payload.get(section_name)
            if not isinstance(section, dict):
                continue
            for name, item in section.items():
                if not isinstance(item, dict):
                    continue
                value = self._coerce_int(item.get("value"))
                if value is None:
                    continue
                canonical = canonical_led_name(name) if section_name == "leds" else name
                self._update_state(canonical, value, source_ip, source_name, seq)

    def _handle_single(self, payload: dict, source_ip: str, source_name: str, seq: Optional[int]) -> None:
        name = payload.get("name")
        value = self._coerce_int(payload.get("value"))
        if not isinstance(name, str) or value is None:
            return
        self._update_state(canonical_led_name(name), value, source_ip, source_name, seq)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Compact PyQt6 dashboard for UART panel telemetry")
    parser.add_argument(
        "--config",
        default="config.ini",
        help="Path to config.ini containing multicast and ID mappings",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    config_path = Path(args.config).resolve()
    if not config_path.exists():
        print(f"config not found: {config_path}", file=sys.stderr)
        return 1

    panel_config = load_panel_config(config_path)
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("UART Telemetry Dashboard")
    window = TelemetryDashboard(panel_config)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
