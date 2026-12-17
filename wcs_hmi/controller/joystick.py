from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from PyQt6.QtCore import QObject, pyqtSignal

from wcs_hmi.config import AppConfig
from wcs_hmi.wcs_log.event_log import EventLog

log = logging.getLogger("wcs_hmi.joystick")


@dataclass(frozen=True)
class JoystickCommand:
    command: str
    axis: str


class JoystickController(QObject):
    command_requested = pyqtSignal(object)  # JoystickCommand
    axis_moved = pyqtSignal(str, float)  # axis_name, value [-1..1]
    axis_sampled = pyqtSignal(str, float, float)  # axis_name, raw_value, filtered_value
    connected_changed = pyqtSignal(bool, str)  # connected, description
    button_pressed = pyqtSignal(int)  # button_index (rising edge)

    def __init__(self, cfg: AppConfig, event_log: EventLog) -> None:
        super().__init__()
        self._cfg = cfg
        self._event_log = event_log
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._connected = False
        self._desc = ""
        self._axis_debug_last_logged: Dict[str, float] = {"PAN": 0.0, "TILT": 0.0}

    def start(self) -> None:
        if not self._cfg.joystick.enabled:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="joystick", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def status(self) -> tuple[bool, str]:
        return bool(self._connected), str(self._desc or "")

    def _loop(self) -> None:
        poll_dt = 1.0 / max(5, int(self._cfg.joystick.poll_hz))
        reconnect_dt = min(1.0, max(0.1, poll_dt * 10.0))
        joystick_type = _get_backend_type(self._cfg)
        log.info(f"Joystick backend selected: {joystick_type}")
        pygame = None
        if joystick_type == "HID":
            try:
                import pygame as pygame_module
            except Exception:
                self._set_connected(False, "pygame not installed")
                return
            pygame = pygame_module
            pygame.init()
            pygame.joystick.init()

        js = None
        prev_buttons: Dict[int, bool] = {}
        js_instance_id = None
        try:
            while not self._stop.is_set():
                if js is None or not js.get_init():
                    try:
                        js, js_instance_id = self._create_joystick(pygame, joystick_type)
                        self._update_runtime_connection(js)
                        if self._connected:
                            self._event_log.info(f"Joystick connected: {js.get_name()}")
                            log.info(f"Joystick connected via {joystick_type}: {js.get_name()}")
                    except Exception as e:
                        self._set_connected(False, f"Joystick error: {e}")
                        log.warning(f"Joystick init failed via {joystick_type}: {e}")
                        time.sleep(reconnect_dt)
                        continue

                if joystick_type == "HID" and pygame is not None:
                    try:
                        pygame.event.pump()
                    except Exception:
                        time.sleep(0.25)
                        continue

                    js, js_instance_id = self._handle_hid_hotplug(pygame, js, js_instance_id, reconnect_dt)
                    if js is None:
                        prev_buttons = {}
                        continue

                self._update_runtime_connection(js)

                self._emit_axis("PAN", js, self._cfg.joystick_pan.axis_index, self._cfg.joystick_pan.invert, self._axis_deadband("PAN"))
                self._emit_axis("TILT", js, self._cfg.joystick_tilt.axis_index, self._cfg.joystick_tilt.invert, self._axis_deadband("TILT"))
                prev_buttons = self._emit_button_events(js, prev_buttons)
                time.sleep(poll_dt)
        finally:
            self._close_joystick(js)

    def _create_joystick(self, pygame: "object", joystick_type: str) -> Tuple["object", Optional[int]]:
        if joystick_type == "APEM":
            from wcs_hmi.controller.can_pygame_joystick import CanPygameJoystick

            return CanPygameJoystick(), None
        if joystick_type == "MULTICAST_UDP":
            from wcs_hmi.controller.multicast_pygame_joystick import MulticastPygameJoystick

            return MulticastPygameJoystick(self._cfg.joystick), None

        if pygame.joystick.get_count() <= self._cfg.joystick.device_index:
            raise RuntimeError("No joystick")
        js = pygame.joystick.Joystick(self._cfg.joystick.device_index)
        js.init()
        try:
            instance_id = js.get_instance_id()
        except Exception:
            instance_id = None
        return js, instance_id

    def _handle_hid_hotplug(
        self,
        pygame: "object",
        js: "object",
        js_instance_id: Optional[int],
        reconnect_dt: float,
    ) -> Tuple[Optional["object"], Optional[int]]:
        # Plug-and-play: detect hotplug events where supported (pygame2), and also
        # fall back to a periodic count check for older builds.
        try:
            ev_add = getattr(pygame, "JOYDEVICEADDED", None)
            ev_rem = getattr(pygame, "JOYDEVICEREMOVED", None)
            if ev_add is not None or ev_rem is not None:
                want = [e for e in (ev_add, ev_rem) if e is not None]
                for ev in pygame.event.get(want):
                    if ev.type == ev_add:
                        if not self._connected:
                            return None, None
                    elif ev.type == ev_rem:
                        inst = getattr(ev, "instance_id", None)
                        if js_instance_id is not None and inst is not None and int(inst) == int(js_instance_id):
                            self._set_connected(False, "Joystick removed")
                            return None, None
        except Exception:
            pass

        try:
            if pygame.joystick.get_count() <= self._cfg.joystick.device_index:
                self._set_connected(False, "No joystick")
                time.sleep(reconnect_dt)
                return None, None
        except Exception:
            pass

        return js, js_instance_id

    def _emit_button_events(self, js: "object", prev_buttons: Dict[int, bool]) -> Dict[int, bool]:
        edge_indices: set[int] = set()
        consume_edges = getattr(js, "consume_button_edges", None)
        if callable(consume_edges):
            try:
                edge_indices = {int(idx) for idx in consume_edges()}
            except Exception:
                edge_indices = set()

        cur_buttons: Dict[int, bool] = {}
        try:
            n_btn = int(js.get_numbuttons())
        except Exception:
            n_btn = 0
        for i in range(n_btn):
            try:
                cur_buttons[i] = bool(js.get_button(i))
            except Exception:
                cur_buttons[i] = False

        for i, pressed in cur_buttons.items():
            was = prev_buttons.get(i, False)
            if (pressed and not was) or (i in edge_indices):
                try:
                    self.button_pressed.emit(i)
                except RuntimeError:
                    return cur_buttons
                log.info(f"Joystick button pressed: index={i}")
                mapping = self._cfg.joystick_buttons.get(i)
                if mapping:
                    cmd, axis = _parse_button_mapping(mapping)
                    if cmd and axis:
                        log.info(f"Joystick mapped command: button={i} command={cmd} axis={axis}")
                        try:
                            self.command_requested.emit(JoystickCommand(command=cmd, axis=axis))
                        except RuntimeError:
                            return cur_buttons
        return cur_buttons

    def _close_joystick(self, js: Optional["object"]) -> None:
        if js is None:
            return
        try:
            js.quit()
        except Exception:
            pass

    def _update_runtime_connection(self, js: "object") -> None:
        is_connected = getattr(js, "is_connected", None)
        status_text = getattr(js, "status_text", None)
        if callable(is_connected):
            try:
                connected = bool(is_connected())
            except Exception:
                connected = self._connected
            desc = ""
            if callable(status_text):
                try:
                    desc = str(status_text()).strip()
                except Exception:
                    desc = ""
            if not desc:
                desc = js.get_name() if connected else "Joystick disconnected"
            self._set_connected(connected, desc)

    def _emit_axis(self, axis_name: str, js: "object", axis_idx: int, invert: bool, deadband: float) -> None:
        try:
            raw_v = float(js.get_axis(axis_idx))
        except Exception:
            return
        v = raw_v
        if invert:
            v = -v
            raw_v = -raw_v
        if abs(v) < deadband:
            v = 0.0
        raw_v = max(-1.0, min(1.0, raw_v))
        v = max(-1.0, min(1.0, v))
        self._log_axis_debug(axis_name, v)
        try:
            self.axis_sampled.emit(axis_name, raw_v, v)
            self.axis_moved.emit(axis_name, v)
        except RuntimeError:
            return

    def _set_connected(self, connected: bool, desc: str) -> None:
        if connected != self._connected or desc != self._desc:
            self._connected = connected
            self._desc = desc
            try:
                self.connected_changed.emit(connected, desc)
            except RuntimeError:
                return
            log.info(f"Joystick status: connected={connected} desc={desc}")

    def _log_axis_debug(self, axis_name: str, value: float) -> None:
        prev = float(self._axis_debug_last_logged.get(axis_name, 0.0))
        if value == 0.0 and prev == 0.0:
            return
        if value == 0.0 or prev == 0.0 or abs(value - prev) >= 0.2:
            log.info(f"Joystick axis {axis_name}={value:.2f}")
            self._axis_debug_last_logged[axis_name] = value

    def _axis_deadband(self, axis_name: str) -> float:
        axis_cfg = self._cfg.joystick_pan if str(axis_name).upper() == "PAN" else self._cfg.joystick_tilt
        return max(0.0, float(getattr(axis_cfg, "deadband", 0.0)))


def _parse_button_mapping(s: str) -> Tuple[Optional[str], Optional[str]]:
    s = (s or "").strip()
    if not s or ":" not in s:
        return None, None
    cmd, axis = s.split(":", 1)
    cmd = cmd.strip()
    axis = axis.strip().upper()
    if not cmd or axis not in ("PAN", "TILT", "BOTH"):
        return None, None
    return cmd, axis


def _get_backend_type(cfg: AppConfig) -> str:
    value = str(getattr(cfg.joystick, "joystick_type", "APEM") or "").strip().upper()
    if value not in {"APEM", "HID", "MULTICAST_UDP"}:
        return "APEM"
    return value
