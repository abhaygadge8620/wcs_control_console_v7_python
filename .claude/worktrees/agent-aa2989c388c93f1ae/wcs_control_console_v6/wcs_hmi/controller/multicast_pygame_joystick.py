from __future__ import annotations

import json
import logging
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from wcs_hmi.config import JoystickSection

log = logging.getLogger("wcs_hmi.joystick.multicast")


@dataclass
class _MulticastJoystickState:
    axes: Dict[str, float] = field(default_factory=dict)
    thumbwheels: Dict[str, float] = field(default_factory=dict)
    buttons: Dict[str, int] = field(default_factory=dict)
    hats: Dict[str, Dict[str, int]] = field(default_factory=dict)
    connected: bool = False
    heartbeat: float | None = None
    last_heartbeat_monotonic_s: float | None = None
    last_packet_monotonic_s: float | None = None


class MulticastPygameJoystick:
    def __init__(self, cfg: JoystickSection) -> None:
        self._cfg = cfg
        self._state = _MulticastJoystickState()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._seen_button_names: set[str] = set()
        self._queued_button_edges: List[int] = []
        self._sock = self._create_socket()
        self._rx_thread = threading.Thread(target=self._rx_loop, name="joystick-multicast-rx", daemon=True)
        self._rx_thread.start()

    def _create_socket(self) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1 if bool(self._cfg.multicast_loopback) else 0)
        except OSError:
            pass
        try:
            sock.bind(("", int(self._cfg.multicast_port)))
        except OSError as e:
            try:
                sock.bind((str(self._cfg.multicast_group_addr), int(self._cfg.multicast_port)))
            except OSError:
                raise e

        try:
            log.info("Multicast joystick RX bound: %s", sock.getsockname())
        except Exception:
            pass

        group = socket.inet_aton(str(self._cfg.multicast_group_addr))
        iface_str = str(self._cfg.multicast_iface or "").strip()

        def _mreq_for(iface_ip: str) -> bytes:
            if iface_ip:
                return group + socket.inet_aton(iface_ip)
            return group + struct.pack("=I", socket.INADDR_ANY)

        joined_any = False
        join_targets = [iface_str] if iface_str else []
        join_targets.append("")
        seen_targets: set[str] = set()
        for target in join_targets:
            if target in seen_targets:
                continue
            seen_targets.add(target)
            try:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, _mreq_for(target))
                joined_any = True
                log.info("Joined joystick multicast group on iface=%s", target or "default")
            except OSError as e:
                if target:
                    log.warning("IP_ADD_MEMBERSHIP(%s) failed for joystick RX: %s", target, e)
                elif not joined_any:
                    raise
        if iface_str and joined_any:
            log.info("Joystick multicast RX will accept packets from configured and default interface memberships")
        sock.settimeout(0.25)
        return sock

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                payload, _addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                if not self._stop.is_set():
                    log.exception("Multicast joystick RX failed")
                break

            try:
                msg = json.loads(payload.decode("utf-8"))
            except Exception:
                log.debug("Ignoring invalid joystick multicast JSON", exc_info=True)
                continue

            now_s = float(time.monotonic())
            with self._lock:
                prev_buttons = dict(self._state.buttons)
                heartbeat_present = "heartbeat" in msg
                heartbeat = _coerce_float(msg.get("heartbeat"))
                self._state.axes = _coerce_float_map(msg.get("axes"))
                self._state.thumbwheels = _coerce_float_map(msg.get("thumbwheels"))
                self._state.buttons = _coerce_int_map(msg.get("buttons"))
                self._seen_button_names.update(str(name) for name in self._state.buttons.keys())
                index_map = self._button_index_map_locked()
                for name, value in self._state.buttons.items():
                    if int(value) and not int(prev_buttons.get(name, 0) or 0):
                        idx = index_map.get(str(name))
                        if idx is not None:
                            self._queued_button_edges.append(int(idx))
                self._state.hats = _coerce_hat_map(msg.get("hats"))
                self._state.connected = bool(msg.get("connected", False))
                self._state.heartbeat = heartbeat
                if heartbeat_present:
                    self._state.last_heartbeat_monotonic_s = now_s
                self._state.last_packet_monotonic_s = now_s

    def get_init(self) -> bool:
        return not self._stop.is_set()

    def get_name(self) -> str:
        return "Multicast UDP Joystick"

    def get_axis(self, axis_idx: int) -> float:
        with self._lock:
            if not self._is_connected_locked():
                return 0.0
            axes = [
                float(self._state.axes.get("x", 0.0)),
                float(self._state.axes.get("y", 0.0)),
                float(self._state.thumbwheels.get("thumb_a", 0.0)),
                float(self._state.thumbwheels.get("thumb_b", 0.0)),
                float(self._state.thumbwheels.get("thumb_c", 0.0)),
            ]
        if 0 <= int(axis_idx) < len(axes):
            return max(-1.0, min(1.0, float(axes[int(axis_idx)])))
        return 0.0

    def get_numbuttons(self) -> int:
        with self._lock:
            index_map = self._button_index_map_locked()
        if not index_map:
            return 0
        return max(index_map.values()) + 1

    def get_button(self, button_idx: int) -> int:
        with self._lock:
            if not self._is_connected_locked():
                return 0
            buttons = dict(self._state.buttons)
            index_map = self._button_index_map_locked()
        for name, idx in index_map.items():
            if int(idx) == int(button_idx):
                return 1 if int(buttons.get(name, 0)) else 0
        return 0

    def consume_button_edges(self) -> List[int]:
        with self._lock:
            edges = list(self._queued_button_edges)
            self._queued_button_edges.clear()
        return edges

    def get_hat(self, hat_idx: int) -> Tuple[int, int]:
        with self._lock:
            if not self._is_connected_locked():
                return (0, 0)
            hats = sorted(self._state.hats.items(), key=lambda item: item[0])
            if 0 <= int(hat_idx) < len(hats):
                hat = hats[int(hat_idx)][1]
                return (int(hat.get("x", 0)), int(hat.get("y", 0)))
        return (0, 0)

    def get_numhats(self) -> int:
        with self._lock:
            return len(self._state.hats)

    def is_connected(self) -> bool:
        with self._lock:
            return self._is_connected_locked()

    def _is_connected_locked(self) -> bool:
        now_s = float(time.monotonic())
        stale_s = self._stale_timeout_s()
        last_packet = self._state.last_packet_monotonic_s
        last_heartbeat = self._state.last_heartbeat_monotonic_s
        connected = bool(self._state.connected)
        if not connected:
            return False
        if last_heartbeat is not None and (now_s - float(last_heartbeat)) <= stale_s:
            return True
        if last_heartbeat is None and last_packet is not None and (now_s - float(last_packet)) <= stale_s:
            return True
        return False

    def _stale_timeout_s(self) -> float:
        return max(0.1, float(self._cfg.multicast_staleness_ms) / 1000.0)

    def status_text(self) -> str:
        with self._lock:
            connected_field = bool(self._state.connected)
            heartbeat = self._state.heartbeat
            last_heartbeat = self._state.last_heartbeat_monotonic_s
            last_packet = self._state.last_packet_monotonic_s
            age_ref = last_heartbeat if last_heartbeat is not None else last_packet
        if self.is_connected():
            age_ms = 0 if age_ref is None else int(max(0.0, (time.monotonic() - float(age_ref)) * 1000.0))
            hb_text = "" if heartbeat is None else f" heartbeat={heartbeat:.3f}"
            return f"CONNECTED {self._cfg.multicast_group_addr}:{self._cfg.multicast_port} age={age_ms}ms{hb_text}".strip()
        if age_ref is None:
            return f"WAITING {self._cfg.multicast_group_addr}:{self._cfg.multicast_port}"
        age_ms = int(max(0.0, (time.monotonic() - float(age_ref)) * 1000.0))
        state = "STALE" if connected_field else "DISCONNECTED"
        return f"{state} {self._cfg.multicast_group_addr}:{self._cfg.multicast_port} age={age_ms}ms"

    def quit(self) -> None:
        self._stop.set()
        try:
            self._sock.close()
        except Exception:
            pass
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)

    def _button_index_map_locked(self) -> Dict[str, int]:
        names = {str(name) for name in self._seen_button_names}
        names.update(str(name) for name in self._state.buttons.keys())
        if not names:
            return {}
        return _button_index_map({name: 0 for name in names})


def _coerce_float(value: object) -> float | None:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _coerce_float_map(value: object) -> Dict[str, float]:
    if not isinstance(value, dict):
        return {}
    result: Dict[str, float] = {}
    for k, v in value.items():
        fv = _coerce_float(v)
        if fv is not None:
            result[str(k)] = fv
    return result


def _coerce_int_map(value: object) -> Dict[str, int]:
    if not isinstance(value, dict):
        return {}
    result: Dict[str, int] = {}
    for k, v in value.items():
        try:
            result[str(k)] = int(v)
        except (TypeError, ValueError):
            continue
    return result


def _coerce_hat_map(value: object) -> Dict[str, Dict[str, int]]:
    if not isinstance(value, dict):
        return {}
    result: Dict[str, Dict[str, int]] = {}
    for name, hat in value.items():
        if not isinstance(hat, dict):
            continue
        try:
            result[str(name)] = {"x": int(hat.get("x", 0)), "y": int(hat.get("y", 0))}
        except (TypeError, ValueError):
            continue
    return result


def _button_index_map(buttons: Dict[str, int]) -> Dict[str, int]:
    numeric: List[Tuple[int, str]] = []
    non_numeric: List[str] = []
    for name in buttons.keys():
        suffix = str(name).split("_")[-1]
        try:
            numeric.append((int(suffix), str(name)))
        except ValueError:
            non_numeric.append(str(name))
    numeric.sort(key=lambda item: item[0])
    non_numeric.sort()

    result: Dict[str, int] = {name: idx for idx, name in numeric}
    next_idx = (max((idx for idx, _name in numeric), default=0) + 1) if numeric else 0
    for name in non_numeric:
        result[name] = next_idx
        next_idx += 1
    return result
