import json
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Optional

from modules.tracker_telemetry_publisher import PUBLISH_SOURCE


TRANSPORT_MAGIC = 0x4C435531
TRANSPORT_HEADER_LEN = 24
DEFAULT_CAMERA_GROUP_ADDR = "239.255.2.4"
DEFAULT_CAMERA_PORT = 50104
DEFAULT_DRIVE_GROUP_ADDR = "239.255.0.1"
DEFAULT_DRIVE_PORT = 50100
DEFAULT_IMU_GROUP_ADDR = "239.255.0.2"
DEFAULT_IMU_PORT = 50000


def _parse_json_payload(datagram: bytes) -> Optional[dict]:
    if not datagram:
        return None

    if datagram[:1] == b"{":
        try:
            return json.loads(datagram.decode("utf-8", errors="ignore"))
        except Exception:
            return None

    if len(datagram) >= TRANSPORT_HEADER_LEN:
        try:
            magic, _version, _topic_id, _seq, _ts_ms, payload_len = struct.unpack(
                "!IHHIQI", datagram[:TRANSPORT_HEADER_LEN]
            )
            if magic == TRANSPORT_MAGIC and payload_len > 0:
                payload = datagram[TRANSPORT_HEADER_LEN:TRANSPORT_HEADER_LEN + payload_len]
                return json.loads(payload.decode("utf-8", errors="ignore"))
        except Exception:
            pass

    try:
        return json.loads(datagram.decode("utf-8", errors="ignore"))
    except Exception:
        return None


def _coerce_axis(value) -> Optional[int]:
    if value is None or isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return int(value)
    if isinstance(value, str):
        stripped = value.strip().upper()
        if stripped.isdigit():
            return int(stripped)
        if stripped == "PAN":
            return 2
        if stripped == "TILT":
            return 1
    return None


def _extract_position_deg(payload: dict) -> Optional[float]:
    angle_feedback = _maybe_float(payload.get("angle_feedback"))
    if angle_feedback is not None:
        return angle_feedback / 100.0
    return _maybe_float(payload.get("pos_mm"))


def _maybe_float(value) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        return float(value)
    except Exception:
        return None


def _maybe_int(value) -> Optional[int]:
    if value is None or isinstance(value, bool):
        return None
    try:
        return int(value)
    except Exception:
        return None


def _create_multicast_socket(group_addr: str, port: int) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    except Exception:
        pass
    sock.bind(("", int(port)))
    mreq = struct.pack("4sl", socket.inet_aton(str(group_addr)), socket.INADDR_ANY)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    sock.settimeout(0.5)
    return sock


@dataclass
class TelemetrySnapshot:
    pan_deg: float = 0.0
    tilt_deg: float = 0.0
    updated_ms: float = 0.0


@dataclass
class TrackerTelemetrySnapshot:
    active: bool = False
    track_cam_id: int = 0
    tracker_ret_x: int = 0
    tracker_ret_y: int = 0
    tracker_bb_w: int = 0
    tracker_bb_h: int = 0
    tracker_pan_err: int = 0
    tracker_tilt_err: int = 0
    pan_deg: float = 0.0
    tilt_deg: float = 0.0
    tracker_pan_offset_deg: float = 0.0
    tracker_tilt_offset_deg: float = 0.0
    thermal_ret_x: int = 0
    thermal_ret_y: int = 0
    thermal_fov_deg: float = 0.0
    low_light_ret_x: int = 0
    low_light_ret_y: int = 0
    low_light_fov_deg: float = 0.0
    day_ret_x: int = 0
    day_ret_y: int = 0
    day_fov_deg: float = 0.0
    updated_ms: float = 0.0


@dataclass
class DriveAxisStateSnapshot:
    has_motion_params: int = 0
    velocity: float = 0.0
    accel: float = 0.0
    decel: float = 0.0
    target_deg: float = 0.0
    target_pos: float = 0.0
    last_update_ms: float = 0.0

    def as_dict(self) -> dict:
        return {
            "has_motion_params": int(self.has_motion_params),
            "velocity": float(self.velocity),
            "accel": float(self.accel),
            "decel": float(self.decel),
            "target_deg": float(self.target_deg),
            "target_pos": float(self.target_pos),
            "last_update_ms": float(self.last_update_ms),
        }


class DriveMulticastTelemetryReceiver:
    def __init__(
        self,
        group_addr: str = DEFAULT_DRIVE_GROUP_ADDR,
        port: int = DEFAULT_DRIVE_PORT,
        axis_tilt: int = 1,
        axis_pan: int = 2,
    ):
        self.axis_tilt = axis_tilt
        self.axis_pan = axis_pan
        self._snapshot = TelemetrySnapshot()
        self._pan_axis_state = DriveAxisStateSnapshot()
        self._tilt_axis_state = DriveAxisStateSnapshot()
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = _create_multicast_socket(group_addr, port)

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            self._sock.close()
        except Exception:
            pass

    def _loop(self):
        while not self._stop_event.is_set():
            try:
                datagram, _addr = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.01)
                continue

            payload = _parse_json_payload(datagram)
            if not isinstance(payload, dict):
                continue

            body = payload.get("body") if isinstance(payload.get("body"), dict) else payload
            axis = _coerce_axis(body.get("axis"))
            packet_type = body.get("type") if isinstance(body.get("type"), str) else payload.get("type")
            if axis is None or not isinstance(packet_type, str) or packet_type.strip().lower() != "continuous":
                continue

            position_deg = _extract_position_deg(body)
            if position_deg is None:
                continue

            now_ms = time.time() * 1000.0
            with self._lock:
                if axis == self.axis_tilt:
                    self._snapshot.tilt_deg = position_deg
                    self._snapshot.updated_ms = now_ms
                    self._tilt_axis_state.target_deg = position_deg
                    self._tilt_axis_state.last_update_ms = now_ms
                elif axis == self.axis_pan:
                    self._snapshot.pan_deg = position_deg
                    self._snapshot.updated_ms = now_ms
                    self._pan_axis_state.target_deg = position_deg
                    self._pan_axis_state.last_update_ms = now_ms

    def get_snapshot(self) -> TelemetrySnapshot:
        with self._lock:
            return TelemetrySnapshot(
                pan_deg=self._snapshot.pan_deg,
                tilt_deg=self._snapshot.tilt_deg,
                updated_ms=self._snapshot.updated_ms,
            )

    def get_drive_axis_states(self) -> dict:
        with self._lock:
            return {
                "pan": self._pan_axis_state.as_dict(),
                "tilt": self._tilt_axis_state.as_dict(),
            }


class CameraMulticastTelemetryReceiver:
    def __init__(self, group_addr: str = DEFAULT_CAMERA_GROUP_ADDR, port: int = DEFAULT_CAMERA_PORT):
        self._tracker_snapshot = TrackerTelemetrySnapshot()
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = _create_multicast_socket(group_addr, port)

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            self._sock.close()
        except Exception:
            pass

    def _loop(self):
        while not self._stop_event.is_set():
            try:
                datagram, _addr = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.01)
                continue

            payload = _parse_json_payload(datagram)
            if not isinstance(payload, dict):
                continue

            body = payload.get("body") if isinstance(payload.get("body"), dict) else payload
            packet_type = body.get("type") if isinstance(body.get("type"), str) else payload.get("type")
            if not isinstance(packet_type, str) or packet_type.strip().lower() != "tracker_telemetry":
                continue
            if str(body.get("source") or payload.get("source") or "") == PUBLISH_SOURCE:
                continue

            tracker_ret_x = _maybe_int(body.get("tracker_ret_x")) or 0
            tracker_ret_y = _maybe_int(body.get("tracker_ret_y")) or 0
            tracker_bb_w = _maybe_int(body.get("tracker_bb_w")) or 0
            tracker_bb_h = _maybe_int(body.get("tracker_bb_h")) or 0
            tracker_pan_err = _maybe_int(body.get("tracker_pan_err")) or 0
            tracker_tilt_err = _maybe_int(body.get("tracker_tilt_err")) or 0
            tracker_enable_mode = _maybe_int(body.get("tracker_enable_mode")) or 0
            track_cam_id = _maybe_int(body.get("track_cam_id")) or 0
            low_light_ret_x = _maybe_int(body.get("low_light_ret_x")) or 0
            low_light_ret_y = _maybe_int(body.get("low_light_ret_y")) or 0
            low_light_fov_deg = _maybe_float(body.get("low_light_fov_deg")) or 0.0
            day_ret_x = _maybe_int(body.get("day_ret_x")) or 0
            day_ret_y = _maybe_int(body.get("day_ret_y")) or 0
            day_fov_deg = _maybe_float(body.get("day_fov_deg")) or 0.0

            active = bool(
                tracker_enable_mode
                or tracker_bb_w > 0
                or tracker_bb_h > 0
                or tracker_ret_x > 0
                or tracker_ret_y > 0
            )
            now_ms = time.time() * 1000.0
            with self._lock:
                self._tracker_snapshot = TrackerTelemetrySnapshot(
                    active=active,
                    track_cam_id=track_cam_id,
                    tracker_ret_x=tracker_ret_x,
                    tracker_ret_y=tracker_ret_y,
                    tracker_bb_w=tracker_bb_w,
                    tracker_bb_h=tracker_bb_h,
                    tracker_pan_err=tracker_pan_err,
                    tracker_tilt_err=tracker_tilt_err,
                    pan_deg=0.0 if _maybe_float(body.get("pan_deg")) is None else float(body.get("pan_deg")),
                    tilt_deg=0.0 if _maybe_float(body.get("tilt_deg")) is None else float(body.get("tilt_deg")),
                    tracker_pan_offset_deg=0.0 if _maybe_float(body.get("tracker_pan_offset_deg")) is None else float(body.get("tracker_pan_offset_deg")),
                    tracker_tilt_offset_deg=0.0 if _maybe_float(body.get("tracker_tilt_offset_deg")) is None else float(body.get("tracker_tilt_offset_deg")),
                    thermal_ret_x=_maybe_int(body.get("thermal_ret_x")) or 0,
                    thermal_ret_y=_maybe_int(body.get("thermal_ret_y")) or 0,
                    thermal_fov_deg=_maybe_float(body.get("thermal_fov_deg")) or 0.0,
                    low_light_ret_x=low_light_ret_x,
                    low_light_ret_y=low_light_ret_y,
                    low_light_fov_deg=low_light_fov_deg,
                    day_ret_x=day_ret_x,
                    day_ret_y=day_ret_y,
                    day_fov_deg=day_fov_deg,
                    updated_ms=now_ms,
                )

    def get_tracker_snapshot(self) -> TrackerTelemetrySnapshot:
        with self._lock:
            return TrackerTelemetrySnapshot(
                active=self._tracker_snapshot.active,
                track_cam_id=self._tracker_snapshot.track_cam_id,
                tracker_ret_x=self._tracker_snapshot.tracker_ret_x,
                tracker_ret_y=self._tracker_snapshot.tracker_ret_y,
                tracker_bb_w=self._tracker_snapshot.tracker_bb_w,
                tracker_bb_h=self._tracker_snapshot.tracker_bb_h,
                tracker_pan_err=self._tracker_snapshot.tracker_pan_err,
                tracker_tilt_err=self._tracker_snapshot.tracker_tilt_err,
                pan_deg=self._tracker_snapshot.pan_deg,
                tilt_deg=self._tracker_snapshot.tilt_deg,
                tracker_pan_offset_deg=self._tracker_snapshot.tracker_pan_offset_deg,
                tracker_tilt_offset_deg=self._tracker_snapshot.tracker_tilt_offset_deg,
                thermal_ret_x=self._tracker_snapshot.thermal_ret_x,
                thermal_ret_y=self._tracker_snapshot.thermal_ret_y,
                thermal_fov_deg=self._tracker_snapshot.thermal_fov_deg,
                low_light_ret_x=self._tracker_snapshot.low_light_ret_x,
                low_light_ret_y=self._tracker_snapshot.low_light_ret_y,
                low_light_fov_deg=self._tracker_snapshot.low_light_fov_deg,
                day_ret_x=self._tracker_snapshot.day_ret_x,
                day_ret_y=self._tracker_snapshot.day_ret_y,
                day_fov_deg=self._tracker_snapshot.day_fov_deg,
                updated_ms=self._tracker_snapshot.updated_ms,
            )


class ImuMulticastReceiver:
    def __init__(self, group_addr: str = DEFAULT_IMU_GROUP_ADDR, port: int = DEFAULT_IMU_PORT):
        self._payload = {}
        self._updated_ms = 0.0
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = _create_multicast_socket(group_addr, port)

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            self._sock.close()
        except Exception:
            pass

    def _loop(self):
        while not self._stop_event.is_set():
            try:
                datagram, _addr = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.01)
                continue

            payload = _parse_json_payload(datagram)
            if not isinstance(payload, dict):
                continue

            body = payload.get("body") if isinstance(payload.get("body"), dict) else payload
            with self._lock:
                self._payload = dict(body)
                self._updated_ms = time.time() * 1000.0

    def get_snapshot(self) -> dict:
        with self._lock:
            out = dict(self._payload)
            out["updated_ms"] = float(self._updated_ms)
            return out
