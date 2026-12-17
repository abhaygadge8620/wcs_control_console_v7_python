import json
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

try:
    import fcntl
except ImportError:
    fcntl = None

from modules.tracker_telemetry_publisher import PUBLISH_SOURCE


TRANSPORT_MAGIC = 0x4C435531
TRANSPORT_HEADER_LEN = 24
UMC_MAGIC = 0x554D4331
UMC_HEADER_LEN = 26
DEFAULT_CAMERA_GROUP_ADDR = "239.255.2.4"
DEFAULT_CAMERA_PORT = 50104
DEFAULT_DRIVE_GROUP_ADDR = "239.255.0.1"
DEFAULT_DRIVE_PORT = 50100
DEFAULT_IMU_GROUP_ADDR = "239.255.0.2"
DEFAULT_IMU_PORT = 50000
DEFAULT_WCS_STATUS_GROUP_ADDR = "239.255.2.7"
DEFAULT_WCS_STATUS_PORT = 50107
DEFAULT_WCS_STATUS_STALENESS_MS = 2000
DEFAULT_CCE_STATUS_GROUP_ADDR = "239.255.0.8"
DEFAULT_CCE_STATUS_PORT = 50108
DEFAULT_CCE_STATUS_STALENESS_MS = 2000
SIOCGIFADDR = 0x8915


def _parse_json_payload(datagram: bytes) -> Optional[dict]:
    payload = _parse_transport_payload(datagram)
    if payload is not None:
        return payload

    try:
        return json.loads(datagram.decode("utf-8", errors="ignore"))
    except Exception:
        return None


def _parse_transport_payload(datagram: bytes) -> Optional[dict]:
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

    if len(datagram) >= UMC_HEADER_LEN:
        try:
            magic, _version, _flags, header_len, topic_len, payload_len, _ts_ms, _seq = struct.unpack(
                "!IBBHHIQI",
                datagram[:UMC_HEADER_LEN],
            )
            if magic == UMC_MAGIC and payload_len > 0:
                payload = datagram[header_len:header_len + payload_len]
                return json.loads(payload.decode("utf-8", errors="ignore"))
        except Exception:
            pass

    return None


def _parse_transport_topic_and_payload(datagram: bytes) -> tuple[Optional[str], Optional[dict]]:
    if not datagram:
        return None, None

    if datagram[:1] == b"{":
        payload = _parse_transport_payload(datagram)
        return None, payload

    if len(datagram) >= UMC_HEADER_LEN:
        try:
            magic, _version, _flags, header_len, topic_len, payload_len, _ts_ms, _seq = struct.unpack(
                "!IBBHHIQI",
                datagram[:UMC_HEADER_LEN],
            )
            if magic == UMC_MAGIC and topic_len > 0 and payload_len > 0:
                topic_start = UMC_HEADER_LEN
                topic_end = topic_start + topic_len
                payload_start = header_len
                payload_end = payload_start + payload_len
                topic = datagram[topic_start:topic_end].decode("utf-8", errors="ignore").strip()
                payload = json.loads(datagram[payload_start:payload_end].decode("utf-8", errors="ignore"))
                return topic, payload
        except Exception:
            pass

    return None, _parse_transport_payload(datagram)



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


def _maybe_bool(value) -> Optional[bool]:
    if value is None:
        return None
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().upper()
        if normalized in {"1", "TRUE", "YES", "ON", "OK", "CONNECTED", "ONLINE", "UP", "ACTIVE", "ENABLED"}:
            return True
        if normalized in {"0", "FALSE", "NO", "OFF", "LOST", "DISCONNECTED", "DOWN", "INACTIVE", "DISABLED"}:
            return False
    return None


def _extract_mapping(payload: dict, *keys: str) -> dict:
    for key in keys:
        value = payload.get(key)
        if isinstance(value, dict):
            return value
    return {}


def _extract_text(payload: dict, *keys: str, default: str = "") -> str:
    for key in keys:
        value = payload.get(key)
        if value is None:
            continue
        text = str(value).strip()
        if text:
            return text
    return default


def _iface_ipv4_address(iface_name: str) -> Optional[str]:
    if not iface_name:
        return None
    if fcntl is None:
        return None
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        ifreq = struct.pack("256s", iface_name[:15].encode("utf-8", errors="ignore"))
        result = fcntl.ioctl(sock.fileno(), SIOCGIFADDR, ifreq)
        return socket.inet_ntoa(result[20:24])
    except OSError:
        return None
    finally:
        try:
            sock.close()
        except Exception:
            pass


def _resolve_iface_name_and_ip(iface: str = "") -> tuple[str, str]:
    iface_text = str(iface).strip()
    if not iface_text:
        return "", ""

    try:
        socket.inet_aton(iface_text)
        iface_ip = iface_text
        iface_name = ""
        for _index, candidate_name in socket.if_nameindex():
            candidate_ip = _iface_ipv4_address(candidate_name)
            if candidate_ip == iface_ip:
                iface_name = candidate_name
                break
        return iface_name, iface_ip
    except OSError:
        iface_name = iface_text
        return iface_name, _iface_ipv4_address(iface_name) or ""


def _ipv4_membership_candidates(iface: str = "") -> list[str]:
    candidates: list[str] = []

    _iface_name, iface_ip = _resolve_iface_name_and_ip(iface)
    if iface_ip:
        # When a specific interface IP is configured, join only on that interface
        # so multicast routing on other dev-network links does not interfere.
        return [iface_ip]

    try:
        hostname = socket.gethostname()
        for family, _socktype, _proto, _canonname, sockaddr in socket.getaddrinfo(hostname, None, socket.AF_INET):
            if family != socket.AF_INET:
                continue
            addr = str(sockaddr[0]).strip()
            if addr and not addr.startswith("127."):
                candidates.append(addr)
    except Exception:
        pass

    candidates.append("0.0.0.0")

    unique: list[str] = []
    seen = set()
    for candidate in candidates:
        if candidate in seen:
            continue
        seen.add(candidate)
        unique.append(candidate)
    return unique


def _create_multicast_socket(group_addr: str, port: int, iface: str = "") -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    except Exception:
        pass
    iface_name, iface_ip = _resolve_iface_name_and_ip(iface)
    if iface_name:
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface_name.encode("utf-8") + b"\0")
        except OSError:
            pass
    try:
        sock.bind(("", int(port)))
    except OSError:
        sock.bind((str(group_addr), int(port)))
    group = socket.inet_aton(str(group_addr))
    joined = False
    for candidate in _ipv4_membership_candidates(iface_ip or iface):
        try:
            iface_addr = socket.inet_aton(candidate) if candidate != "0.0.0.0" else struct.pack("=I", socket.INADDR_ANY)
            mreq = group + iface_addr
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            joined = True
        except OSError:
            continue
    if not joined:
        try:
            mreq = group + struct.pack("=I", socket.INADDR_ANY)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        except OSError:
            sock.close()
            raise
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
    camera_id: int = 0
    track_cam_id: int = 0
    track_mode: int = 0
    track_type: int = 0
    detection_mode: int = 0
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
    lrf_range_m: float = 0.0
    updated_ms: float = 0.0
    owl_timestamp_us: int = 0
    camera_timestamp_us: int = 0
    tracker_time_us: int = 0
    trk_latency_us: int = 0
    tracker_valid: Optional[bool] = None
    tracker_status: Optional[str] = None
    tracker_age_ms: Optional[int] = None
    tracker_frame_id: Optional[int] = None
    tracker_confidence: Optional[float] = None
    tracker_camera_id: Optional[int] = None
    tracker_camera_key: Optional[str] = None
    tracker_hfov_deg: Optional[float] = None
    tracker_vfov_deg: Optional[float] = None
    tracker_pixel_dx: Optional[float] = None
    tracker_pixel_dy: Optional[float] = None
    tracker_raw_pan_offset_deg: Optional[float] = None
    tracker_raw_tilt_offset_deg: Optional[float] = None
    tracker_publish_reason: Optional[str] = None


@dataclass
class WcsStatusSnapshot:
    system_condition: str = "UNKNOWN"
    system_reason: str = ""
    control_slew_source: str = "NONE"
    control_tracker_mode: str = "OFF"
    control_tracking_status: str = ""
    control_tracker_profile: str = ""
    control_tracker_enabled: bool = False
    control_tracker_reason: str = ""
    control_motion_permitted: bool = False
    control_estop_active: bool = False
    links: Optional[dict] = None
    axes: Optional[dict] = None
    payload: Optional[dict] = None
    updated_ms: float = 0.0

    def is_fresh(self, *, now_ms: Optional[float] = None, staleness_ms: int = DEFAULT_WCS_STATUS_STALENESS_MS) -> bool:
        if self.updated_ms <= 0.0:
            return False
        if now_ms is None:
            now_ms = time.time() * 1000.0
        return (float(now_ms) - float(self.updated_ms)) <= float(staleness_ms)


@dataclass
class CceTierAvailability:
    left_bcu_count: int = 0
    right_bcu_count: int = 0
    left_article_count: int = 0
    right_article_count: int = 0

    def as_dict(self) -> dict:
        return {
            "left_bcu_count": int(self.left_bcu_count),
            "right_bcu_count": int(self.right_bcu_count),
            "left_article_count": int(self.left_article_count),
            "right_article_count": int(self.right_article_count),
        }


@dataclass
class CceStatusSnapshot:
    first_tier: CceTierAvailability = field(default_factory=CceTierAvailability)
    second_tier: CceTierAvailability = field(default_factory=CceTierAvailability)
    station_states: dict = field(default_factory=dict)
    selected_article_location: str = "NONE"
    selected_article_status: str = "NONE"
    fcs_requested_mode: str = "UNKNOWN"
    fcs_confirmed_mode: str = "UNKNOWN"
    bcu_request: bool = False
    article_available: bool = False
    article_active: bool = False
    article_ready: bool = False
    bcu_available: bool = False
    updated_ms: float = 0.0
    payload: Optional[dict] = None

    def is_fresh(self, *, now_ms: Optional[float] = None, staleness_ms: int = DEFAULT_CCE_STATUS_STALENESS_MS) -> bool:
        if self.updated_ms <= 0.0:
            return False
        if now_ms is None:
            now_ms = time.time() * 1000.0
        return (float(now_ms) - float(self.updated_ms)) <= float(staleness_ms)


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
    def __init__(
        self,
        group_addr: str = DEFAULT_CAMERA_GROUP_ADDR,
        port: int = DEFAULT_CAMERA_PORT,
        staleness_ms: int = 300,
    ):
        self._tracker_snapshot = TrackerTelemetrySnapshot()
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._staleness_ms = max(1, int(staleness_ms))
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
            if not isinstance(packet_type, str) or packet_type.strip().lower() not in ("tracker_telemetry", "camera_telemetry", "camera_telem"):
                continue
            if str(body.get("source") or payload.get("source") or "") == PUBLISH_SOURCE:
                continue

            def _value(*keys):
                for key in keys:
                    if key in body and body.get(key) is not None:
                        return body.get(key)
                return None

            tracker_ret_x = _maybe_int(_value("tracker_ret_x", "tracker_x")) or 0
            tracker_ret_y = _maybe_int(_value("tracker_ret_y", "tracker_y")) or 0
            tracker_bb_w = _maybe_int(_value("tracker_bb_w", "tracker_width")) or 0
            tracker_bb_h = _maybe_int(_value("tracker_bb_h", "tracker_height")) or 0
            tracker_pan_err = _maybe_int(_value("tracker_pan_err", "tracker_pan_error")) or 0
            tracker_tilt_err = _maybe_int(_value("tracker_tilt_err", "tracker_tilt_error")) or 0
            tracker_enable_mode = _maybe_int(_value("tracker_enable_mode", "tracker_enabled", "tracker_mode")) or 0
            camera_id = _maybe_int(body.get("camera_id")) or 0
            track_cam_id = _maybe_int(body.get("track_cam_id")) or camera_id
            track_mode = _maybe_int(_value("track_mode", "tracker_mode")) or 0
            track_type = _maybe_int(body.get("track_type")) or 0
            detection_mode = _maybe_int(body.get("detection_mode")) or 0
            low_light_ret_x = _maybe_int(_value("low_light_ret_x", "low_light_reticle_x")) or 0
            low_light_ret_y = _maybe_int(_value("low_light_ret_y", "low_light_reticle_y")) or 0
            low_light_fov_deg = _maybe_float(body.get("low_light_fov_deg")) or 0.0
            day_ret_x = _maybe_int(_value("day_ret_x", "day_reticle_x")) or 0
            day_ret_y = _maybe_int(_value("day_ret_y", "day_reticle_y")) or 0
            day_fov_deg = _maybe_float(body.get("day_fov_deg")) or 0.0
            lrf_range_m = _maybe_float(_value("lrf_range_m", "lrf_range")) or 0.0

            active = bool(
                tracker_enable_mode
                or tracker_bb_w > 0
                or tracker_bb_h > 0
                or tracker_ret_x > 0
                or tracker_ret_y > 0
            )
            now_ms = time.time() * 1000.0
            camera_timestamp_us = _maybe_int(body.get("camera_timestamp_us"))
            owl_timestamp_us = _maybe_int(body.get("owl_timestamp_us")) or 0
            if camera_timestamp_us is None:
                camera_timestamp_us = owl_timestamp_us
            with self._lock:
                self._tracker_snapshot = TrackerTelemetrySnapshot(
                    active=active,
                    camera_id=camera_id,
                    track_cam_id=track_cam_id,
                    track_mode=track_mode,
                    track_type=track_type,
                    detection_mode=detection_mode,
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
                    thermal_ret_x=_maybe_int(_value("thermal_ret_x", "thermal_reticle_x")) or 0,
                    thermal_ret_y=_maybe_int(_value("thermal_ret_y", "thermal_reticle_y")) or 0,
                    thermal_fov_deg=_maybe_float(body.get("thermal_fov_deg")) or 0.0,
                    low_light_ret_x=low_light_ret_x,
                    low_light_ret_y=low_light_ret_y,
                    low_light_fov_deg=low_light_fov_deg,
                    day_ret_x=day_ret_x,
                    day_ret_y=day_ret_y,
                    day_fov_deg=day_fov_deg,
                    lrf_range_m=lrf_range_m,
                    updated_ms=now_ms,
                    owl_timestamp_us=owl_timestamp_us,
                    camera_timestamp_us=int(camera_timestamp_us or 0),
                    tracker_time_us=_maybe_int(body.get("tracker_time_us")) or 0,
                    trk_latency_us=_maybe_int(body.get("trk_latency_us")) or 0,
                    tracker_valid=_maybe_bool(body.get("tracker_valid")),
                    tracker_status=str(body.get("tracker_status") or ""),
                    tracker_age_ms=_maybe_int(body.get("tracker_age_ms")),
                    tracker_frame_id=_maybe_int(body.get("tracker_frame_id")),
                    tracker_confidence=_maybe_float(body.get("tracker_confidence")),
                    tracker_camera_id=_maybe_int(body.get("tracker_camera_id")),
                    tracker_camera_key=str(body.get("tracker_camera_key") or ""),
                    tracker_hfov_deg=_maybe_float(body.get("tracker_hfov_deg")),
                    tracker_vfov_deg=_maybe_float(body.get("tracker_vfov_deg")),
                    tracker_pixel_dx=_maybe_float(body.get("tracker_pixel_dx")),
                    tracker_pixel_dy=_maybe_float(body.get("tracker_pixel_dy")),
                    tracker_raw_pan_offset_deg=_maybe_float(body.get("tracker_raw_pan_offset_deg")),
                    tracker_raw_tilt_offset_deg=_maybe_float(body.get("tracker_raw_tilt_offset_deg")),
                    tracker_publish_reason=str(body.get("tracker_publish_reason") or ""),
                )

    def get_tracker_snapshot(self) -> TrackerTelemetrySnapshot:
        with self._lock:
            snapshot = TrackerTelemetrySnapshot(
                active=self._tracker_snapshot.active,
                camera_id=self._tracker_snapshot.camera_id,
                track_cam_id=self._tracker_snapshot.track_cam_id,
                track_mode=self._tracker_snapshot.track_mode,
                track_type=self._tracker_snapshot.track_type,
                detection_mode=self._tracker_snapshot.detection_mode,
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
                lrf_range_m=self._tracker_snapshot.lrf_range_m,
                updated_ms=self._tracker_snapshot.updated_ms,
                owl_timestamp_us=self._tracker_snapshot.owl_timestamp_us,
                camera_timestamp_us=self._tracker_snapshot.camera_timestamp_us,
                tracker_time_us=self._tracker_snapshot.tracker_time_us,
                trk_latency_us=self._tracker_snapshot.trk_latency_us,
                tracker_valid=self._tracker_snapshot.tracker_valid,
                tracker_status=self._tracker_snapshot.tracker_status,
                tracker_age_ms=self._tracker_snapshot.tracker_age_ms,
                tracker_frame_id=self._tracker_snapshot.tracker_frame_id,
                tracker_confidence=self._tracker_snapshot.tracker_confidence,
                tracker_camera_id=self._tracker_snapshot.tracker_camera_id,
                tracker_camera_key=self._tracker_snapshot.tracker_camera_key,
                tracker_hfov_deg=self._tracker_snapshot.tracker_hfov_deg,
                tracker_vfov_deg=self._tracker_snapshot.tracker_vfov_deg,
                tracker_pixel_dx=self._tracker_snapshot.tracker_pixel_dx,
                tracker_pixel_dy=self._tracker_snapshot.tracker_pixel_dy,
                tracker_raw_pan_offset_deg=self._tracker_snapshot.tracker_raw_pan_offset_deg,
                tracker_raw_tilt_offset_deg=self._tracker_snapshot.tracker_raw_tilt_offset_deg,
                tracker_publish_reason=self._tracker_snapshot.tracker_publish_reason,
            )
        if snapshot.updated_ms > 0.0:
            now_ms = time.time() * 1000.0
            if (now_ms - float(snapshot.updated_ms)) <= float(self._staleness_ms):
                return snapshot
        else:
            return snapshot
        snapshot.active = False
        snapshot.tracker_ret_x = 0
        snapshot.tracker_ret_y = 0
        snapshot.tracker_bb_w = 0
        snapshot.tracker_bb_h = 0
        snapshot.tracker_valid = False
        snapshot.tracker_status = "STALE"
        now_ms = time.time() * 1000.0
        snapshot.tracker_age_ms = int(max(0.0, now_ms - float(snapshot.updated_ms)))
        return snapshot


class ImuMulticastReceiver:
    def __init__(self, group_addr: str = DEFAULT_IMU_GROUP_ADDR, port: int = DEFAULT_IMU_PORT, iface: str = ""):
        self._payload = {"topics": {}}
        self._updated_ms = 0.0
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = _create_multicast_socket(group_addr, port, iface=iface)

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

            topic, payload = _parse_transport_topic_and_payload(datagram)
            if not isinstance(payload, dict):
                continue

            body = payload.get("body") if isinstance(payload.get("body"), dict) else payload
            topic_key = ""
            if topic:
                topic_leaf = str(topic).rsplit("/", 1)[-1].strip()
                topic_key = topic_leaf.lower()
            else:
                topic_name = payload.get("topic")
                if topic_name is not None:
                    topic_key = str(topic_name).rsplit("/", 1)[-1].strip().lower()
            now_ms = time.time() * 1000.0
            with self._lock:
                topics = dict(self._payload.get("topics", {}))
                if topic_key:
                    topics[topic_key] = dict(body)
                merged_payload = {"topics": topics}
                for name, topic_body in topics.items():
                    if isinstance(name, str) and isinstance(topic_body, dict):
                        merged_payload[name] = dict(topic_body)
                if topic_key:
                    merged_payload["last_topic"] = topic_key
                if "nav_para1" in topics:
                    nav_para1 = topics["nav_para1"]
                    euler = nav_para1.get("euler_deg") if isinstance(nav_para1.get("euler_deg"), list) else ()
                    wgs84 = nav_para1.get("wgs84") if isinstance(nav_para1.get("wgs84"), dict) else {}
                    if len(euler) >= 3:
                        merged_payload["roll"] = euler[0]
                        merged_payload["pitch"] = euler[1]
                        merged_payload["heading"] = euler[2]
                    if "lat" in wgs84:
                        merged_payload["lat"] = wgs84.get("lat")
                    if "lon" in wgs84:
                        merged_payload["lon"] = wgs84.get("lon")
                if "gps_para" in topics:
                    gps_para = topics["gps_para"]
                    wgs84 = gps_para.get("wgs84") if isinstance(gps_para.get("wgs84"), dict) else {}
                    if "lat" in wgs84:
                        merged_payload["lat"] = wgs84.get("lat")
                    if "lon" in wgs84:
                        merged_payload["lon"] = wgs84.get("lon")
                    if "cog_deg" in gps_para:
                        merged_payload["cog"] = gps_para.get("cog_deg")
                    if "sog_kn" in gps_para:
                        merged_payload["sog"] = gps_para.get("sog_kn")
                if "pure_ins" in topics:
                    pure_ins = topics["pure_ins"]
                    angles = pure_ins.get("angles_deg") if isinstance(pure_ins.get("angles_deg"), list) else ()
                    if len(angles) >= 3:
                        merged_payload["roll"] = angles[0]
                        merged_payload["pitch"] = angles[1]
                        merged_payload["heading"] = angles[2]
                self._payload = merged_payload
                self._updated_ms = now_ms

    def get_snapshot(self) -> dict:
        with self._lock:
            out = dict(self._payload)
            out["updated_ms"] = float(self._updated_ms)
            return out


class WcsStatusMulticastReceiver:
    def __init__(
        self,
        group_addr: str = DEFAULT_WCS_STATUS_GROUP_ADDR,
        port: int = DEFAULT_WCS_STATUS_PORT,
        iface: str = "",
        staleness_ms: int = DEFAULT_WCS_STATUS_STALENESS_MS,
    ):
        self._group_addr = str(group_addr)
        self._port = int(port)
        self._iface = str(iface).strip()
        self._staleness_ms = max(1, int(staleness_ms))
        self._snapshot = WcsStatusSnapshot()
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = None

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        if self._sock is None:
            self._sock = _create_multicast_socket(self._group_addr, self._port, iface=self._iface)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            if self._sock is not None:
                self._sock.close()
        except Exception:
            pass
        self._sock = None

    def get_snapshot(self) -> WcsStatusSnapshot:
        with self._lock:
            return WcsStatusSnapshot(
                system_condition=str(self._snapshot.system_condition or "UNKNOWN"),
                system_reason=str(self._snapshot.system_reason or ""),
                control_slew_source=str(self._snapshot.control_slew_source or "NONE"),
                control_tracker_mode=str(self._snapshot.control_tracker_mode or "OFF"),
                control_tracking_status=str(self._snapshot.control_tracking_status or ""),
                control_tracker_profile=str(self._snapshot.control_tracker_profile or ""),
                control_tracker_enabled=bool(self._snapshot.control_tracker_enabled),
                control_tracker_reason=str(self._snapshot.control_tracker_reason or ""),
                control_motion_permitted=bool(self._snapshot.control_motion_permitted),
                control_estop_active=bool(self._snapshot.control_estop_active),
                links=dict(self._snapshot.links or {}),
                axes=dict(self._snapshot.axes or {}),
                payload=dict(self._snapshot.payload or {}),
                updated_ms=float(self._snapshot.updated_ms),
            )

    def is_link_ok(self, *, now_ms: Optional[float] = None) -> bool:
        return self.get_snapshot().is_fresh(now_ms=now_ms, staleness_ms=self._staleness_ms)

    def _loop(self):
        while not self._stop_event.is_set():
            try:
                if self._sock is None:
                    time.sleep(0.05)
                    continue
                datagram, _addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.01)
                continue

            payload = _parse_json_payload(datagram)
            if not isinstance(payload, dict):
                continue

            status_payload = payload
            body = payload.get("body")
            if isinstance(body, dict) and (isinstance(body.get("header"), dict) or isinstance(body.get("control"), dict)):
                status_payload = body

            header = status_payload.get("header")
            if not isinstance(header, dict):
                continue
            header_topic = str(header.get("topic") or status_payload.get("topic") or "").strip()
            if header_topic.upper() != "WCSSTATUS":
                continue

            system = _extract_mapping(status_payload, "system", "status")
            control = _extract_mapping(status_payload, "control", "tracking", "tracker")
            links = _extract_mapping(status_payload, "links", "link_status", "linkStatus")
            axes = _extract_mapping(status_payload, "axes", "axis_status", "axisStatus")
            tracker_mode = _extract_text(
                control,
                "tracker_mode",
                "tracking_status",
                "trackerStatus",
                "status",
                default="OFF",
            )
            tracking_status = _extract_text(
                control,
                "tracking_status",
                "tracker_status",
                "status",
                default=tracker_mode,
            )
            tracker_enabled = _maybe_bool(control.get("tracker_enabled"))
            motion_permitted = _maybe_bool(control.get("motion_permitted"))
            estop_active = _maybe_bool(control.get("estop_active"))
            now_ms = time.time() * 1000.0

            with self._lock:
                self._snapshot = WcsStatusSnapshot(
                    system_condition=_extract_text(system, "condition", "state", default="UNKNOWN").upper(),
                    system_reason=_extract_text(system, "reason", "message", default=""),
                    control_slew_source=_extract_text(control, "slew_source", "source", default="NONE").upper(),
                    control_tracker_mode=str(tracker_mode or "OFF").upper(),
                    control_tracking_status=str(tracking_status or "").upper(),
                    control_tracker_profile=_extract_text(
                        control,
                        "tracker_profile",
                        "tracking_profile",
                        "profile",
                        default="",
                    ),
                    control_tracker_enabled=bool(False if tracker_enabled is None else tracker_enabled),
                    control_tracker_reason=_extract_text(control, "tracker_reason", "reason", default=""),
                    control_motion_permitted=bool(False if motion_permitted is None else motion_permitted),
                    control_estop_active=bool(False if estop_active is None else estop_active),
                    links=dict(links),
                    axes=dict(axes),
                    payload=dict(status_payload),
                    updated_ms=now_ms,
                )


class CceStatusMulticastReceiver:
    def __init__(
        self,
        group_addr: str = DEFAULT_CCE_STATUS_GROUP_ADDR,
        port: int = DEFAULT_CCE_STATUS_PORT,
        iface: str = "",
        staleness_ms: int = DEFAULT_CCE_STATUS_STALENESS_MS,
    ):
        self._group_addr = str(group_addr)
        self._port = int(port)
        self._iface = str(iface).strip()
        self._staleness_ms = max(1, int(staleness_ms))
        self._snapshot = CceStatusSnapshot()
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = None

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        if self._sock is None:
            self._sock = _create_multicast_socket(self._group_addr, self._port, iface=self._iface)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            if self._sock is not None:
                self._sock.close()
        except Exception:
            pass
        self._sock = None

    def get_snapshot(self) -> CceStatusSnapshot:
        with self._lock:
            return CceStatusSnapshot(
                first_tier=CceTierAvailability(**self._snapshot.first_tier.as_dict()),
                second_tier=CceTierAvailability(**self._snapshot.second_tier.as_dict()),
                station_states=dict(self._snapshot.station_states or {}),
                selected_article_location=str(self._snapshot.selected_article_location or "NONE"),
                selected_article_status=str(self._snapshot.selected_article_status or "NONE"),
                fcs_requested_mode=str(self._snapshot.fcs_requested_mode or "UNKNOWN"),
                fcs_confirmed_mode=str(self._snapshot.fcs_confirmed_mode or "UNKNOWN"),
                bcu_request=bool(self._snapshot.bcu_request),
                article_available=bool(self._snapshot.article_available),
                article_active=bool(self._snapshot.article_active),
                article_ready=bool(self._snapshot.article_ready),
                bcu_available=bool(self._snapshot.bcu_available),
                updated_ms=float(self._snapshot.updated_ms),
                payload=dict(self._snapshot.payload or {}),
            )

    def is_link_ok(self, *, now_ms: Optional[float] = None) -> bool:
        return self.get_snapshot().is_fresh(now_ms=now_ms, staleness_ms=self._staleness_ms)

    @staticmethod
    def _extract_snapshot_payload(payload: dict) -> Optional[dict]:
        if not isinstance(payload, dict):
            return None
        if isinstance(payload.get("cce"), dict):
            return payload

        for key in ("body", "payload", "message", "data"):
            nested = payload.get(key)
            if isinstance(nested, dict):
                extracted = CceStatusMulticastReceiver._extract_snapshot_payload(nested)
                if extracted is not None:
                    return extracted
        return None

    def _apply_state_snapshot(self, payload: dict, now_ms: float) -> None:
        cce = payload.get("cce") if isinstance(payload.get("cce"), dict) else {}
        fcs = cce.get("fcs") if isinstance(cce.get("fcs"), dict) else {}
        availability = cce.get("availability") if isinstance(cce.get("availability"), dict) else {}
        tier1 = availability.get("tier1") if isinstance(availability.get("tier1"), dict) else {}
        tier2 = availability.get("tier2") if isinstance(availability.get("tier2"), dict) else {}
        tier1_left = tier1.get("left") if isinstance(tier1.get("left"), dict) else {}
        tier1_right = tier1.get("right") if isinstance(tier1.get("right"), dict) else {}
        tier2_left = tier2.get("left") if isinstance(tier2.get("left"), dict) else {}
        tier2_right = tier2.get("right") if isinstance(tier2.get("right"), dict) else {}
        tier1_stations = tier1.get("stations") if isinstance(tier1.get("stations"), dict) else {}
        tier2_stations = tier2.get("stations") if isinstance(tier2.get("stations"), dict) else {}
        with self._lock:
            self._snapshot.first_tier = CceTierAvailability(
                left_bcu_count=max(0, _maybe_int(tier1_left.get("bcus")) or 0),
                right_bcu_count=max(0, _maybe_int(tier1_right.get("bcus")) or 0),
                left_article_count=max(0, _maybe_int(tier1_left.get("articles")) or 0),
                right_article_count=max(0, _maybe_int(tier1_right.get("articles")) or 0),
            )
            self._snapshot.second_tier = CceTierAvailability(
                left_bcu_count=max(0, _maybe_int(tier2_left.get("bcus")) or 0),
                right_bcu_count=max(0, _maybe_int(tier2_right.get("bcus")) or 0),
                left_article_count=max(0, _maybe_int(tier2_left.get("articles")) or 0),
                right_article_count=max(0, _maybe_int(tier2_right.get("articles")) or 0),
            )
            self._snapshot.station_states = {
                str(key).strip().upper(): (
                    str(value).strip().upper()
                    if isinstance(value, str)
                    else ("AVL" if bool(value) else "NONE")
                )
                for key, value in {**tier1_stations, **tier2_stations}.items()
            }
            self._snapshot.selected_article_location = str(cce.get("selected_article_location") or "NONE").strip().upper()
            self._snapshot.selected_article_status = str(cce.get("selected_article_status") or "NONE").strip().upper()
            self._snapshot.fcs_requested_mode = str(fcs.get("requested_mode") or "UNKNOWN").strip().upper()
            self._snapshot.fcs_confirmed_mode = str(fcs.get("confirmed_mode") or "UNKNOWN").strip().upper()
            self._snapshot.article_available = bool(_maybe_bool(cce.get("article_available")))
            self._snapshot.article_active = bool(_maybe_bool(cce.get("article_active")))
            self._snapshot.article_ready = bool(_maybe_bool(cce.get("article_ready")))
            self._snapshot.bcu_available = bool(_maybe_bool(cce.get("bcu_available")))
            self._snapshot.bcu_request = bool(_maybe_bool(cce.get("bcu_request")))
            self._snapshot.updated_ms = now_ms
            self._snapshot.payload = dict(payload)

    def _loop(self):
        while not self._stop_event.is_set():
            try:
                if self._sock is None:
                    time.sleep(0.05)
                    continue
                datagram, _addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.01)
                continue

            payload = _parse_json_payload(datagram)
            if not isinstance(payload, dict):
                continue

            snapshot_payload = self._extract_snapshot_payload(payload)
            if not isinstance(snapshot_payload, dict):
                continue

            event = str(snapshot_payload.get("event") or payload.get("event") or "").strip().lower()
            now_ms = time.time() * 1000.0
            if event == "state_snapshot" or isinstance(snapshot_payload.get("cce"), dict):
                self._apply_state_snapshot(snapshot_payload, now_ms)
