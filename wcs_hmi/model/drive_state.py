from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import logging
import math
from typing import Any, Dict, Optional

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from wcs_hmi.config import AppConfig
from wcs_hmi.telemetry.structs import TelemetryStructs, coerce_struct_fields, get_by_path
from wcs_hmi.axis_calibration import abs_encoder_deg_to_ui_rel_deg, wrap_m180_180
from wcs_hmi.wcs_log.event_log import EventLog


log = logging.getLogger("wcs_hmi.model.drive_state")


@dataclass
class AxisComms:
    last_rx_time_ms: Optional[int] = None
    stale: bool = True
    last_topic_id: Optional[int] = None
    last_seq: Optional[int] = None
    last_timestamp_ms: Optional[int] = None


@dataclass
class DioComms:
    last_rx_time_ms: Optional[int] = None
    stale: bool = True
    last_topic_id: Optional[int] = None
    last_seq: Optional[int] = None
    last_timestamp_ms: Optional[int] = None


@dataclass
class TrackerTelemetryState:
    last_rx_time_ms: Optional[int] = None
    stale: bool = True
    tracker_rx_interval_ms: Optional[int] = None
    tracker_rx_fps: Optional[float] = None
    tracker_transport_age_ms: Optional[int] = None
    tracker_rx_intervals_ms: deque[int] = field(default_factory=lambda: deque(maxlen=16))
    tracker_timestamp_ms: Optional[int] = None
    owl_timestamp_us: Optional[int] = None
    camera_timestamp_us: Optional[int] = None
    camera_latency_us: Optional[int] = None
    tracker_time_us: Optional[int] = None
    trk_latency_us: Optional[int] = None
    seq: Optional[int] = None
    camera_id: Optional[int] = None
    mode: Optional[int] = None
    version: Optional[int] = None
    lrf_range: Optional[float] = None
    thermal_ret_x: Optional[int] = None
    thermal_ret_y: Optional[int] = None
    thermal_fov_code: Optional[int] = None
    thermal_fov_deg: Optional[float] = None
    thermal_nuc_status: Optional[int] = None
    day_ret_x: Optional[int] = None
    day_ret_y: Optional[int] = None
    day_fov_code: Optional[int] = None
    day_fov_deg: Optional[float] = None
    low_light_ret_x: Optional[int] = None
    low_light_ret_y: Optional[int] = None
    low_light_fov_code: Optional[int] = None
    low_light_fov_deg: Optional[float] = None
    tracker_mode: Optional[int] = None
    tracker_enable_mode: Optional[int] = None
    tracker_ret_x: Optional[int] = None
    tracker_ret_y: Optional[int] = None
    tracker_bb_w: Optional[int] = None
    tracker_bb_h: Optional[int] = None
    tracker_pan_err: Optional[float] = None
    tracker_tilt_err: Optional[float] = None
    pan_deg: Optional[float] = None
    tilt_deg: Optional[float] = None
    tracker_pan_offset_deg: Optional[float] = None
    tracker_tilt_offset_deg: Optional[float] = None
    tracker_valid: Optional[bool] = None
    tracker_confidence: Optional[float] = None
    tracker_status: Optional[str] = None
    tracker_age_ms: Optional[int] = None
    tracker_frame_id: Optional[int] = None
    tracker_camera_id: Optional[int] = None
    pixel_error_x: Optional[float] = None
    pixel_error_y: Optional[float] = None
    tracker_state: Optional[str] = None
    tracker_hfov_deg: Optional[float] = None
    tracker_vfov_deg: Optional[float] = None
    track_cam_id: Optional[int] = None
    track_mode: Optional[int] = None
    track_type: Optional[int] = None
    detection_mode: Optional[int] = None
    sys_temp: Optional[float] = None
    lat: Optional[float] = None
    ns_dir: Optional[int] = None
    lon: Optional[float] = None
    ew_dir: Optional[int] = None
    alt_m: Optional[float] = None
    sat: Optional[int] = None
    gps_qos: Optional[int] = None
    pwr_day_on: Optional[bool] = None
    pwr_thermal_on: Optional[bool] = None
    pwr_plcb_on: Optional[bool] = None
    pwr_lrf_on: Optional[bool] = None
    pwr_overall: Optional[int] = None
    payload_type: Optional[str] = None


@dataclass
class ImuTelemetryState:
    last_rx_time_ms: Optional[int] = None
    stale: bool = True
    nav_para1: Dict[str, Any] = field(default_factory=dict)
    nav_para2: Dict[str, Any] = field(default_factory=dict)
    sens_para: Dict[str, Any] = field(default_factory=dict)
    gps_para: Dict[str, Any] = field(default_factory=dict)
    pure_ins: Dict[str, Any] = field(default_factory=dict)
    dev_info: Dict[str, Any] = field(default_factory=dict)


@dataclass
class DriveState:
    axis_name: str  # PAN or TILT
    mode: str = "POSITION"  # POSITION|VELOCITY
    commanded_deg: Optional[float] = None
    commanded_set_ms: Optional[int] = None  # when UI last set commanded_deg
    actual_deg: Optional[float] = None

    # Continuous feedback from LCU telemetry.
    angle_feedback_deg: Optional[float] = None
    angle_feedback_register: Optional[str] = None
    feedback_velocity_deg_s: Optional[float] = None
    feedback_accel_deg_s2: Optional[float] = None
    feedback_sample_time_ms: Optional[int] = None
    feedback_lcu_drv_timestamp_us: Optional[int] = None
    feedback_local_time_utc_us: Optional[int] = None

    velocity: Optional[float] = None
    accel: Optional[float] = None
    decel: Optional[float] = None
    target_deg: Optional[float] = None
    target_pos: Optional[float] = None

    enabled: bool = False
    estop_active: bool = False
    locked: Optional[bool] = None
    lock_state_text: str = "UNKNOWN"
    lock_state_valid: bool = False
    lock_sensor_a: Optional[int] = None
    lock_sensor_b: Optional[int] = None

    faults: Dict[str, int] = field(default_factory=dict)
    fault_raw_code: Optional[int] = None
    drive_connected: Optional[bool] = None
    motor_current: Optional[float] = None
    dc_bus: Optional[float] = None

    comms: AxisComms = field(default_factory=AxisComms)
    last_rx_kind: Optional[str] = None
    last_rx_payload: Optional[Dict[str, Any]] = None

    # Digital I/O derived indicators (from TelemetryDio*).
    limit_min_active: Optional[bool] = None
    limit_max_active: Optional[bool] = None
    _feedback_prev_deg: Optional[float] = None
    _feedback_prev_time_ms: Optional[int] = None
    _feedback_prev_velocity_deg_s: Optional[float] = None

    def is_critical_fault_active(self, critical_fields: list[str]) -> bool:
        for k in critical_fields:
            if int(self.faults.get(k, 0) or 0) != 0:
                return True
        return False

    def system_healthy(self) -> Optional[bool]:
        if "system_ok" in self.faults:
            return bool(int(self.faults.get("system_ok") or 0))
        return None

    def lock_known(self) -> bool:
        return self.locked is not None and self.lock_state_text in ("LOCKED", "UNLOCKED")


class DriveStateModel(QObject):
    changed = pyqtSignal()
    axis_feedback_changed = pyqtSignal(str)

    def __init__(self, cfg: AppConfig, structs: TelemetryStructs, event_log: EventLog) -> None:
        super().__init__()
        self.cfg = cfg
        self.structs = structs
        self.event_log = event_log

        self.pan = DriveState(axis_name="PAN")
        self.tilt = DriveState(axis_name="TILT")

        self.link_state: str = "LOST"
        self.packet_led: bool = False

        # Digital I/O telemetry cache (TelemetryDioPeriodic/TelemetryDioContinuous).
        self.dio_connected: bool = False
        self.dio_di_bits: int = 0
        self.dio_do_bits: int = 0
        self.dio_comms: DioComms = DioComms()
        self.tracker = TrackerTelemetryState()
        self.camera = TrackerTelemetryState()
        self.imu = ImuTelemetryState()
        self.lcu_clock_skew_est_us: Optional[int] = None
        self._lcu_clock_skew_samples_us: deque[int] = deque(maxlen=64)
        # Reassembly buffer for schema_version=2 segmented continuous telemetry
        # (command_meta/state/sample split across 3 UDP payloads on the same
        # topic, correlated by axis + feedback_sequence).
        self._continuous_segment_pending: Dict[str, Dict[str, Any]] = {}

        # Heartbeat uses this for stale-state transitions and other periodic refreshes.
        # Live telemetry should notify the UI immediately on packet arrival.
        self._dirty: bool = False
        self._changed_emit_pending: bool = False

    def _mark_changed(self, *, immediate: bool = False) -> None:
        self._dirty = True
        if immediate:
            if self._changed_emit_pending:
                return
            self._changed_emit_pending = True
            QTimer.singleShot(0, self._emit_changed)

    def _emit_changed(self) -> None:
        self._changed_emit_pending = False
        if not self._dirty:
            return
        self._dirty = False
        self.changed.emit()

    def on_link_state_changed(self, state: str) -> None:
        self.link_state = state
        self._update_stale_flags()
        self._mark_changed(immediate=False)

    def tick(self) -> None:
        prev_link = self.link_state
        prev_pan_stale = bool(self.pan.comms.stale)
        prev_tilt_stale = bool(self.tilt.comms.stale)
        prev_dio_stale = bool(self.dio_comms.stale)
        prev_tracker_stale = bool(self.tracker.stale)
        prev_camera_stale = bool(self.camera.stale)
        prev_imu_stale = bool(self.imu.stale)

        self._update_stale_flags()
        latest = max(
            [t for t in (self.pan.comms.last_rx_time_ms, self.tilt.comms.last_rx_time_ms) if t is not None],
            default=None,
        )
        if latest is None:
            self.link_state = "LOST"
        else:
            age = _now_ms() - int(latest)
            if age > (self.cfg.transport.staleness_ms * 3):
                self.link_state = "LOST"
            elif age > self.cfg.transport.staleness_ms:
                self.link_state = "STALE"
            else:
                self.link_state = "OK"

        if (
            self._dirty
            or self.link_state != prev_link
            or bool(self.pan.comms.stale) != prev_pan_stale
            or bool(self.tilt.comms.stale) != prev_tilt_stale
            or bool(self.dio_comms.stale) != prev_dio_stale
            or bool(self.tracker.stale) != prev_tracker_stale
            or bool(self.camera.stale) != prev_camera_stale
            or bool(self.imu.stale) != prev_imu_stale
        ):
            self._dirty = False
            self.changed.emit()

    def _update_stale_flags(self) -> None:
        staleness = self.cfg.transport.staleness_ms
        for axis in (self.pan, self.tilt):
            if axis.comms.last_rx_time_ms is None:
                axis.comms.stale = True
            else:
                age = _now_ms() - axis.comms.last_rx_time_ms
                axis.comms.stale = age > staleness

        if self.dio_comms.last_rx_time_ms is None:
            self.dio_comms.stale = True
        else:
            age = _now_ms() - int(self.dio_comms.last_rx_time_ms)
            self.dio_comms.stale = age > staleness

        tracker_staleness = int(getattr(self.cfg.tracker_telemetry, "staleness_ms", staleness) or staleness)
        if self.tracker.last_rx_time_ms is None:
            self.tracker.stale = True
        else:
            age = _now_ms() - int(self.tracker.last_rx_time_ms)
            self.tracker.stale = age > tracker_staleness

        camera_staleness = int(getattr(self.cfg.camera_telemetry, "staleness_ms", staleness) or staleness)
        if self.camera.last_rx_time_ms is None:
            self.camera.stale = True
        else:
            age = _now_ms() - int(self.camera.last_rx_time_ms)
            self.camera.stale = age > camera_staleness

        imu_staleness = int(getattr(self.cfg.imu_telemetry, "staleness_ms", staleness) or staleness)
        if self.imu.last_rx_time_ms is None:
            self.imu.stale = True
        else:
            age = _now_ms() - int(self.imu.last_rx_time_ms)
            self.imu.stale = age > imu_staleness

    def on_tracker_telemetry(self, payload: Dict[str, Any]) -> None:
        self._apply_tracker_payload(self.tracker, payload)

    def on_camera_telemetry(self, payload: Dict[str, Any]) -> None:
        self._apply_tracker_payload(self.camera, payload)

    def _apply_tracker_payload(self, tr: TrackerTelemetryState, payload: Dict[str, Any]) -> None:
        if not isinstance(payload, dict):
            return
        payload_type = str(payload.get("type") or "").strip()
        now_ms = _now_ms()
        prev_rx_time_ms = tr.last_rx_time_ms
        tr.last_rx_time_ms = now_ms
        tr.stale = False
        tr.payload_type = payload_type or None
        if prev_rx_time_ms is not None:
            try:
                rx_interval_ms = max(0, int(now_ms) - int(prev_rx_time_ms))
            except Exception:
                rx_interval_ms = None
            if rx_interval_ms is not None:
                tr.tracker_rx_interval_ms = int(rx_interval_ms)
                if rx_interval_ms > 0:
                    tr.tracker_rx_intervals_ms.append(int(rx_interval_ms))
                    try:
                        avg_interval_ms = sum(tr.tracker_rx_intervals_ms) / max(1, len(tr.tracker_rx_intervals_ms))
                        tr.tracker_rx_fps = 1000.0 / avg_interval_ms if avg_interval_ms > 0.0 else None
                    except Exception:
                        tr.tracker_rx_fps = None

        def _set_if_present(attr: str, key: str, conv) -> None:
            if key in payload:
                setattr(tr, attr, conv(payload.get(key)))

        _set_if_present("seq", "seq", _to_int)
        _set_if_present("camera_id", "camera_id", _to_int)
        _set_if_present("mode", "mode", _to_int)
        _set_if_present("version", "version", _to_int)
        _set_if_present("lrf_range", "lrf_range", _to_float)
        _set_if_present("thermal_ret_x", "thermal_ret_x", _to_int)
        _set_if_present("thermal_ret_y", "thermal_ret_y", _to_int)
        _set_if_present("thermal_fov_code", "thermal_fov_code", _to_int)
        _set_if_present("thermal_fov_deg", "thermal_fov_deg", _to_float)
        _set_if_present("thermal_nuc_status", "thermal_nuc_status", _to_int)
        _set_if_present("day_ret_x", "day_ret_x", _to_int)
        _set_if_present("day_ret_y", "day_ret_y", _to_int)
        _set_if_present("day_fov_code", "day_fov_code", _to_int)
        _set_if_present("day_fov_deg", "day_fov_deg", _to_float)
        _set_if_present("low_light_ret_x", "low_light_ret_x", _to_int)
        _set_if_present("low_light_ret_y", "low_light_ret_y", _to_int)
        _set_if_present("low_light_fov_code", "low_light_fov_code", _to_int)
        _set_if_present("low_light_fov_deg", "low_light_fov_deg", _to_float)
        _set_if_present("tracker_mode", "tracker_mode", _to_int)
        _set_if_present("tracker_enable_mode", "tracker_enable_mode", _to_int)
        _set_if_present("tracker_ret_x", "tracker_ret_x", _to_int)
        _set_if_present("tracker_ret_y", "tracker_ret_y", _to_int)
        _set_if_present("tracker_bb_w", "tracker_bb_w", _to_int)
        _set_if_present("tracker_bb_h", "tracker_bb_h", _to_int)
        _set_if_present("tracker_pan_err", "tracker_pan_err", _to_float)
        _set_if_present("tracker_tilt_err", "tracker_tilt_err", _to_float)
        _set_if_present("pan_deg", "pan_deg", _to_float)
        _set_if_present("tilt_deg", "tilt_deg", _to_float)
        _set_if_present("tracker_pan_offset_deg", "tracker_pan_offset_deg", _to_float)
        _set_if_present("tracker_tilt_offset_deg", "tracker_tilt_offset_deg", _to_float)
        _set_if_present("owl_timestamp_us", "owl_rx_wallclock_us", _to_int)
        _set_if_present("camera_timestamp_us", "camera_timestamp_us", _to_int)
        _set_if_present("camera_latency_us", "owl_processing_us", _to_int)
        _set_if_present("tracker_time_us", "tracker_time_us", _to_int)
        _set_if_present("trk_latency_us", "trk_latency_us", _to_int)
        _set_if_present("tracker_valid", "tracker_valid", _to_bool)
        _set_if_present("tracker_confidence", "tracker_confidence", _to_float)
        _set_if_present("tracker_status", "tracker_status", _to_str)
        _set_if_present("tracker_state", "tracker_state", _to_str)
        _set_if_present("tracker_age_ms", "tracker_age_ms", _to_int)
        _set_if_present("tracker_frame_id", "tracker_frame_id", _to_int)
        _set_if_present("tracker_camera_id", "tracker_camera_id", _to_int)
        _set_if_present("pixel_error_x", "pixel_error_x", _to_float)
        _set_if_present("pixel_error_y", "pixel_error_y", _to_float)
        _set_if_present("tracker_hfov_deg", "tracker_hfov_deg", _to_float)
        _set_if_present("tracker_vfov_deg", "tracker_vfov_deg", _to_float)
        _set_if_present("track_cam_id", "track_cam_id", _to_int)
        _set_if_present("track_mode", "track_mode", _to_int)
        _set_if_present("track_type", "track_type", _to_int)
        _set_if_present("detection_mode", "detection_mode", _to_int)
        _set_if_present("sys_temp", "sys_temp", _to_float)
        _set_if_present("lat", "lat", _to_float)
        _set_if_present("ns_dir", "ns_dir", _to_int)
        _set_if_present("lon", "lon", _to_float)
        _set_if_present("ew_dir", "ew_dir", _to_int)
        _set_if_present("alt_m", "alt_m", _to_float)
        _set_if_present("sat", "sat", _to_int)
        _set_if_present("gps_qos", "gps_qos", _to_int)
        _set_if_present("pwr_day_on", "pwr_day_on", _to_bool)
        _set_if_present("pwr_thermal_on", "pwr_thermal_on", _to_bool)
        _set_if_present("pwr_plcb_on", "pwr_plcb_on", _to_bool)
        _set_if_present("pwr_lrf_on", "pwr_lrf_on", _to_bool)
        _set_if_present("pwr_overall", "pwr_overall", _to_int)
        if payload_type == "camera_telem":
            tr.lat = None
            tr.ns_dir = None
            tr.lon = None
            tr.ew_dir = None
            tr.alt_m = None
            tr.sat = None
            tr.gps_qos = None
            tr.thermal_nuc_status = None
        tr.tracker_timestamp_ms = (
            _to_int(payload.get("timestamp_ms"))
            or _to_int(payload.get("timestamp"))
            or _to_int(payload.get("tracker_timestamp_ms"))
            or tr.last_rx_time_ms
        )
        if tr.tracker_timestamp_ms is not None and tr.last_rx_time_ms is not None:
            try:
                tr.tracker_transport_age_ms = max(0, int(tr.last_rx_time_ms) - int(tr.tracker_timestamp_ms))
            except Exception:
                tr.tracker_transport_age_ms = None
        self._mark_changed(immediate=False)

    def on_imu_telemetry(self, topic: str, payload: Dict[str, Any]) -> None:
        if not isinstance(payload, dict):
            return
        leaf = str(topic or "").strip().split("/")[-1].upper()
        imu = self.imu
        imu.last_rx_time_ms = _now_ms()
        imu.stale = False
        if leaf == "NAV_PARA1":
            imu.nav_para1 = dict(payload)
        elif leaf == "NAV_PARA2":
            imu.nav_para2 = dict(payload)
        elif leaf == "SENS_PARA":
            imu.sens_para = dict(payload)
        elif leaf == "GPS_PARA":
            imu.gps_para = dict(payload)
        elif leaf == "PURE_INS":
            imu.pure_ins = dict(payload)
        elif leaf == "DEV_INFO":
            imu.dev_info = dict(payload)
        else:
            return
        self._mark_changed(immediate=True)

    def on_telemetry(self, meta: Any, payload: Dict[str, Any]) -> None:
        try:
            topic_id = int(meta.topic_id)
        except Exception:
            topic_id = None

        self.packet_led = not self.packet_led

        lcu_kind = self._apply_lcu_payload(meta, payload)
        if lcu_kind is not None:
            self._update_stale_flags()
            if lcu_kind != "continuous":
                self._mark_changed(immediate=False)
            return

        pan_updated = self._apply_axis_payload(
            axis=self.pan,
            payload=payload,
            axis_state_path=self.cfg.telemetry.pan_axis_state_path,
            fault_path=self.cfg.telemetry.pan_fault_status_path,
            actual_deg_path=self.cfg.telemetry.pan_actual_deg_path,
            topic_id=topic_id,
            seq=getattr(meta, "seq", None),
            timestamp_ms=getattr(meta, "timestamp_ms", None),
            rx_time_ms=getattr(meta, "rx_time_ms", None),
        )
        tilt_updated = self._apply_axis_payload(
            axis=self.tilt,
            payload=payload,
            axis_state_path=self.cfg.telemetry.tilt_axis_state_path,
            fault_path=self.cfg.telemetry.tilt_fault_status_path,
            actual_deg_path=self.cfg.telemetry.tilt_actual_deg_path,
            topic_id=topic_id,
            seq=getattr(meta, "seq", None),
            timestamp_ms=getattr(meta, "timestamp_ms", None),
            rx_time_ms=getattr(meta, "rx_time_ms", None),
        )

        if not pan_updated and not tilt_updated:
            self.event_log.warn(f"Telemetry did not match configured paths (topic_id={topic_id})")
        else:
            if self.link_state != "OK":
                self.link_state = "OK"

        self._update_stale_flags()
        self._mark_changed(immediate=False)

    def _apply_lcu_payload(self, meta: Any, payload: Dict[str, Any]) -> str | None:
        if not isinstance(payload, dict):
            return None

        name = str(payload.get("name") or "")
        ptype = str(payload.get("type") or "")

        # Non-axis events that still indicate comms are alive.
        if ptype == "Event" and name in ("Heartbeat", "ConnectionLog"):
            if name == "Heartbeat":
                self.event_log.info("RX Heartbeat")
            elif name == "ConnectionLog":
                body = payload.get("body")
                if isinstance(body, dict):
                    comp = body.get("component")
                    ev = body.get("event")
                    msg = body.get("message")
                    self.event_log.info(f"RX ConnectionLog: {comp} {ev} {msg}".strip())
            return "event"

        if name == "TelemetryPeriodic":
            return "periodic" if self._apply_lcu_telemetry_periodic(meta, payload) else None

        if name in ("TelemetryDioPeriodic", "TelemetryDioContinuous"):
            return "dio" if self._apply_lcu_telemetry_dio(meta, payload) else None

        # Continuous telemetry: {"type":"continuous","axis":1|2,...}. Newer LCU
        # firmware (schema_version=2) splits this across 3 UDP payloads on the
        # same topic (segment="command_meta|state|sample") to stay under the
        # UDP payload size limit; reassemble those before applying.
        if ptype == "continuous":
            if "segment" in payload:
                return "continuous" if self._apply_lcu_telemetry_continuous_segmented(meta, payload) else None
            return "continuous" if self._apply_lcu_telemetry_continuous(meta, payload) else None

        if ptype == "Reply":
            return "reply" if self._apply_lcu_reply(meta, payload) else None

        return None

    def _apply_lcu_telemetry_dio(self, meta: Any, payload: Dict[str, Any]) -> bool:
        body = payload.get("body")
        if not isinstance(body, dict):
            return False

        try:
            self.dio_connected = bool(body.get("dio_connected"))
        except Exception:
            self.dio_connected = False
        try:
            self.dio_di_bits = int(body.get("di_bits") or 0) & 0xFFFF
        except Exception:
            self.dio_di_bits = 0
        try:
            self.dio_do_bits = int(body.get("do_bits") or 0) & 0xFFFF
        except Exception:
            self.dio_do_bits = 0

        self.dio_comms.last_rx_time_ms = int(getattr(meta, "rx_time_ms", None) or _now_ms())
        try:
            self.dio_comms.last_topic_id = int(getattr(meta, "topic_id", None))
        except Exception:
            self.dio_comms.last_topic_id = None
        try:
            self.dio_comms.last_seq = int(getattr(meta, "seq", None))
        except Exception:
            self.dio_comms.last_seq = None
        try:
            self.dio_comms.last_timestamp_ms = int(getattr(meta, "timestamp_ms", None))
        except Exception:
            self.dio_comms.last_timestamp_ms = None

        self._apply_lcu_limit_status_both(body.get("limit_status"))
        self._apply_lcu_lock_status_both(body.get("lock_status"))
        return True

    def _apply_lcu_limit_status_both(self, limit_status: Any) -> None:
        if not isinstance(limit_status, dict):
            self._update_limits_from_di_bits()
            return

        valid = _to_bool(limit_status.get("valid"))
        if valid is False:
            self._update_limits_from_di_bits()
            return

        applied_pan = self._apply_lcu_axis_limit_status(self.pan, limit_status.get("pan"))
        applied_tilt = self._apply_lcu_axis_limit_status(self.tilt, limit_status.get("tilt"))
        if not applied_pan or not applied_tilt:
            self._update_limits_from_di_bits()

    def _apply_lcu_axis_limit_status(self, axis_state: DriveState, payload: Any) -> bool:
        if not isinstance(payload, dict):
            return False
        min_active = _to_bool(payload.get("min"))
        max_active = _to_bool(payload.get("max"))
        if min_active is None or max_active is None:
            return False
        axis_state.limit_min_active = bool(min_active)
        axis_state.limit_max_active = bool(max_active)
        return True

    def _update_limits_from_di_bits(self) -> None:
        def bit(ch: int) -> Optional[bool]:
            try:
                if int(ch) < 0 or int(ch) > 15:
                    return None
                return bool((int(self.dio_di_bits) >> int(ch)) & 1)
            except Exception:
                return None

        self.pan.limit_min_active = bit(self.cfg.dio.pan_limit_min_di)
        self.pan.limit_max_active = bit(self.cfg.dio.pan_limit_max_di)
        self.tilt.limit_min_active = bit(self.cfg.dio.tilt_limit_min_di)
        self.tilt.limit_max_active = bit(self.cfg.dio.tilt_limit_max_di)

    def _apply_lcu_telemetry_periodic(self, meta: Any, payload: Dict[str, Any]) -> bool:
        body = payload.get("body")
        if not isinstance(body, dict):
            return False

        axis_val = body.get("axis")
        axis = _axis_name_from_axis_id(axis_val)
        if axis is None:
            return False
        st = self.pan if axis == "PAN" else self.tilt

        faults_bits = body.get("fault_bits")
        if isinstance(faults_bits, dict):
            allowed_faults = set(self.structs.fault_status_fields())
            st.faults = {k: int(bool(faults_bits.get(k))) for k in allowed_faults if k in faults_bits}
            try:
                st.enabled = int(st.faults.get("drive_disable", 0) or 0) == 0
            except Exception:
                pass

        if "fault_raw" in body:
            try:
                st.fault_raw_code = int(body.get("fault_raw") or 0)
            except Exception:
                st.fault_raw_code = None
        if "drive_connected" in body:
            try:
                st.drive_connected = bool(body.get("drive_connected"))
            except Exception:
                st.drive_connected = None
        if "motor_current" in body:
            st.motor_current = _to_float(body.get("motor_current"))
        if "dc_bus" in body:
            st.dc_bus = _to_float(body.get("dc_bus"))

        lock_status = body.get("lock_status")
        self._apply_lcu_lock_status_present_axes(lock_status)
        if not isinstance(lock_status, dict):
            self._apply_lcu_axis_lock_status(st, lock_status, axis)

        feedback_updated = False
        if "angle_feedback" in body or "angle_feedback_register" in body:
            feedback_utc_us = _to_int(body.get("local_time_utc_us")) or _to_int(payload.get("local_time_utc_us"))
            feedback_drv_us = _to_int(body.get("lcu_drv_timestamp_us")) or _to_int(payload.get("lcu_drv_timestamp_us"))
            fallback_ms = int(getattr(meta, "rx_time_ms", None) or _now_ms())
            feedback_ms = self._feedback_time_ms_from_remote_utc(
                remote_utc_us=feedback_utc_us,
                local_rx_utc_us=fallback_ms * 1000,
                fallback_ms=fallback_ms,
            )
            self._apply_lcu_angle_feedback(
                st,
                angle_feedback=body.get("angle_feedback"),
                register=body.get("angle_feedback_register"),
                speed_feedback_deg_s=body.get("speed_feedback_deg_s"),
                feedback_ms=feedback_ms,
                source_tag="TelemetryPeriodic",
                lcu_drv_timestamp_us=feedback_drv_us,
                local_time_utc_us=feedback_utc_us,
            )
            feedback_updated = True

        st.last_rx_kind = "TelemetryPeriodic"
        st.last_rx_payload = payload
        self._update_comms(st, meta)
        if feedback_updated:
            self.axis_feedback_changed.emit(st.axis_name)
        if self.link_state != "OK":
            self.link_state = "OK"
        return True

    def _apply_lcu_telemetry_continuous_segmented(self, meta: Any, payload: Dict[str, Any]) -> bool:
        axis = _axis_name_from_axis_id(payload.get("axis"))
        if axis is None:
            return False

        feedback_sequence = _to_int(payload.get("feedback_sequence"))
        segment_index = _to_int(payload.get("segment_index"))
        segment_count = _to_int(payload.get("segment_count")) or 1
        if segment_index is None:
            return False

        pending = self._continuous_segment_pending.get(axis)
        if pending is None or pending.get("feedback_sequence") != feedback_sequence:
            if pending is not None and pending.get("segments"):
                log.warning(
                    "%s continuous segment set dropped incomplete: feedback_sequence=%s got=%s/%s",
                    axis,
                    pending.get("feedback_sequence"),
                    sorted(pending["segments"].keys()),
                    pending.get("segment_count"),
                )
            pending = {
                "feedback_sequence": feedback_sequence,
                "segment_count": segment_count,
                "segments": {},
            }
            self._continuous_segment_pending[axis] = pending

        pending["segment_count"] = segment_count
        pending["segments"][segment_index] = payload

        if len(pending["segments"]) < int(pending["segment_count"]):
            # Recognized and buffered, but nothing to apply yet: report as
            # handled so the caller doesn't fall through to axis-payload
            # matching (which would log a spurious "no match" warning for
            # every partial segment) or emit a changed signal for no reason.
            return True

        del self._continuous_segment_pending[axis]
        merged: Dict[str, Any] = {}
        for idx in sorted(pending["segments"].keys()):
            merged.update(pending["segments"][idx])

        # Map schema_version=2 correlation timestamps onto the field names the
        # single-message continuous handler expects.
        if "local_time_utc_us" not in merged and "feedback_sample_wallclock_us" in merged:
            merged["local_time_utc_us"] = merged.get("feedback_sample_wallclock_us")
        if "lcu_drv_timestamp_us" not in merged and "feedback_sample_monotonic_us" in merged:
            merged["lcu_drv_timestamp_us"] = merged.get("feedback_sample_monotonic_us")

        return self._apply_lcu_telemetry_continuous(meta, merged)

    def _apply_lcu_telemetry_continuous(self, meta: Any, payload: Dict[str, Any]) -> bool:
        axis = _axis_name_from_axis_id(payload.get("axis"))
        if axis is None:
            return False
        st = self.pan if axis == "PAN" else self.tilt

        lock_status = payload.get("lock_status")
        self._apply_lcu_lock_status_present_axes(lock_status)
        if not isinstance(lock_status, dict):
            self._apply_lcu_axis_lock_status(st, lock_status, axis)

        feedback_updated = False
        if "angle_feedback" in payload or "angle_feedback_register" in payload:
            feedback_utc_us = _to_int(payload.get("local_time_utc_us"))
            feedback_drv_us = _to_int(payload.get("lcu_drv_timestamp_us"))
            fallback_ms = int(getattr(meta, "rx_time_ms", None) or _now_ms())
            feedback_ms = self._feedback_time_ms_from_remote_utc(
                remote_utc_us=feedback_utc_us,
                local_rx_utc_us=fallback_ms * 1000,
                fallback_ms=fallback_ms,
            )
            self._apply_lcu_angle_feedback(
                st,
                angle_feedback=payload.get("angle_feedback"),
                register=payload.get("angle_feedback_register"),
                speed_feedback_deg_s=payload.get("speed_feedback_deg_s"),
                feedback_ms=feedback_ms,
                source_tag="TelemetryContinuous",
                lcu_drv_timestamp_us=feedback_drv_us,
                local_time_utc_us=feedback_utc_us,
            )
            feedback_updated = True

        st.last_rx_kind = "continuous"
        st.last_rx_payload = payload
        self._update_comms(st, meta)
        if feedback_updated:
            self.axis_feedback_changed.emit(st.axis_name)
        if self.link_state != "OK":
            self.link_state = "OK"
        return True

    def _apply_lcu_angle_feedback(
        self,
        st: DriveState,
        angle_feedback: Any,
        register: Any,
        speed_feedback_deg_s: Any,
        feedback_ms: int,
        *,
        source_tag: str = "unknown",
        lcu_drv_timestamp_us: Optional[int] = None,
        local_time_utc_us: Optional[int] = None,
    ) -> None:
        angle = _decode_lcu_angle_feedback_deg(angle_feedback)
        feedback_ms = self._normalize_feedback_sample_time_ms(
            st,
            feedback_ms,
            actual_deg=angle,
            source_tag=source_tag,
            lcu_drv_timestamp_us=_to_int(lcu_drv_timestamp_us),
            local_time_utc_us=_to_int(local_time_utc_us),
        )
        if self._should_reject_feedback_sample(
            st,
            actual_deg=angle,
            feedback_ms=feedback_ms,
            measured_velocity_deg_s=_to_float(speed_feedback_deg_s),
            lcu_drv_timestamp_us=_to_int(lcu_drv_timestamp_us),
            local_time_utc_us=_to_int(local_time_utc_us),
            source_tag=source_tag,
        ):
            return
        st.angle_feedback_deg = angle
        reg = str(register).strip() if register is not None else ""
        st.angle_feedback_register = reg or None
        st.feedback_lcu_drv_timestamp_us = _to_int(lcu_drv_timestamp_us)
        st.feedback_local_time_utc_us = _to_int(local_time_utc_us)
        actual_deg = float(st.angle_feedback_deg) if st.angle_feedback_deg is not None else None
        velocity = _to_float(speed_feedback_deg_s)
        self._apply_feedback_sample(st, actual_deg, feedback_ms, measured_velocity_deg_s=velocity)

    def _apply_lcu_lock_status_both(self, lock_status: Any) -> None:
        if not isinstance(lock_status, dict):
            return
        self._apply_lcu_axis_lock_status(self.pan, lock_status, "PAN")
        self._apply_lcu_axis_lock_status(self.tilt, lock_status, "TILT")

    def _apply_lcu_lock_status_present_axes(self, lock_status: Any) -> None:
        if not isinstance(lock_status, dict):
            return
        if isinstance(lock_status.get("pan"), dict):
            self._apply_lcu_axis_lock_status(self.pan, lock_status, "PAN")
        if isinstance(lock_status.get("tilt"), dict):
            self._apply_lcu_axis_lock_status(self.tilt, lock_status, "TILT")

    def _apply_lcu_axis_lock_status(self, st: DriveState, lock_status: Any, axis_name: str) -> None:
        state_text = "UNKNOWN"
        locked: Optional[bool] = None
        sensor_a: Optional[int] = None
        sensor_b: Optional[int] = None
        valid = False

        if isinstance(lock_status, dict):
            connected = bool(lock_status.get("connected"))
            di_valid = bool(lock_status.get("di_valid"))
            axis_obj = lock_status.get(str(axis_name or "").lower())
            if connected and di_valid and isinstance(axis_obj, dict):
                valid = bool(axis_obj.get("valid"))
                sensor_a = _to_int(axis_obj.get("sensor_a"))
                sensor_b = _to_int(axis_obj.get("sensor_b"))
                raw_state = str(axis_obj.get("state") or "").upper().strip()
                if valid and raw_state in ("LOCKED", "UNLOCKED", "INTERMEDIATE"):
                    state_text = raw_state
                elif raw_state:
                    state_text = raw_state

        if state_text == "LOCKED":
            locked = True
        elif state_text == "UNLOCKED":
            locked = False

        st.locked = locked
        st.lock_state_text = state_text
        st.lock_state_valid = valid
        st.lock_sensor_a = sensor_a
        st.lock_sensor_b = sensor_b

    def _apply_lcu_reply(self, meta: Any, payload: Dict[str, Any]) -> bool:
        body = payload.get("body")
        if not isinstance(body, dict):
            return False
        drive_state = body.get("drive_state")
        if not isinstance(drive_state, dict):
            return False

        updated = False
        feedback_updated_axes: list[str] = []
        if isinstance(drive_state.get("pan"), dict):
            updated |= self._apply_axis_state_obj(self.pan, drive_state.get("pan"))
            self.pan.last_rx_kind = "Reply"
            self.pan.last_rx_payload = payload
            self._update_comms(self.pan, meta)
        if isinstance(drive_state.get("tilt"), dict):
            updated |= self._apply_axis_state_obj(self.tilt, drive_state.get("tilt"))
            self.tilt.last_rx_kind = "Reply"
            self.tilt.last_rx_payload = payload
            self._update_comms(self.tilt, meta)

        self._apply_lcu_lock_status_present_axes(body.get("lock_status"))

        feedback_state = body.get("feedback_state")
        if isinstance(feedback_state, dict):
            fallback_feedback_ms = int(getattr(meta, "rx_time_ms", None) or _now_ms())
            root_utc_us = _to_int(payload.get("local_time_utc_us"))
            root_lcu_drv_timestamp_us = _to_int(payload.get("lcu_drv_timestamp_us"))
            for axis_key, axis_state in (("pan", self.pan), ("tilt", self.tilt)):
                axis_feedback = feedback_state.get(axis_key)
                if not isinstance(axis_feedback, dict):
                    continue
                if "angle_feedback" not in axis_feedback and "angle_feedback_register" not in axis_feedback:
                    continue
                axis_utc_us = _to_int(axis_feedback.get("local_time_utc_us"))
                axis_lcu_drv_timestamp_us = _to_int(axis_feedback.get("lcu_drv_timestamp_us"))
                resolved_utc_us = axis_utc_us if axis_utc_us is not None else root_utc_us
                feedback_ms = self._feedback_time_ms_from_remote_utc(
                    remote_utc_us=resolved_utc_us,
                    local_rx_utc_us=fallback_feedback_ms * 1000,
                    fallback_ms=fallback_feedback_ms,
                )
                self._apply_lcu_angle_feedback(
                    axis_state,
                    angle_feedback=axis_feedback.get("angle_feedback"),
                    register=axis_feedback.get("angle_feedback_register"),
                    speed_feedback_deg_s=axis_feedback.get("speed_feedback_deg_s"),
                    feedback_ms=feedback_ms,
                    source_tag="Reply.feedback_state",
                    lcu_drv_timestamp_us=axis_lcu_drv_timestamp_us if axis_lcu_drv_timestamp_us is not None else root_lcu_drv_timestamp_us,
                    local_time_utc_us=axis_utc_us if axis_utc_us is not None else root_utc_us,
                )
                feedback_updated_axes.append(axis_state.axis_name)

        if (updated or feedback_updated_axes) and self.link_state != "OK":
            self.link_state = "OK"
        for axis_name in feedback_updated_axes:
            self.axis_feedback_changed.emit(axis_name)
        return updated or bool(feedback_updated_axes)

    def _update_lcu_clock_skew(self, *, remote_utc_us: Optional[int], local_rx_utc_us: int) -> Optional[int]:
        remote = _to_int(remote_utc_us)
        if remote is None:
            return self.lcu_clock_skew_est_us
        sample = int(local_rx_utc_us) - int(remote)
        self._lcu_clock_skew_samples_us.append(int(sample))
        samples = sorted(self._lcu_clock_skew_samples_us)
        percentile = float(getattr(self.cfg.feedback_filter, "clock_skew_percentile", 0.20))
        idx = int(round(percentile * float(max(0, len(samples) - 1))))
        idx = max(0, min(len(samples) - 1, idx))
        self.lcu_clock_skew_est_us = int(samples[idx])
        return self.lcu_clock_skew_est_us

    def _feedback_time_ms_from_drive_clock(
        self,
        axis: DriveState,
        *,
        lcu_drv_timestamp_us: Optional[int],
        fallback_ms: int,
    ) -> int:
        prev_ms = axis._feedback_prev_time_ms
        prev_drv_us = axis.feedback_lcu_drv_timestamp_us
        current_drv_us = _to_int(lcu_drv_timestamp_us)
        if prev_ms is None or prev_drv_us is None or current_drv_us is None:
            return int(fallback_ms)
        if int(current_drv_us) < int(prev_drv_us):
            return int(fallback_ms)
        drv_delta_us = max(0, int(current_drv_us) - int(prev_drv_us))
        return int(prev_ms) + int(round(float(drv_delta_us) / 1000.0))

    def _feedback_time_ms_from_remote_utc(
        self,
        *,
        remote_utc_us: Optional[int],
        local_rx_utc_us: int,
        fallback_ms: int,
    ) -> int:
        remote = _to_int(remote_utc_us)
        if remote is None:
            return int(fallback_ms)
        # In the local simulator path the reported UTC timestamp is already on
        # the same host clock as the receiver. Using it directly avoids the skew
        # estimate wobble that can make sample times appear to move backwards.
        direct_delta_us = abs(int(local_rx_utc_us) - int(remote))
        direct_delta_accept_us = int(getattr(self.cfg.feedback_filter, "clock_direct_delta_accept_us", 250_000))
        if direct_delta_us <= direct_delta_accept_us:
            return int(remote // 1000)
        skew_est_us = self._update_lcu_clock_skew(remote_utc_us=remote, local_rx_utc_us=int(local_rx_utc_us))
        if skew_est_us is None:
            return int(fallback_ms)
        local_sample_utc_us = int(remote) + int(skew_est_us)
        return int(local_sample_utc_us // 1000)

    def _apply_axis_state_obj(self, axis: DriveState, axis_state_obj: Dict[str, Any]) -> bool:
        allowed = self.structs.drive_axis_state_fields()
        coerced, warnings = coerce_struct_fields(axis_state_obj, allowed)
        if warnings:
            self.event_log.warn(f"{axis.axis_name} state: " + "; ".join(warnings[:3]))
        axis.velocity = _to_float(coerced.get("velocity"))
        axis.accel = _to_float(coerced.get("accel"))
        axis.decel = _to_float(coerced.get("decel"))
        drive = self.cfg.drive_pan if axis.axis_name == "PAN" else self.cfg.drive_tilt
        target_deg_raw = _decode_lcu_abs_angle_deg(coerced.get("target_deg"))
        target_pos_raw = _decode_lcu_abs_angle_deg(coerced.get("target_pos"))
        axis.target_deg = (
            abs_encoder_deg_to_ui_rel_deg(target_deg_raw, zero_abs_deg=drive.zero_offset_deg)
            if target_deg_raw is not None
            else None
        )
        axis.target_pos = (
            abs_encoder_deg_to_ui_rel_deg(target_pos_raw, zero_abs_deg=drive.zero_offset_deg)
            if target_pos_raw is not None
            else None
        )
        return True

    def _update_comms(self, axis: DriveState, meta: Any) -> None:
        axis.comms.last_rx_time_ms = int(getattr(meta, "rx_time_ms", None) or _now_ms())
        try:
            axis.comms.last_topic_id = int(getattr(meta, "topic_id", None))
        except Exception:
            axis.comms.last_topic_id = None
        try:
            axis.comms.last_seq = int(getattr(meta, "seq", None))
        except Exception:
            axis.comms.last_seq = None
        try:
            axis.comms.last_timestamp_ms = int(getattr(meta, "timestamp_ms", None))
        except Exception:
            axis.comms.last_timestamp_ms = None

    def _apply_axis_payload(
        self,
        axis: DriveState,
        payload: Dict[str, Any],
        axis_state_path: str,
        fault_path: str,
        actual_deg_path: str,
        topic_id: Optional[int],
        seq: Any,
        timestamp_ms: Any,
        rx_time_ms: Any,
    ) -> bool:
        updated = False
        axis_state_obj = get_by_path(payload, axis_state_path)
        if axis_state_obj is not None:
            allowed = self.structs.drive_axis_state_fields()
            coerced, warnings = coerce_struct_fields(axis_state_obj, allowed)
            if warnings:
                self.event_log.warn(f"{axis.axis_name} state: " + "; ".join(warnings[:3]))
            axis.velocity = _to_float(coerced.get("velocity"))
            axis.accel = _to_float(coerced.get("accel"))
            axis.decel = _to_float(coerced.get("decel"))
            drive = self.cfg.drive_pan if axis.axis_name == "PAN" else self.cfg.drive_tilt
            target_deg_raw = _decode_lcu_abs_angle_deg(coerced.get("target_deg"))
            target_pos_raw = _decode_lcu_abs_angle_deg(coerced.get("target_pos"))
            axis.target_deg = (
                abs_encoder_deg_to_ui_rel_deg(target_deg_raw, zero_abs_deg=drive.zero_offset_deg)
                if target_deg_raw is not None
                else None
            )
            axis.target_pos = (
                abs_encoder_deg_to_ui_rel_deg(target_pos_raw, zero_abs_deg=drive.zero_offset_deg)
                if target_pos_raw is not None
                else None
            )
            updated = True

        faults_obj = get_by_path(payload, fault_path)
        if faults_obj is not None:
            allowed_faults = set(self.structs.fault_status_fields())
            if isinstance(faults_obj, dict):
                axis.faults = {k: int(faults_obj.get(k) or 0) for k in allowed_faults if k in faults_obj}
                if "raw_code" in faults_obj:
                    try:
                        axis.fault_raw_code = int(faults_obj.get("raw_code") or 0)
                    except Exception:
                        axis.fault_raw_code = None
                if "drive_disable" in axis.faults:
                    try:
                        axis.enabled = int(axis.faults.get("drive_disable", 0) or 0) == 0
                    except Exception:
                        pass
            updated = True

        feedback_updated = False
        if bool(getattr(self.cfg.app, "simulated_telemetry", False)) and actual_deg_path:
            actual = get_by_path(payload, actual_deg_path)
            if actual is not None:
                drive = self.cfg.drive_pan if axis.axis_name == "PAN" else self.cfg.drive_tilt
                raw = _decode_lcu_abs_angle_deg(actual)
                axis.actual_deg = (
                    abs_encoder_deg_to_ui_rel_deg(raw, zero_abs_deg=drive.zero_offset_deg)
                    if raw is not None
                    else None
                )
                self._apply_feedback_sample(
                    axis,
                    axis.actual_deg,
                    int(rx_time_ms) if rx_time_ms is not None else _now_ms(),
                )
                feedback_updated = True
                updated = True

        if updated:
            axis.comms.last_rx_time_ms = int(rx_time_ms) if rx_time_ms is not None else _now_ms()
            axis.comms.last_topic_id = topic_id
            axis.comms.last_seq = int(seq) if seq is not None else None
            axis.comms.last_timestamp_ms = int(timestamp_ms) if timestamp_ms is not None else None
            if feedback_updated:
                self.axis_feedback_changed.emit(axis.axis_name)
        return updated

    def _apply_feedback_sample(
        self,
        axis: DriveState,
        actual_deg: Optional[float],
        feedback_ms: int,
        *,
        measured_velocity_deg_s: Optional[float] = None,
    ) -> None:
        axis.actual_deg = None if actual_deg is None else float(actual_deg)
        axis.feedback_sample_time_ms = int(feedback_ms)
        if actual_deg is None:
            axis.feedback_velocity_deg_s = None
            axis.feedback_accel_deg_s2 = None
            axis._feedback_prev_deg = None
            axis._feedback_prev_time_ms = None
            axis._feedback_prev_velocity_deg_s = None
            return

        prev_deg = axis._feedback_prev_deg
        prev_ms = axis._feedback_prev_time_ms
        prev_velocity = axis._feedback_prev_velocity_deg_s
        if measured_velocity_deg_s is not None:
            resolved_velocity = float(measured_velocity_deg_s)
            if prev_deg is not None and prev_ms is not None and int(feedback_ms) > int(prev_ms):
                dt_s = max(1e-3, (int(feedback_ms) - int(prev_ms)) / 1000.0)
                delta_deg = float(actual_deg) - float(prev_deg)
                if axis.axis_name == "PAN":
                    delta_deg = wrap_m180_180(delta_deg)
                derived_velocity = float(delta_deg / dt_s)
                ff_cfg = self.cfg.feedback_filter
                near_zero_speed = float(ff_cfg.velocity_fallback_near_zero_speed_deg_s)
                min_derived_velocity = float(ff_cfg.velocity_fallback_min_derived_velocity_deg_s)
                min_delta = float(ff_cfg.velocity_fallback_min_delta_deg)
                # WHY: some LCU firmware builds quantize speed feedback to 0.0 while
                # the angle feedback is still advancing (known zero-velocity
                # quantization defect); fall back to the angle-derived rate so the
                # tracking loop sees consistent signed motion in both directions.
                if abs(resolved_velocity) < near_zero_speed and (
                    abs(derived_velocity) >= min_derived_velocity or abs(delta_deg) >= min_delta
                ):
                    resolved_velocity = derived_velocity
            axis.feedback_velocity_deg_s = resolved_velocity
            if prev_velocity is None or prev_ms is None or int(feedback_ms) <= int(prev_ms):
                axis.feedback_accel_deg_s2 = 0.0
            else:
                dt_s = max(1e-3, (int(feedback_ms) - int(prev_ms)) / 1000.0)
                axis.feedback_accel_deg_s2 = float((float(resolved_velocity) - float(prev_velocity)) / dt_s)
            axis._feedback_prev_deg = float(actual_deg)
            axis._feedback_prev_time_ms = int(feedback_ms)
            axis._feedback_prev_velocity_deg_s = axis.feedback_velocity_deg_s
            return
        if prev_deg is None or prev_ms is None or int(feedback_ms) <= int(prev_ms):
            axis.feedback_velocity_deg_s = 0.0
            axis.feedback_accel_deg_s2 = 0.0
        else:
            dt_s = max(1e-3, (int(feedback_ms) - int(prev_ms)) / 1000.0)
            delta_deg = float(actual_deg) - float(prev_deg)
            if axis.axis_name == "PAN":
                delta_deg = wrap_m180_180(delta_deg)
            velocity = delta_deg / dt_s
            axis.feedback_velocity_deg_s = float(velocity)
            if prev_velocity is None:
                axis.feedback_accel_deg_s2 = 0.0
            else:
                axis.feedback_accel_deg_s2 = float((float(velocity) - float(prev_velocity)) / dt_s)

        axis._feedback_prev_deg = float(actual_deg)
        axis._feedback_prev_time_ms = int(feedback_ms)
        axis._feedback_prev_velocity_deg_s = axis.feedback_velocity_deg_s

    def _normalize_feedback_sample_time_ms(
        self,
        axis: DriveState,
        feedback_ms: int,
        *,
        actual_deg: Optional[float],
        source_tag: str,
        lcu_drv_timestamp_us: Optional[int],
        local_time_utc_us: Optional[int],
    ) -> int:
        prev_ms = axis._feedback_prev_time_ms
        prev_drv_us = axis.feedback_lcu_drv_timestamp_us
        if prev_ms is None:
            return int(feedback_ms)
        if int(feedback_ms) >= int(prev_ms):
            return int(feedback_ms)
        regression_ms = int(prev_ms) - int(feedback_ms)
        if prev_drv_us is not None and lcu_drv_timestamp_us is not None and int(lcu_drv_timestamp_us) >= int(prev_drv_us):
            drv_delta_us = max(0, int(lcu_drv_timestamp_us) - int(prev_drv_us))
            stabilized_ms = int(prev_ms) + int(round(float(drv_delta_us) / 1000.0))
            stabilized_ms = max(int(prev_ms), int(stabilized_ms))
            log.warning(
                "%s feedback sample time stabilized source=%s prev=%s new=%s stable=%s delta=%s drv_prev=%r drv_new=%r utc_us=%r last_kind=%s",
                axis.axis_name,
                source_tag,
                prev_ms,
                feedback_ms,
                stabilized_ms,
                regression_ms,
                prev_drv_us,
                lcu_drv_timestamp_us,
                local_time_utc_us,
                axis.last_rx_kind,
            )
            return int(stabilized_ms)
        log.warning(
            "%s feedback sample time unresolved source=%s prev=%s new=%s delta=%s angle=%.3f drv_prev=%r drv_new=%r utc_us=%r last_kind=%s",
            axis.axis_name,
            source_tag,
            prev_ms,
            feedback_ms,
            regression_ms,
            float(actual_deg) if actual_deg is not None else float("nan"),
            prev_drv_us,
            lcu_drv_timestamp_us,
            local_time_utc_us,
            axis.last_rx_kind,
        )
        return int(feedback_ms)

    def _should_reject_feedback_sample(
        self,
        axis: DriveState,
        *,
        actual_deg: Optional[float],
        feedback_ms: int,
        measured_velocity_deg_s: Optional[float],
        lcu_drv_timestamp_us: Optional[int],
        local_time_utc_us: Optional[int],
        source_tag: str,
    ) -> bool:
        if actual_deg is None:
            return False
        prev_ms = axis._feedback_prev_time_ms
        prev_deg = axis._feedback_prev_deg
        # feedback_ms is now derived from remote UTC + clock-skew correction
        # (see _feedback_time_ms_from_remote_utc), which is comparable across
        # sources. The raw lcu_drv_timestamp_us counter is not: Reply
        # (command-echo, TCP) and Continuous (multicast telemetry) samples
        # interleave in real time but are not guaranteed to share one
        # monotonic counter base, so gating rejection on that counter alone
        # was dropping ~40% of genuinely valid, newer samples merely because
        # they arrived via the other source. The feedback_ms regression check
        # below is the authoritative, source-agnostic ordering gate now.
        if prev_ms is not None and int(feedback_ms) < int(prev_ms):
            regression_ms = int(prev_ms) - int(feedback_ms)
            if regression_ms <= 2:
                return False
            log.warning(
                "%s feedback rejected: sample time regressed source=%s prev=%s new=%s delta=%s angle=%.3f drv_us=%r utc_us=%r last_kind=%s",
                axis.axis_name,
                source_tag,
                prev_ms,
                feedback_ms,
                regression_ms,
                float(actual_deg),
                lcu_drv_timestamp_us,
                local_time_utc_us,
                axis.last_rx_kind,
            )
            return True
        if prev_deg is None or prev_ms is None:
            return False

        dt_s = max(1e-3, float(int(feedback_ms) - int(prev_ms)) / 1000.0)
        delta_deg = float(actual_deg) - float(prev_deg)
        if axis.axis_name == "PAN":
            delta_deg = wrap_m180_180(delta_deg)

        drive_cfg = self.cfg.drive_pan if axis.axis_name == "PAN" else self.cfg.drive_tilt
        max_rate = max(
            0.1,
            float(getattr(drive_cfg, "velocity", 0.0) or 0.0),
        )
        max_accel = max(
            0.1,
            float(getattr(drive_cfg, "accel", 0.0) or 0.0),
        )
        ff_cfg = self.cfg.feedback_filter
        command_buffer_ratio = max(0.0, float(ff_cfg.jump_reject_command_buffer_ratio))
        resolution_allowance = float(ff_cfg.jump_reject_resolution_allowance_deg)
        base_allowance = float(ff_cfg.jump_reject_base_allowance_deg)
        rate_margin = float(ff_cfg.jump_reject_rate_margin_multiplier)
        accel_margin = float(ff_cfg.jump_reject_accel_margin_multiplier)
        kinematic_allowance = (
            resolution_allowance
            + base_allowance
            + (max_rate * dt_s * rate_margin)
            + (0.5 * max_accel * dt_s * dt_s * accel_margin)
        )
        command_allowance = 0.0
        command_delta = None
        if axis.commanded_deg is not None:
            command_delta = float(axis.commanded_deg) - float(prev_deg)
            if axis.axis_name == "PAN":
                command_delta = wrap_m180_180(command_delta)
            command_allowance = (
                resolution_allowance
                + abs(float(command_delta)) * (1.0 + float(command_buffer_ratio))
            )
        max_plausible_delta = max(float(kinematic_allowance), float(command_allowance))
        if abs(float(delta_deg)) > float(max_plausible_delta):
            log.warning(
                "%s feedback rejected: implausible jump prev=%.3f new=%.3f dt=%.3fs delta=%.3f limit=%.3f "
                "commanded=%r command_delta=%r command_buffer_ratio=%.3f vel=%r",
                axis.axis_name,
                float(prev_deg),
                float(actual_deg),
                float(dt_s),
                float(delta_deg),
                float(max_plausible_delta),
                axis.commanded_deg,
                command_delta,
                float(command_buffer_ratio),
                measured_velocity_deg_s,
            )
            return True
        return False


def _to_float(v: Any) -> Optional[float]:
    try:
        if v is None:
            return None
        value = float(v)
        if not math.isfinite(value):
            return None
        return value
    except Exception:
        return None


def _to_int(v: Any) -> Optional[int]:
    try:
        if v is None:
            return None
        return int(v)
    except Exception:
        return None


def _to_bool(v: Any) -> Optional[bool]:
    try:
        if v is None:
            return None
        return bool(int(v))
    except Exception:
        try:
            return bool(v)
        except Exception:
            return None


def _to_str(v: Any) -> Optional[str]:
    try:
        if v is None:
            return None
        return str(v)
    except Exception:
        return None


def _decode_lcu_angle_feedback_deg(v: Any) -> Optional[float]:
    angle = _to_float(v)
    if angle is None:
        return None
    return float(angle) / 100.0


def _decode_lcu_abs_angle_deg(v: Any) -> Optional[float]:
    angle = _to_float(v)
    if angle is None:
        return None
    # Absolute encoder angles should stay within one turn; larger values are centi-degrees.
    if abs(float(angle)) > 360.0:
        angle = float(angle) / 100.0
    return float(angle)


def _now_ms() -> int:
    import time

    return int(time.time() * 1000)


def _now_utc_us() -> int:
    import time

    return int(time.time_ns() // 1000)


def _axis_name_from_axis_id(v: Any) -> Optional[str]:
    try:
        axis_id = int(v)
    except Exception:
        return None
    if axis_id == 2:
        return "PAN"
    if axis_id == 1:
        return "TILT"
    return None
