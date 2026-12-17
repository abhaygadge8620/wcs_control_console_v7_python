from __future__ import annotations

import socket
import struct
import time
from typing import Any, Callable, Dict, Optional

from wcs_hmi.config import AppConfig
from wcs_hmi.model.drive_state import DriveState, DriveStateModel
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.framing import encode_datagram


class WcsStatusMulticastPublisher:
    def __init__(
        self,
        cfg: AppConfig,
        structs: TelemetryStructs,
        model: DriveStateModel,
        status_provider: Callable[[], Dict[str, Any]],
        event_log: Any,
    ) -> None:
        self._cfg = cfg
        self._structs = structs
        self._model = model
        self._status_provider = status_provider
        self._event_log = event_log
        self._sock: Optional[socket.socket] = None
        self._seq: int = 0

    def start(self) -> None:
        if not bool(self._cfg.wcs_status_multicast.enabled):
            return
        self._setup_socket()
        self._event_log.info(
            "WCS status multicast TX configured: "
            f"group={self._cfg.wcs_status_multicast.group_addr}:{self._cfg.wcs_status_multicast.port} "
            f"iface={self._cfg.wcs_status_multicast.iface or 'default'} cadence_ms={self._cfg.wcs_status_multicast.cadence_ms}"
        )

    def stop(self) -> None:
        try:
            if self._sock is not None:
                self._sock.close()
        except Exception:
            pass
        self._sock = None

    def publish_now(self) -> None:
        if not bool(self._cfg.wcs_status_multicast.enabled):
            return
        self._setup_socket()
        if self._sock is None:
            return

        now_ms = int(time.time() * 1000)
        self._seq = (int(self._seq) + 1) & 0xFFFFFFFF
        payload = self._build_payload(now_ms=now_ms, seq=self._seq)
        datagram = encode_datagram(
            topic_id=int(self._cfg.wcs_status_multicast.topic_id),
            seq=int(self._seq),
            timestamp_ms=int(now_ms),
            payload_obj=payload,
            structs=self._structs,
        )
        try:
            self._sock.sendto(
                datagram,
                (
                    str(self._cfg.wcs_status_multicast.group_addr),
                    int(self._cfg.wcs_status_multicast.port),
                ),
            )
        except Exception as e:
            self._event_log.warn(f"WCS status multicast TX failed: {e}")

    def _setup_socket(self) -> None:
        if self._sock is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        ttl = max(0, min(255, int(self._cfg.wcs_status_multicast.ttl)))
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("B", ttl))
        try:
            sock.setsockopt(
                socket.IPPROTO_IP,
                socket.IP_MULTICAST_LOOP,
                1 if bool(self._cfg.wcs_status_multicast.loopback) else 0,
            )
        except OSError:
            pass
        iface_ip = str(self._cfg.wcs_status_multicast.iface).strip()
        if iface_ip:
            try:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface_ip))
            except OSError:
                pass
        self._sock = sock

    def _build_payload(self, *, now_ms: int, seq: int) -> Dict[str, Any]:
        status = self._status_provider() or {}
        panel = status.get("panel") if isinstance(status.get("panel"), dict) else {}
        joystick = status.get("joystick") if isinstance(status.get("joystick"), dict) else {}
        control = status.get("control") if isinstance(status.get("control"), dict) else {}
        motion = status.get("motion") if isinstance(status.get("motion"), dict) else {}

        tracker_link = self._link_from_tracker(self._model.tracker, now_ms, enabled=bool(self._cfg.tracker_telemetry.enabled))
        camera_link = self._link_from_tracker(self._model.camera, now_ms, enabled=bool(self._cfg.camera_telemetry.enabled))
        imu_link = self._link_from_tracker(self._model.imu, now_ms, enabled=bool(self._cfg.imu_telemetry.enabled))
        panel_link = self._link_from_external(
            enabled=bool(self._cfg.panel_io.enabled),
            connected=bool(panel.get("connected")),
            last_rx_time_ms=panel.get("last_rx_time_ms"),
            stale_after_ms=int(self._cfg.panel_io.staleness_ms),
        )
        joystick_link = self._link_from_external(
            enabled=bool(self._cfg.joystick.enabled),
            connected=bool(joystick.get("connected")),
            last_rx_time_ms=joystick.get("last_rx_time_ms"),
            stale_after_ms=int(self._cfg.joystick.multicast_staleness_ms),
        )

        system_condition, system_reason = self._system_summary(
            drive_link_state=str(self._model.link_state or "").upper().strip(),
            tracker_link=tracker_link["state"],
            camera_link=camera_link["state"],
            imu_link=imu_link["state"],
            panel_link=panel_link["state"],
            joystick_link=joystick_link["state"],
            motion_permitted=bool(control.get("motion_permitted", False)),
            estop_active=bool(control.get("estop_active", False)),
        )

        return {
            "header": {
                "topic": "WcsStatus",
                "topic_id": int(self._cfg.wcs_status_multicast.topic_id),
                "version": 1,
                "seq": int(seq),
                "timestamp_ms": int(now_ms),
                "source": str(self._cfg.wcs_status_multicast.source or "wcs_control_console_v4"),
                "instance": str(self._cfg.wcs_status_multicast.instance or "WCS-01"),
            },
            "system": {
                "condition": system_condition,
                "reason": system_reason,
                "simulated": bool(self._cfg.app.simulated_telemetry),
            },
            "links": {
                "drive_telemetry": {
                    "state": str(self._model.link_state or "LOST").upper().strip() or "LOST",
                    "last_rx_age_ms": self._axis_pair_last_age_ms(now_ms),
                },
                "tracker_telemetry": tracker_link,
                "camera_telemetry": camera_link,
                "imu_telemetry": imu_link,
                "panel_io": panel_link,
                "joystick": joystick_link,
            },
            "control": {
                "slew_source": str(control.get("slew_source") or "NONE"),
                "tracker_mode": str(control.get("tracker_mode") or "OFF"),
                "tracker_profile": str(control.get("tracker_profile") or ""),
                "tracker_enabled": bool(control.get("tracker_enabled", False)),
                "tracker_reason": str(control.get("tracker_reason") or ""),
                "motion_permitted": bool(control.get("motion_permitted", False)),
                "estop_active": bool(control.get("estop_active", False)),
                "push_button_interlock_ok": bool(control.get("push_button_interlock_ok", False)),
            },
            "axes": {
                "pan": self._axis_payload(self._model.pan, now_ms, bool(motion.get("PAN", False))),
                "tilt": self._axis_payload(self._model.tilt, now_ms, bool(motion.get("TILT", False))),
            },
        }

    def _axis_payload(self, axis: DriveState, now_ms: int, moving: bool) -> Dict[str, Any]:
        return {
            "enabled": bool(axis.enabled),
            "locked": _maybe_bool(axis.locked),
            "lock_state": str(axis.lock_state_text or "UNKNOWN"),
            "stale": bool(axis.comms.stale),
            "fault_state": self._axis_fault_state(axis),
            "moving": bool(moving),
            "actual_deg": _maybe_float(axis.actual_deg),
            "commanded_deg": _maybe_float(axis.commanded_deg),
            "velocity_deg_s": _maybe_float(
                axis.feedback_velocity_deg_s if axis.feedback_velocity_deg_s is not None else axis.velocity
            ),
            "limit_min_active": _maybe_bool(axis.limit_min_active),
            "limit_max_active": _maybe_bool(axis.limit_max_active),
            "last_rx_age_ms": _age_ms(axis.comms.last_rx_time_ms, now_ms),
            "last_topic_id": _maybe_int(axis.comms.last_topic_id),
            "last_seq": _maybe_int(axis.comms.last_seq),
        }

    def _axis_fault_state(self, axis: DriveState) -> str:
        if bool(axis.comms.stale):
            return "STALE"
        if axis.is_critical_fault_active(self._cfg.safety.critical_fault_fields):
            return "CRIT"
        healthy = axis.system_healthy()
        if healthy is True:
            return "OK"
        if any(int(v or 0) != 0 for v in (axis.faults or {}).values()):
            return "FAULT"
        return "UNKNOWN"

    def _link_from_tracker(self, obj: Any, now_ms: int, *, enabled: bool) -> Dict[str, Any]:
        if not enabled:
            return {"state": "DISABLED", "last_rx_age_ms": None}
        last_rx = getattr(obj, "last_rx_time_ms", None)
        stale = bool(getattr(obj, "stale", True))
        if last_rx is None:
            return {"state": "LOST", "last_rx_age_ms": None}
        return {"state": "STALE" if stale else "OK", "last_rx_age_ms": _age_ms(last_rx, now_ms)}

    def _link_from_external(
        self,
        *,
        enabled: bool,
        connected: bool,
        last_rx_time_ms: Any,
        stale_after_ms: int,
    ) -> Dict[str, Any]:
        if not enabled:
            return {"state": "DISABLED", "last_rx_age_ms": None}
        age_ms = _age_ms(last_rx_time_ms, int(time.time() * 1000))
        if connected:
            return {"state": "OK", "last_rx_age_ms": age_ms}
        if age_ms is None:
            return {"state": "LOST", "last_rx_age_ms": None}
        if age_ms > int(stale_after_ms):
            return {"state": "STALE", "last_rx_age_ms": age_ms}
        return {"state": "UNKNOWN", "last_rx_age_ms": age_ms}

    def _axis_pair_last_age_ms(self, now_ms: int) -> Optional[int]:
        ages = [
            age
            for age in (
                _age_ms(self._model.pan.comms.last_rx_time_ms, now_ms),
                _age_ms(self._model.tilt.comms.last_rx_time_ms, now_ms),
            )
            if age is not None
        ]
        if not ages:
            return None
        return min(ages)

    def _system_summary(
        self,
        *,
        drive_link_state: str,
        tracker_link: str,
        camera_link: str,
        imu_link: str,
        panel_link: str,
        joystick_link: str,
        motion_permitted: bool,
        estop_active: bool,
    ) -> tuple[str, str]:
        if drive_link_state == "LOST":
            return "LOST", "DRIVE_LINK_LOST"
        if estop_active:
            return "FAULT", "ESTOP"
        if self._axis_fault_state(self._model.pan) == "CRIT" or self._axis_fault_state(self._model.tilt) == "CRIT":
            return "FAULT", "AXIS_FAULT"
        if bool(self._cfg.app.simulated_telemetry):
            return "DEGRADED", "SIMULATION"
        if drive_link_state == "STALE":
            return "DEGRADED", "DRIVE_LINK_STALE"
        for link_state, reason in (
            (tracker_link, "TRACKER_STALE"),
            (camera_link, "CAMERA_STALE"),
            (imu_link, "IMU_STALE"),
            (panel_link, "PANEL_IO_STALE"),
            (joystick_link, "JOYSTICK_STALE"),
        ):
            if link_state == "STALE":
                return "DEGRADED", reason
        if self._axis_fault_state(self._model.pan) == "FAULT" or self._axis_fault_state(self._model.tilt) == "FAULT":
            return "DEGRADED", "AXIS_FAULT"
        if not motion_permitted:
            return "DEGRADED", "INTERLOCK"
        return "OK", "NONE"


def _maybe_float(value: Any) -> Optional[float]:
    try:
        if value is None:
            return None
        return float(value)
    except Exception:
        return None


def _maybe_int(value: Any) -> Optional[int]:
    try:
        if value is None:
            return None
        return int(value)
    except Exception:
        return None


def _maybe_bool(value: Any) -> Optional[bool]:
    if value is None:
        return None
    return bool(value)


def _age_ms(last_rx_time_ms: Any, now_ms: int) -> Optional[int]:
    try:
        if last_rx_time_ms is None:
            return None
        return max(0, int(now_ms) - int(last_rx_time_ms))
    except Exception:
        return None
