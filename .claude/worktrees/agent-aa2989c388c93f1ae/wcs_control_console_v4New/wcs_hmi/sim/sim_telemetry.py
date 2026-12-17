from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Dict, Optional

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from wcs_hmi.config import AppConfig
from wcs_hmi.axis_calibration import ui_rel_deg_to_abs_encoder_deg
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.wcs_log.event_log import EventLog


@dataclass(frozen=True)
class SimMeta:
    topic_id: int
    seq: int
    timestamp_ms: int
    rx_time_ms: int


class SimTelemetrySource(QObject):
    telemetry_generated = pyqtSignal(object, object)  # meta, payload(dict)

    def __init__(self, cfg: AppConfig, structs: TelemetryStructs, event_log: EventLog) -> None:
        super().__init__()
        self._cfg = cfg
        self._structs = structs
        self._event_log = event_log
        self._timer: Optional[QTimer] = None
        self._seq = 0
        self._pan_cmd = 0.0
        self._tilt_cmd = 0.0
        self._pan_actual = 0.0
        self._tilt_actual = 0.0
        self._prev_pan_actual = 0.0
        self._prev_tilt_actual = 0.0
        self._pan_faults = {k: 0 for k in structs.fault_status_fields()}
        self._tilt_faults = {k: 0 for k in structs.fault_status_fields()}

    def start(self) -> None:
        if self._timer is not None:
            return
        self._event_log.info("Simulated Telemetry Mode enabled")
        self._timer = QTimer(self)
        self._timer.setInterval(50)
        self._timer.timeout.connect(self._tick)
        self._timer.start()

    def stop(self) -> None:
        if self._timer:
            self._timer.stop()
            self._timer.deleteLater()
        self._timer = None

    def _tick(self) -> None:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        now_ms = int(time.time() * 1000)

        self._pan_cmd = _sine(now_ms, period_ms=7000, amp=60.0)
        self._tilt_cmd = _sine(now_ms + 1000, period_ms=9000, amp=25.0) - 10.0

        self._prev_pan_actual = self._pan_actual
        self._prev_tilt_actual = self._tilt_actual
        self._pan_actual = _first_order(self._pan_actual, self._pan_cmd, tau=0.12)
        self._tilt_actual = _first_order(self._tilt_actual, self._tilt_cmd, tau=0.18)

        payload = {
            "axes": {
                "PAN": {"state": self._axis_state("PAN", self._pan_cmd, self._pan_actual), "faults": dict(self._pan_faults)},
                "TILT": {"state": self._axis_state("TILT", self._tilt_cmd, self._tilt_actual), "faults": dict(self._tilt_faults)},
            }
        }

        topic_id = int(self._cfg.topics.telemetry_topic_ids[0]) if self._cfg.topics.telemetry_topic_ids else 0
        meta = SimMeta(topic_id=topic_id, seq=self._seq, timestamp_ms=now_ms, rx_time_ms=now_ms)
        self.telemetry_generated.emit(meta, payload)

        dio_payload = self._dio_payload()
        if dio_payload is not None:
            self.telemetry_generated.emit(meta, dio_payload)

    def _axis_state(self, axis: str, commanded_deg: float, actual_deg: float) -> Dict[str, Any]:
        fields = set(self._structs.drive_axis_state_fields())
        out: Dict[str, Any] = {}
        drive = self._cfg.drive_pan if axis == "PAN" else self._cfg.drive_tilt
        cmd_phys = ui_rel_deg_to_abs_encoder_deg(commanded_deg, zero_abs_deg=drive.zero_offset_deg)
        act_phys = ui_rel_deg_to_abs_encoder_deg(actual_deg, zero_abs_deg=drive.zero_offset_deg)
        prev_actual = self._prev_pan_actual if axis == "PAN" else self._prev_tilt_actual
        speed_feedback_deg_s = float(actual_deg - prev_actual) / 0.05
        if "has_motion_params" in fields:
            out["has_motion_params"] = 1
        if "velocity" in fields:
            out["velocity"] = 15.0
        if "accel" in fields:
            out["accel"] = 60.0
        if "decel" in fields:
            out["decel"] = 60.0
        if "target_deg" in fields:
            out["target_deg"] = float(cmd_phys)
        if "target_pos" in fields:
            out["target_pos"] = float(act_phys)
        out["angle_feedback"] = float(act_phys * 100.0)
        out["angle_feedback_register"] = "simulated_resolver"
        out["speed_feedback_deg_s"] = float(speed_feedback_deg_s)
        if "last_update_ms" in fields:
            out["last_update_ms"] = int(time.time() * 1000) & 0xFFFFFFFF
        return out

    def _dio_payload(self) -> Optional[Dict[str, Any]]:
        di_bits = 0

        # Simple limit simulation: assert limit when actual position is near the configured extremes.
        pan = self._cfg.drive_pan
        tilt = self._cfg.drive_tilt
        tol = 2.0

        pan_min = self._pan_actual <= (pan.min_deg + tol)
        pan_max = self._pan_actual >= (pan.max_deg - tol)
        tilt_min = self._tilt_actual <= (tilt.min_deg + tol)
        tilt_max = self._tilt_actual >= (tilt.max_deg - tol)

        def set_bit(ch: int, on: bool) -> None:
            nonlocal di_bits
            if ch < 0 or ch > 15:
                return
            if on:
                di_bits |= 1 << ch

        set_bit(int(self._cfg.dio.pan_limit_min_di), pan_min)
        set_bit(int(self._cfg.dio.pan_limit_max_di), pan_max)
        set_bit(int(self._cfg.dio.tilt_limit_min_di), tilt_min)
        set_bit(int(self._cfg.dio.tilt_limit_max_di), tilt_max)

        return {
            "v": 1,
            "id": "dio_continuous",
            "type": "Event",
            "name": "TelemetryDioContinuous",
            "src": "middleware",
            "body": {"dio_connected": True, "di_bits": int(di_bits) & 0xFFFF, "do_bits": 0},
            "meta": {},
        }


def _sine(t_ms: int, period_ms: int, amp: float) -> float:
    import math

    return amp * math.sin(2 * math.pi * (t_ms % period_ms) / period_ms)


def _first_order(x: float, target: float, tau: float) -> float:
    alpha = max(0.01, min(0.35, tau))
    return x + alpha * (target - x)
