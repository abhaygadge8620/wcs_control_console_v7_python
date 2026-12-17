from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Dict, Optional

from wcs_hmi.config import AppConfig
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.units import (
    normalize_command_angle_deg,
    normalize_positive_accel_command_value,
    normalize_positive_velocity_command_value,
)

MOTION_SOURCE_NORMAL = "NORMAL"
MOTION_SOURCE_STEP = "STEP"
MOTION_SOURCE_JOG = "JOG"
MOTION_SOURCE_JOYSTICK = "JOYSTICK"
MOTION_SOURCE_TRACKING = "TRACKING"


@dataclass(frozen=True)
class CommandRequest:
    name: str
    axis: str  # PAN|TILT|BOTH (or "" to omit axis field)
    body: Dict[str, Any]


_MOTION_FIELDS = ("target_deg", "target_pos", "velocity", "accel", "decel")
_PER_AXIS_MOTION_COMMANDS = {
    "Move",
    "MoveToPositionDeg",
    "SetMotionParams",
    "SetAngleParams",
    "Jog",
    "JogFwd",
    "JogRev",
    "Halt",
}


class CommandBuilder:
    def __init__(self, cfg: AppConfig, structs: TelemetryStructs) -> None:
        self._cfg = cfg
        self._structs = structs
        self._ctr = 0

    def build(self, req: CommandRequest) -> Dict[str, Any]:
        self._ctr = (self._ctr + 1) & 0xFFFF
        cmd_def = self._structs.accepted_command_by_name(req.name)

        body = self._normalize_motion_payload(dict(req.body))
        if req.axis:
            body.setdefault("axis", req.axis)

        if self._has_per_axis_motion_body(body):
            self._validate_per_axis_motion_body(req.name, body)
        elif cmd_def:
            missing = [k for k in (cmd_def.get("body_required") or []) if k not in body]
            if missing:
                raise ValueError(f"missing body fields for {req.name}: {', '.join(missing)}")

        envelope: Dict[str, Any] = {
            "v": 1,
            "id": f"hmi-{int(time.time()*1000)}-{self._ctr}",
            "type": "Command",
            "name": req.name,
            "src": "wcs",
            "body": body,
            "meta": {},
        }

        for k in self._structs.envelope_required_fields():
            if k not in envelope:
                raise ValueError(f"missing envelope field '{k}' for command")
        return envelope

    def _has_per_axis_motion_body(self, body: Dict[str, Any]) -> bool:
        return isinstance(body.get("pan"), dict) or isinstance(body.get("tilt"), dict)

    def _validate_per_axis_motion_body(self, name: str, body: Dict[str, Any]) -> None:
        if name not in _PER_AXIS_MOTION_COMMANDS:
            raise ValueError(f"{name} does not support per-axis motion payloads")

        axis = str(body.get("axis") or "").strip().upper()
        if axis not in ("BOTH", "3"):
            raise ValueError("per-axis motion payloads require axis=BOTH or axis=3")

        shared_fields = [field for field in _MOTION_FIELDS if field in body]
        if shared_fields:
            raise ValueError("per-axis motion payloads cannot mix shared motion fields with pan/tilt fields")

        per_axis: Dict[str, Dict[str, Any]] = {}
        for axis_name in ("pan", "tilt"):
            axis_body = body.get(axis_name)
            if axis_body is None:
                continue
            if not isinstance(axis_body, dict):
                raise ValueError(f"body.{axis_name} must be an object")
            if not axis_body:
                raise ValueError(f"body.{axis_name} must not be empty")
            invalid = [key for key in axis_body if key not in _MOTION_FIELDS]
            if invalid:
                raise ValueError(f"body.{axis_name} contains unsupported fields: {', '.join(invalid)}")
            per_axis[axis_name] = axis_body

        if not per_axis:
            raise ValueError("per-axis motion payloads require body.pan or body.tilt")

    def _normalize_motion_fields(self, body: Dict[str, Any]) -> Dict[str, Any]:
        normalized = dict(body)
        if "target_deg" in normalized:
            normalized["target_deg"] = normalize_command_angle_deg(normalized["target_deg"])
        if "velocity" in normalized:
            normalized["velocity"] = normalize_positive_velocity_command_value(normalized["velocity"])
        for field in ("accel", "decel"):
            if field in normalized:
                normalized[field] = normalize_positive_accel_command_value(normalized[field])
        return normalized

    def _normalize_motion_payload(self, body: Dict[str, Any]) -> Dict[str, Any]:
        normalized = self._normalize_motion_fields(body)
        for axis_name in ("pan", "tilt"):
            axis_body = normalized.get(axis_name)
            if isinstance(axis_body, dict):
                normalized[axis_name] = self._normalize_motion_fields(axis_body)
        return normalized

    def _motion_body(
        self,
        *,
        target_deg: Optional[float] = None,
        target_pos: Optional[float] = None,
        velocity: Optional[float] = None,
        accel: Optional[float] = None,
        decel: Optional[float] = None,
        motion_source: Optional[str] = None,
    ) -> Dict[str, Any]:
        body: Dict[str, Any] = {}
        if target_deg is not None:
            body["target_deg"] = float(target_deg)
        if target_pos is not None:
            body["target_pos"] = float(target_pos)
        if velocity is not None:
            body["velocity"] = float(velocity)
        if accel is not None:
            body["accel"] = float(accel)
        if decel is not None:
            body["decel"] = float(decel)
        if motion_source is not None:
            body["motion_source"] = str(motion_source).strip().upper()
        return self._normalize_motion_fields(body)

    def cmd_enable(self, axis: str) -> CommandRequest:
        return CommandRequest(name="EnableDrive", axis=axis, body={})

    def cmd_disable(self, axis: str) -> CommandRequest:
        return CommandRequest(name="DisableDrive", axis=axis, body={})

    def cmd_halt(self, axis: str, *, motion_source: Optional[str] = None) -> CommandRequest:
        return CommandRequest(name="Halt", axis=axis, body=self._motion_body(motion_source=motion_source))

    def cmd_estop(self, axis: str) -> CommandRequest:
        return CommandRequest(name="EStop", axis=axis, body={})

    def cmd_reset(self, axis: str) -> CommandRequest:
        return CommandRequest(name="ResetDrive", axis=axis, body={})

    def cmd_home(
        self,
        axis: str,
        target_deg: float = 0.0,
        *,
        velocity: Optional[float] = None,
        accel: Optional[float] = None,
        decel: Optional[float] = None,
        motion_source: Optional[str] = None,
    ) -> CommandRequest:
        body = self._motion_body(
            target_deg=target_deg,
            velocity=velocity,
            accel=accel,
            decel=decel,
            motion_source=motion_source,
        )
        return CommandRequest(name="MoveToPositionDeg", axis=axis, body=body)

    def cmd_step(self, axis: str, direction: int, step_deg: float) -> CommandRequest:
        return CommandRequest(name="MoveToPositionDeg", axis=axis, body={"target_deg": float(step_deg) * (1.0 if direction >= 0 else -1.0)})

    def cmd_move_to_position_deg(
        self,
        axis: str,
        deg: float,
        velocity: Optional[float],
        accel: Optional[float],
        decel: Optional[float],
        *,
        motion_source: Optional[str] = None,
    ) -> CommandRequest:
        return CommandRequest(
            name="MoveToPositionDeg",
            axis=axis,
            body=self._motion_body(
                target_deg=deg,
                velocity=velocity,
                accel=accel,
                decel=decel,
                motion_source=motion_source,
            ),
        )

    def cmd_velocity(
        self,
        axis: str,
        velocity: float,
        accel: Optional[float],
        decel: Optional[float],
        *,
        motion_source: Optional[str] = None,
    ) -> CommandRequest:
        motion_body = self._motion_body(
            velocity=abs(float(velocity)),
            accel=accel,
            decel=decel,
            motion_source=motion_source,
        )
        if velocity >= 0:
            return CommandRequest(
                name="JogFwd",
                axis=axis,
                body=motion_body,
            )
        return CommandRequest(
            name="JogRev",
            axis=axis,
            body=motion_body,
        )

    def cmd_motion_per_axis(
        self,
        name: str,
        *,
        pan: Optional[Dict[str, Any]] = None,
        tilt: Optional[Dict[str, Any]] = None,
        motion_source: Optional[str] = None,
    ) -> CommandRequest:
        body: Dict[str, Any] = self._motion_body(motion_source=motion_source)
        if pan is not None:
            body["pan"] = self._normalize_motion_fields(dict(pan))
        if tilt is not None:
            body["tilt"] = self._normalize_motion_fields(dict(tilt))
        return CommandRequest(name=name, axis="BOTH", body=body)

    def cmd_write_do(self, channel: int, value: int) -> CommandRequest:
        return CommandRequest(name="WriteDO", axis="BOTH", body={"channel": int(channel), "value": 1 if int(value) != 0 else 0})

    def cmd_write_do_all(self, mask: int, bits: int) -> CommandRequest:
        return CommandRequest(name="WriteDOAll", axis="BOTH", body={"mask": int(mask) & 0xFFFF, "bits": int(bits) & 0xFFFF})

    def cmd_pan_lock(self) -> CommandRequest:
        return CommandRequest(name="PanLock", axis="", body={})

    def cmd_pan_unlock(self) -> CommandRequest:
        return CommandRequest(name="PanUnlock", axis="", body={})

    def cmd_tilt_lock(self) -> CommandRequest:
        return CommandRequest(name="TiltLock", axis="", body={})

    def cmd_tilt_unlock(self) -> CommandRequest:
        return CommandRequest(name="TiltUnlock", axis="", body={})


def best_effort_command_name(structs: TelemetryStructs, preferred: str, fallback: str) -> str:
    return preferred if structs.accepted_command_by_name(preferred) else fallback
