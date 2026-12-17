from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

from wcs_hmi.config import AppConfig
from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.telemetry.structs import TelemetryStructs


@dataclass(frozen=True)
class GateResult:
    allowed: bool
    reason: str = ""
    severity: str = "INFO"  # INFO|WARN|CRIT


class SafetyGate:
    def __init__(self, cfg: AppConfig, structs: TelemetryStructs) -> None:
        self._cfg = cfg
        self._structs = structs

    def gate(self, axis: DriveState, command_kind: str) -> GateResult:
        if axis.estop_active and command_kind != "RESET":
            return GateResult(False, "ESTOP ACTIVE", "CRIT")

        if axis.comms.stale and command_kind not in ("RESET", "ESTOP"):
            return GateResult(False, "COMMS LOST", "CRIT")

        if axis.is_critical_fault_active(self._cfg.safety.critical_fault_fields) and command_kind not in ("RESET", "ESTOP"):
            return GateResult(False, "CRITICAL FAULT", "CRIT")

        if not axis.enabled and command_kind in ("MOVE", "STEP", "HOME", "JOG"):
            return GateResult(False, "DRIVE DISABLED", "WARN")

        if command_kind in ("MOVE", "STEP", "HOME", "JOG"):
            if axis.lock_state_text == "LOCKED":
                return GateResult(False, "DRIVE LOCKED", "CRIT")
            if axis.lock_state_text == "INTERMEDIATE":
                return GateResult(False, "DRIVE LOCK INTERMEDIATE", "CRIT")
            if not axis.lock_known():
                return GateResult(False, "DRIVE LOCK UNKNOWN", "CRIT")

        return GateResult(True)

    def axis_summary(self, axis: DriveState) -> Tuple[str, str]:
        if axis.estop_active:
            return "ESTOP", "CRIT"
        if axis.comms.stale:
            return "COMMS LOST", "CRIT"
        if axis.is_critical_fault_active(self._cfg.safety.critical_fault_fields):
            return "CRITICAL FAULT", "CRIT"
        if not axis.enabled:
            return "DISABLED", "WARN"
        if axis.lock_state_text == "LOCKED":
            return "LOCKED", "CRIT"
        if axis.lock_state_text == "INTERMEDIATE":
            return "LOCK INTERMEDIATE", "CRIT"
        if not axis.lock_known():
            return "LOCK UNKNOWN", "CRIT"
        return "READY", "INFO"

