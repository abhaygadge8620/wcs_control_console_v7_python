import unittest

from wcs_hmi.controller.safety_gate import SafetyGate
from wcs_hmi.model.drive_state import DriveState


class _Cfg:
    class safety:
        critical_fault_fields = []


class SafetyGateLockedTests(unittest.TestCase):
    def test_motion_is_blocked_when_locked(self) -> None:
        gate = SafetyGate(_Cfg(), None)  # type: ignore[arg-type]
        axis = DriveState(axis_name="PAN", enabled=True, locked=True)
        axis.lock_state_text = "LOCKED"
        axis.comms.stale = False

        result = gate.gate(axis, "MOVE")

        self.assertFalse(result.allowed)
        self.assertEqual(result.reason, "DRIVE LOCKED")
        self.assertEqual(result.severity, "CRIT")

    def test_axis_summary_reports_locked(self) -> None:
        gate = SafetyGate(_Cfg(), None)  # type: ignore[arg-type]
        axis = DriveState(axis_name="PAN", enabled=True, locked=True)
        axis.lock_state_text = "LOCKED"
        axis.comms.stale = False

        summary, severity = gate.axis_summary(axis)

        self.assertEqual(summary, "LOCKED")
        self.assertEqual(severity, "CRIT")

    def test_motion_is_blocked_when_lock_unknown(self) -> None:
        gate = SafetyGate(_Cfg(), None)  # type: ignore[arg-type]
        axis = DriveState(axis_name="PAN", enabled=True, locked=None, lock_state_text="UNKNOWN")
        axis.comms.stale = False

        result = gate.gate(axis, "MOVE")

        self.assertFalse(result.allowed)
        self.assertEqual(result.reason, "DRIVE LOCK UNKNOWN")

    def test_motion_is_blocked_when_lock_intermediate(self) -> None:
        gate = SafetyGate(_Cfg(), None)  # type: ignore[arg-type]
        axis = DriveState(axis_name="PAN", enabled=True, locked=None, lock_state_text="INTERMEDIATE")
        axis.comms.stale = False

        result = gate.gate(axis, "MOVE")

        self.assertFalse(result.allowed)
        self.assertEqual(result.reason, "DRIVE LOCK INTERMEDIATE")


if __name__ == "__main__":
    unittest.main()
