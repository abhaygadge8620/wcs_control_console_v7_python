import unittest

from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.ui.main_window import MainWindow


class _DriveCfg:
    def __init__(self, min_deg: float, max_deg: float) -> None:
        self.min_deg = min_deg
        self.max_deg = max_deg


class ManualJogLimitTests(unittest.TestCase):
    def _dummy(self, *, min_deg: float = -90.0, max_deg: float = 90.0):
        dummy = type("DummyMainWindow", (), {})()
        dummy._jog_limit_margin_deg = 0.2
        dummy._drive_cfg = lambda axis: _DriveCfg(min_deg, max_deg)
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._motion_feedback_fresh = lambda axis_state: not bool(axis_state.comms.stale)
        return dummy

    def test_blocks_outward_positive_jog_at_upper_soft_limit(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=89.85)
        axis.comms.stale = False

        reason = MainWindow._manual_jog_block_reason(dummy, "PAN", axis, +1)

        self.assertEqual(reason, "PAN JOG BLOCKED: MAX LIMIT")

    def test_blocks_outward_negative_jog_at_lower_soft_limit(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=-89.85)
        axis.comms.stale = False

        reason = MainWindow._manual_jog_block_reason(dummy, "PAN", axis, -1)

        self.assertEqual(reason, "PAN JOG BLOCKED: MIN LIMIT")

    def test_allows_recovery_jog_when_already_above_max_limit(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=91.0)
        axis.comms.stale = False

        reason = MainWindow._manual_jog_block_reason(dummy, "PAN", axis, -1)

        self.assertEqual(reason, "")

    def test_blocks_outward_jog_when_limit_switch_active(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=0.0, limit_max_active=True)
        axis.comms.stale = False

        reason = MainWindow._manual_jog_block_reason(dummy, "PAN", axis, +1)

        self.assertEqual(reason, "PAN LIMIT ACTIVE")

    def test_blocks_when_feedback_is_stale(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=0.0)
        axis.comms.stale = True

        reason = MainWindow._manual_jog_block_reason(dummy, "PAN", axis, +1)

        self.assertEqual(reason, "PAN JOG BLOCKED: TELEMETRY STALE")


if __name__ == "__main__":
    unittest.main()
