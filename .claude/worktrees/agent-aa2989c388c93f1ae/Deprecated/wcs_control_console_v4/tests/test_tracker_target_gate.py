import time
import unittest
from types import SimpleNamespace

from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.ui.main_window import MainWindow


class TrackerTargetGateTests(unittest.TestCase):
    def _dummy(self):
        dummy = type("DummyMainWindow", (), {})()
        dummy._tracker_last_sent_target_deg = {"PAN": None, "TILT": None}
        dummy._tracker_target_arrival_tol_deg = 1.0
        dummy._tracker_disable_arrival_tolerance = False
        dummy._tracker_target_deadband_deg = 0.15
        dummy._tracker_max_command_delta_deg = 0.03
        dummy._tracker_min_command_interval_ms = 60
        dummy._tracker_feedback_max_age_ms = 150
        dummy._tracker_require_feedback_after_command = True
        dummy._motion_feedback_fresh = lambda axis_state: MainWindow._motion_feedback_fresh(dummy, axis_state)
        dummy._feedback_age_ms = lambda axis_state: MainWindow._feedback_age_ms(dummy, axis_state)
        dummy._command_interval_ms = lambda axis_state: MainWindow._command_interval_ms(dummy, axis_state)
        dummy.cfg = type("Cfg", (), {"transport": type("Transport", (), {"staleness_ms": 1000})()})()
        return dummy

    def test_blocks_when_feedback_is_stale(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=10.0)
        axis.comms.stale = True

        ready = MainWindow._tracker_target_ready(dummy, "PAN", axis)

        self.assertFalse(ready)

    def test_allows_first_tracker_target_when_feedback_is_fresh(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=10.0)
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = int(time.time() * 1000)

        ready = MainWindow._tracker_target_ready(dummy, "PAN", axis)

        self.assertTrue(ready)

    def test_blocks_only_while_recent_command_has_no_new_feedback(self) -> None:
        dummy = self._dummy()
        now_ms = int(time.time() * 1000)
        axis = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=12.0)
        axis.commanded_set_ms = now_ms - 20
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = now_ms - 21

        ready = MainWindow._tracker_target_ready(dummy, "PAN", axis)

        self.assertFalse(ready)

    def test_allows_after_feedback_arrives_after_last_command(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=12.0)
        axis.commanded_set_ms = 5000
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = 5001

        ready = MainWindow._tracker_target_ready(dummy, "PAN", axis)

        self.assertTrue(ready)

    def test_allows_after_min_interval_even_if_rx_timestamp_did_not_advance(self) -> None:
        dummy = self._dummy()
        now_ms = int(time.time() * 1000)
        axis = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=12.0)
        axis.commanded_set_ms = now_ms - 80
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = now_ms - 81

        ready = MainWindow._tracker_target_ready(dummy, "PAN", axis)

        self.assertTrue(ready)

    def test_blocks_when_feedback_age_exceeds_tracker_limit(self) -> None:
        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=12.0)
        axis.commanded_set_ms = int(time.time() * 1000) - 10
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = int(time.time() * 1000) - 200

        ready = MainWindow._tracker_target_ready(dummy, "PAN", axis)

        self.assertFalse(ready)

    def test_prepare_tracker_target_suppresses_immediate_retarget_within_min_interval(self) -> None:
        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return SimpleNamespace(allowed=True, reason="")

        dummy = self._dummy()
        now_ms = int(time.time() * 1000)
        axis = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=10.0)
        axis.commanded_set_ms = now_ms - 20
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = now_ms - 5
        dummy.model = type("Model", (), {"pan": axis, "tilt": DriveState(axis_name="TILT")})()
        dummy.safety_gate = _DummySafetyGate()
        dummy._axis_motion_config_error = lambda axis_name: ""
        dummy._drive_cfg = lambda axis_name: SimpleNamespace(min_deg=-180.0, max_deg=180.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._tracker = SimpleNamespace(allowed_speed_pct=lambda: 100.0, allowed_accel_pct=lambda: 100.0)
        dummy.command_builder = SimpleNamespace(
            cmd_home=lambda axis_name, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None: SimpleNamespace(
                name="MoveToPositionDeg",
                axis=axis_name,
                body={"target_deg": target_deg, "velocity": velocity, "accel": accel, "decel": decel, "motion_source": motion_source},
            ),
        )
        dummy._ui_deg_s_to_lcs_deg_s = lambda axis_name, value: float(value)
        dummy._ui_deg_to_lcs_deg = lambda axis_name, value: float(value)
        dummy._tracker_target_ready = lambda axis_name, axis_state: MainWindow._tracker_target_ready(dummy, axis_name, axis_state)
        dummy._set_safety_status = lambda *args, **kwargs: None

        plan = MainWindow._prepare_tracker_target(dummy, "PAN", 10.25)

        self.assertIsNotNone(plan)
        self.assertFalse(plan["should_send"])
        self.assertEqual(plan["suppress_reason"], "MIN_INTERVAL")

    def test_reset_clears_both_axes(self) -> None:
        dummy = self._dummy()
        dummy._tracker_last_sent_target_deg = {"PAN": 1.0, "TILT": -2.0}

        MainWindow._reset_tracker_target_gate(dummy)

        self.assertEqual(dummy._tracker_last_sent_target_deg, {"PAN": None, "TILT": None})

    def test_prepare_tracker_target_skips_small_correction_inside_deadband(self) -> None:
        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return SimpleNamespace(allowed=True, reason="")

        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=10.02, commanded_deg=10.0)
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = int(time.time() * 1000)
        dummy.model = type("Model", (), {"pan": axis, "tilt": DriveState(axis_name="TILT")})()
        dummy.safety_gate = _DummySafetyGate()
        dummy._axis_motion_config_error = lambda axis_name: ""
        dummy._drive_cfg = lambda axis_name: SimpleNamespace(min_deg=-180.0, max_deg=180.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._tracker = SimpleNamespace(allowed_speed_pct=lambda: 100.0, allowed_accel_pct=lambda: 100.0)
        dummy.command_builder = SimpleNamespace(
            cmd_home=lambda axis_name, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None: SimpleNamespace(
                name="MoveToPositionDeg",
                axis=axis_name,
                body={"target_deg": target_deg, "velocity": velocity, "accel": accel, "decel": decel, "motion_source": motion_source},
            ),
        )
        dummy._ui_deg_s_to_lcs_deg_s = lambda axis_name, value: float(value)
        dummy._ui_deg_to_lcs_deg = lambda axis_name, value: float(value)
        dummy._tracker_target_ready = lambda axis_name, axis_state: MainWindow._tracker_target_ready(dummy, axis_name, axis_state)
        dummy._set_safety_status = lambda *args, **kwargs: None

        plan = MainWindow._prepare_tracker_target(dummy, "PAN", 10.05)

        self.assertIsNotNone(plan)
        self.assertFalse(plan["should_send"])
        self.assertEqual(plan["suppress_reason"], "DEADBAND")

    def test_prepare_tracker_target_skips_small_command_delta(self) -> None:
        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return SimpleNamespace(allowed=True, reason="")

        dummy = self._dummy()
        axis = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=10.01)
        axis.comms.stale = False
        axis.comms.last_rx_time_ms = int(time.time() * 1000)
        dummy.model = type("Model", (), {"pan": axis, "tilt": DriveState(axis_name="TILT")})()
        dummy.safety_gate = _DummySafetyGate()
        dummy._axis_motion_config_error = lambda axis_name: ""
        dummy._drive_cfg = lambda axis_name: SimpleNamespace(min_deg=-180.0, max_deg=180.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._tracker = SimpleNamespace(allowed_speed_pct=lambda: 100.0, allowed_accel_pct=lambda: 100.0)
        dummy.command_builder = SimpleNamespace(
            cmd_home=lambda axis_name, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None: SimpleNamespace(
                name="MoveToPositionDeg",
                axis=axis_name,
                body={"target_deg": target_deg, "velocity": velocity, "accel": accel, "decel": decel, "motion_source": motion_source},
            ),
        )
        dummy._ui_deg_s_to_lcs_deg_s = lambda axis_name, value: float(value)
        dummy._ui_deg_to_lcs_deg = lambda axis_name, value: float(value)
        dummy._tracker_target_ready = lambda axis_name, axis_state: MainWindow._tracker_target_ready(dummy, axis_name, axis_state)
        dummy._set_safety_status = lambda *args, **kwargs: None

        plan = MainWindow._prepare_tracker_target(dummy, "PAN", 10.025)

        self.assertIsNotNone(plan)
        self.assertFalse(plan["should_send"])
        self.assertEqual(plan["suppress_reason"], "COMMAND_DELTA")

    def test_send_tracker_targets_uses_single_axis_payload_when_peer_axis_is_suppressed(self) -> None:
        dummy = self._dummy()
        calls: list[tuple[str, dict]] = []
        dummy._prepare_tracker_target = lambda axis_name, target: (
            {"axis": "PAN", "axis_state": object(), "target_ui_deg": 10.5, "body": {"target_deg": 10.5}, "should_send": True, "suppress_reason": "", "feedback_age_ms": 5, "command_interval_ms": 80}
            if axis_name == "PAN"
            else {"axis": "TILT", "axis_state": object(), "target_ui_deg": 5.0, "body": {"target_deg": 5.0}, "should_send": False, "suppress_reason": "WAIT_FEEDBACK", "feedback_age_ms": 300, "command_interval_ms": 10}
        )
        dummy._send_tracker_targets_combined = lambda pan_plan, tilt_plan: calls.append(("combined", pan_plan)) or True
        dummy._send_tracker_target_single = lambda plan: calls.append(("single", plan)) or True
        dummy._tracker_gate_debug_snapshot = lambda pan_plan, tilt_plan: MainWindow._tracker_gate_debug_snapshot(dummy, pan_plan, tilt_plan)

        sent = MainWindow._send_tracker_targets(dummy, 10.5, 5.0)

        self.assertTrue(sent)
        self.assertEqual([kind for kind, _plan in calls], ["single"])
        self.assertEqual(calls[0][1]["axis"], "PAN")

    def test_manual_override_resets_tracker_state_without_background_integration(self) -> None:
        resets: list[str] = []
        dummy = self._dummy()
        dummy._tracker = SimpleNamespace(enabled=True, reset_motion_state=lambda reason: resets.append(reason))
        dummy._reset_tracker_motion_source = lambda: resets.append("motion")
        dummy._reset_tracker_target_gate = lambda: resets.append("gate")
        dummy._status_tracker_mode = "TRACKING"

        MainWindow._pause_tracker_for_manual_override(dummy, "PAN JOYSTICK OVERRIDE")

        self.assertEqual(resets, ["PAN JOYSTICK OVERRIDE", "motion", "gate"])
        self.assertEqual(dummy._status_tracker_mode, "WAITING")


if __name__ == "__main__":
    unittest.main()
