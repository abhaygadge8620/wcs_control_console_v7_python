import unittest
from types import SimpleNamespace
from unittest.mock import patch

from wcs_hmi.controller.joystick_position import expo_square, shape_after_deadband
from wcs_hmi.controller.safety_gate import GateResult
from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.ui.drive_panel import UiCommand
from wcs_hmi.ui.main_window import MainWindow


class JoystickPositionControlTests(unittest.TestCase):
    def test_expo_square(self) -> None:
        self.assertAlmostEqual(expo_square(0.0), 0.0, places=6)
        self.assertAlmostEqual(expo_square(0.5), 0.25, places=6)
        self.assertAlmostEqual(expo_square(-0.5), -0.25, places=6)
        self.assertAlmostEqual(expo_square(1.0), 1.0, places=6)
        self.assertAlmostEqual(expo_square(-1.0), -1.0, places=6)

    def test_shape_after_deadband(self) -> None:
        self.assertAlmostEqual(shape_after_deadband(0.0, 0.01), 0.0, places=6)
        self.assertAlmostEqual(shape_after_deadband(0.01, 0.01), 0.0, places=6)
        self.assertAlmostEqual(shape_after_deadband(0.5, 0.0), 0.5, places=6)
        self.assertAlmostEqual(shape_after_deadband(-0.5, 0.0), -0.5, places=6)
        self.assertAlmostEqual(shape_after_deadband(0.505, 0.01), 0.5, places=6)

    def test_release_edge_repeats_last_motion_with_normal_source_and_updates_local_hold(self) -> None:
        sent_payloads: list[dict] = []
        statuses: list[tuple[str, bool | None, str | None]] = []
        axis_state = DriveState(axis_name="PAN", actual_deg=12.5)
        axis_state.comms.stale = False

        dummy = type("DummyMainWindow", (), {})()
        dummy.model = type("Model", (), {"pan": axis_state, "tilt": DriveState(axis_name="TILT")})()
        dummy._tracker = SimpleNamespace(enabled=False)
        dummy.safety_gate = SimpleNamespace(gate=lambda axis, command_kind: GateResult(True))
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._maybe_resync_js_target_from_telemetry = lambda axis, state: None
        dummy._drive_cfg = lambda axis: SimpleNamespace(min_deg=-90.0, max_deg=90.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._joystick_position_limits = lambda axis: (-90.0, 90.0)
        dummy._js_last_nonzero = {"PAN": True, "TILT": False}
        dummy._js_motion_active = {"PAN": True, "TILT": False}
        dummy._js_last_motion_body = {"PAN": {"target_deg": 20.0}, "TILT": None}
        dummy._js_target_deg = {"PAN": 20.0, "TILT": None}
        dummy._js_last_sent_target_deg = {"PAN": 20.0, "TILT": None}
        dummy._js_last_update_s = {"PAN": None, "TILT": None}
        dummy._js_pending_pos_plans = {"PAN": {"axis": "PAN"}}
        dummy._js_pending_pos_deadline_ms = 123
        dummy._jog_dir = {"PAN": 1, "TILT": 0}
        dummy._set_joystick_preview_target = lambda axis, target: None
        dummy._set_command_status = lambda text, good=None, tooltip=None: statuses.append((text, good, tooltip))
        dummy._send_command_guarded = lambda payload, blocked_reason="": sent_payloads.append(payload) or True
        dummy._repeat_motion_body_with_normal_source = (
            lambda axis_bodies, *, kind, reason: sent_payloads.append(
                {"axis_bodies": axis_bodies, "kind": kind, "reason": reason}
            )
            or True
        )
        dummy._motion_blocked_by_lock = lambda *args, **kwargs: None
        dummy._set_safety_status = lambda *args, **kwargs: None
        dummy._reset_joystick_motion_source = lambda axis: MainWindow._reset_joystick_motion_source(dummy, axis)

        MainWindow._on_joystick_axis_position(dummy, "PAN", 0.0)

        self.assertEqual(
            sent_payloads,
            [{"axis_bodies": {"PAN": {"target_deg": 20.0}}, "kind": "POS_HOLD", "reason": "joystick end"}],
        )
        self.assertEqual(dummy._jog_dir["PAN"], 0)
        self.assertEqual(dummy._js_target_deg["PAN"], 20.0)
        self.assertEqual(dummy._js_last_sent_target_deg["PAN"], 20.0)
        self.assertFalse(dummy._js_motion_active["PAN"])
        self.assertNotIn("PAN", dummy._js_pending_pos_plans)
        self.assertEqual(statuses[-1][0], "POS HOLD")
        self.assertTrue(statuses[-1][1])
        self.assertIn("joystick released", statuses[-1][2])

    def test_tracker_slew_enabled_ignores_joystick_position_input(self) -> None:
        sent_payloads: list[dict] = []
        axis_state = DriveState(axis_name="PAN", actual_deg=12.5)
        axis_state.comms.stale = False

        dummy = type("DummyMainWindow", (), {})()
        dummy.model = type("Model", (), {"pan": axis_state, "tilt": DriveState(axis_name="TILT")})()
        dummy._tracker = SimpleNamespace(enabled=True)
        dummy.safety_gate = SimpleNamespace(gate=lambda axis, command_kind: GateResult(True))
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._maybe_resync_js_target_from_telemetry = lambda axis, state: None
        dummy._js_pending_pos_plans = {"PAN": {"axis": "PAN"}}
        dummy._jog_dir = {"PAN": 1, "TILT": 0}
        dummy._pause_tracker_for_manual_override = lambda reason: (dummy._jog_dir.__setitem__("PAN", 0), dummy._js_pending_pos_plans.pop("PAN", None))
        dummy._js_target_deg = {"PAN": None, "TILT": None}
        dummy._js_last_update_s = {"PAN": None, "TILT": None}
        dummy._js_last_nonzero = {"PAN": False, "TILT": False}

        MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)

        self.assertEqual(sent_payloads, [])
        self.assertEqual(dummy._jog_dir["PAN"], 0)
        self.assertNotIn("PAN", dummy._js_pending_pos_plans)

    def test_telemetry_resync_snaps_joystick_target_to_actual_position(self) -> None:
        axis_state = DriveState(axis_name="PAN", actual_deg=12.5)
        axis_state.comms.stale = False
        preview_targets: list[tuple[str, float | None]] = []

        dummy = type("DummyMainWindow", (), {})()
        dummy._js_need_resync_from_tel = {"PAN": True, "TILT": True}
        dummy._js_target_deg = {"PAN": None, "TILT": None}
        dummy._js_last_sent_target_deg = {"PAN": None, "TILT": None}
        dummy._joystick_position_limits = lambda axis: (-90.0, 90.0)
        dummy._set_joystick_preview_target = lambda axis, target: preview_targets.append((axis, target))

        MainWindow._maybe_resync_js_target_from_telemetry(dummy, "PAN", axis_state)

        self.assertEqual(dummy._js_target_deg["PAN"], 12.5)
        self.assertEqual(dummy._js_last_sent_target_deg["PAN"], 12.5)
        self.assertEqual(dummy._js_need_resync_from_tel["PAN"], False)
        self.assertEqual(preview_targets[-1], ("PAN", 12.5))
    def test_home_command_resets_joystick_target_cache(self) -> None:
        axis_state = DriveState(axis_name="PAN", actual_deg=18.0, commanded_deg=24.0)
        axis_state.comms.stale = False
        preview_targets: list[tuple[str, float | None]] = []

        class Builder:
            def build(self, req):
                return {"name": req.name, "body": dict(req.body), "meta": {"axis": req.axis}}

        dummy = type("DummyMainWindow", (), {})()
        dummy.model = type("Model", (), {"pan": axis_state, "tilt": DriveState(axis_name="TILT")})()
        dummy.safety_gate = SimpleNamespace(gate=lambda axis, command_kind: GateResult(True))
        dummy.command_builder = Builder()
        dummy._lcs_connected = lambda: True
        dummy._set_system_status = lambda *args, **kwargs: None
        dummy._set_safety_status = lambda *args, **kwargs: None
        dummy._set_command_status = lambda *args, **kwargs: None
        dummy._motion_blocked_by_lock = lambda *args, **kwargs: None
        dummy._reset_tracker_for_manual_command = lambda *args, **kwargs: None
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._ui_to_request = lambda cmd, state: SimpleNamespace(name="MoveToPositionDeg", axis=cmd.axis, body={"target_deg": 0.0})
        dummy._tag_tx = lambda payload, kind, axis: payload.setdefault("meta", {}).update({"pri_kind": kind, "axis": axis})
        dummy._send_command_guarded = lambda payload, blocked_reason="": True
        dummy._optimistic_update = lambda *args, **kwargs: None
        dummy._set_joystick_preview_target = lambda axis, target: preview_targets.append((axis, target))
        dummy._sync_joystick_target_to_known_position = (
            lambda axis, target: MainWindow._sync_joystick_target_to_known_position(dummy, axis, target)
        )
        dummy._js_target_deg = {"PAN": 24.0, "TILT": None}
        dummy._js_last_sent_target_deg = {"PAN": 24.0, "TILT": None}
        dummy._js_last_update_s = {"PAN": 7.5, "TILT": None}
        dummy._js_last_nonzero = {"PAN": True, "TILT": False}
        dummy._js_motion_active = {"PAN": True, "TILT": False}
        dummy._js_last_motion_body = {"PAN": {"target_deg": 24.0}, "TILT": None}
        dummy._js_need_resync_from_tel = {"PAN": False, "TILT": True}
        dummy._js_pending_pos_plans = {"PAN": {"axis": "PAN"}}
        dummy._js_pending_pos_deadline_ms = 100
        dummy._jog_dir = {"PAN": 1, "TILT": 0}

        MainWindow._on_ui_command(dummy, UiCommand(kind="HOME", axis="PAN"))

        self.assertEqual(axis_state.commanded_deg, 0.0)
        self.assertEqual(dummy._js_target_deg["PAN"], 0.0)
        self.assertEqual(dummy._js_last_sent_target_deg["PAN"], 0.0)
        self.assertEqual(dummy._js_last_update_s["PAN"], None)
        self.assertFalse(dummy._js_last_nonzero["PAN"])
        self.assertFalse(dummy._js_motion_active["PAN"])
        self.assertIsNone(dummy._js_last_motion_body["PAN"])
        self.assertFalse(dummy._js_need_resync_from_tel["PAN"])
        self.assertNotIn("PAN", dummy._js_pending_pos_plans)
        self.assertEqual(dummy._js_pending_pos_deadline_ms, 0)
        self.assertEqual(dummy._jog_dir["PAN"], 0)
        self.assertEqual(preview_targets[-1], ("PAN", 0.0))

    def test_step_command_updates_joystick_target_cache(self) -> None:
        axis_state = DriveState(axis_name="PAN", actual_deg=10.0, commanded_deg=10.0)
        axis_state.comms.stale = False
        preview_targets: list[tuple[str, float | None]] = []

        class Builder:
            def cmd_move_to_position_deg(self, axis, deg, velocity, accel, decel, *, motion_source=None):
                return SimpleNamespace(
                    name="MoveToPositionDeg",
                    axis=axis,
                    body={
                        "target_deg": float(deg),
                        "velocity": velocity,
                        "accel": accel,
                        "decel": decel,
                        "motion_source": motion_source,
                    },
                )

            def build(self, req):
                return {"name": req.name, "body": dict(req.body), "meta": {"axis": req.axis}}

        dummy = type("DummyMainWindow", (), {})()
        dummy.model = type("Model", (), {"pan": axis_state, "tilt": DriveState(axis_name="TILT")})()
        dummy.safety_gate = SimpleNamespace(gate=lambda axis, command_kind: GateResult(True))
        dummy.command_builder = Builder()
        dummy._set_safety_status = lambda *args, **kwargs: None
        dummy._set_command_status = lambda *args, **kwargs: None
        dummy._motion_blocked_by_lock = lambda *args, **kwargs: None
        dummy._reset_tracker_for_manual_command = lambda *args, **kwargs: None
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._drive_cfg = lambda axis: SimpleNamespace(min_deg=-90.0, max_deg=90.0, step_deg=2.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._ui_deg_to_lcs_deg = lambda axis, deg: deg
        dummy._tag_tx = lambda payload, kind, axis: payload.setdefault("meta", {}).update({"pri_kind": kind, "axis": axis})
        dummy._send_command_guarded = lambda payload, blocked_reason="": True
        dummy._refresh = lambda: None
        dummy._set_joystick_preview_target = lambda axis, target: preview_targets.append((axis, target))
        dummy._sync_joystick_target_to_known_position = (
            lambda axis, target: MainWindow._sync_joystick_target_to_known_position(dummy, axis, target)
        )
        dummy._js_target_deg = {"PAN": 3.0, "TILT": None}
        dummy._js_last_sent_target_deg = {"PAN": 3.0, "TILT": None}
        dummy._js_last_update_s = {"PAN": 9.0, "TILT": None}
        dummy._js_last_nonzero = {"PAN": True, "TILT": False}
        dummy._js_motion_active = {"PAN": False, "TILT": False}
        dummy._js_last_motion_body = {"PAN": None, "TILT": None}
        dummy._js_need_resync_from_tel = {"PAN": False, "TILT": True}
        dummy._js_pending_pos_plans = {"PAN": {"axis": "PAN"}}
        dummy._js_pending_pos_deadline_ms = 100
        dummy._jog_dir = {"PAN": 0, "TILT": 0}

        MainWindow._on_ui_command(dummy, UiCommand(kind="STEP_PLUS", axis="PAN"))

        self.assertEqual(axis_state.commanded_deg, 12.0)
        self.assertEqual(dummy._js_target_deg["PAN"], 12.0)
        self.assertEqual(dummy._js_last_sent_target_deg["PAN"], 12.0)
        self.assertNotIn("PAN", dummy._js_pending_pos_plans)
        self.assertEqual(dummy._js_pending_pos_deadline_ms, 0)
        self.assertEqual(preview_targets[-1], ("PAN", 12.0))

    def test_position_joystick_batches_pan_and_tilt_into_combined_command(self) -> None:
        dummy, sent_payloads = self._position_dummy()

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=1.0), patch(
            "wcs_hmi.ui.main_window.time.time", return_value=1000.0
        ):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        self.assertEqual(sent_payloads, [])

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=1.0), patch(
            "wcs_hmi.ui.main_window.time.time", return_value=1000.0
        ):
            MainWindow._on_joystick_axis_position(dummy, "TILT", -0.5)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=1.2), patch(
            "wcs_hmi.ui.main_window.time.time", return_value=1000.2
        ):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=1.2), patch(
            "wcs_hmi.ui.main_window.time.time", return_value=1000.2
        ):
            MainWindow._on_joystick_axis_position(dummy, "TILT", -0.5)

        self.assertEqual(len(sent_payloads), 1)
        payload = sent_payloads[0]
        self.assertEqual(payload["name"], "MoveToPositionDeg")
        self.assertEqual(payload["meta"]["axis"], "BOTH")
        self.assertEqual(payload["meta"]["pri_kind"], "POS_JOG")
        self.assertIn("pan", payload["body"])
        self.assertIn("tilt", payload["body"])
        self.assertAlmostEqual(payload["body"]["pan"]["target_deg"], 0.5)
        self.assertAlmostEqual(payload["body"]["tilt"]["target_deg"], -0.5)
        self.assertEqual(dummy._js_pending_pos_plans, {})

    def test_position_joystick_flushes_single_axis_when_no_peer_axis_arrives(self) -> None:
        dummy, sent_payloads = self._position_dummy()

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=1.0):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=1.2):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        self.assertEqual(sent_payloads, [])

        MainWindow._flush_pending_joystick_position(dummy, force=True)

        self.assertEqual(len(sent_payloads), 1)
        payload = sent_payloads[0]
        self.assertEqual(payload["name"], "MoveToPositionDeg")
        self.assertEqual(payload["meta"]["axis"], "PAN")
        self.assertEqual(payload["meta"]["pri_kind"], "POS_JOG")
        self.assertAlmostEqual(payload["body"]["target_deg"], 0.5)
        self.assertEqual(dummy._js_pending_pos_plans, {})

    def test_position_joystick_moves_relative_to_last_hold(self) -> None:
        dummy, sent_payloads = self._position_dummy()
        dummy._js_target_deg["PAN"] = 30.0
        dummy._js_last_sent_target_deg["PAN"] = 30.0

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=2.0):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=2.2):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)

        MainWindow._flush_pending_joystick_position(dummy, force=True)

        self.assertEqual(len(sent_payloads), 1)
        self.assertAlmostEqual(sent_payloads[0]["body"]["target_deg"], 30.5)

    def test_position_joystick_skips_zero_rate_motion_commands(self) -> None:
        dummy, sent_payloads = self._position_dummy()
        dummy._js_motion_min_mm_s = 100.0

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=3.0):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=3.2):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)

        MainWindow._flush_pending_joystick_position(dummy, force=True)

        self.assertEqual(sent_payloads, [])
        self.assertEqual(dummy._js_pending_pos_plans, {})

    def test_position_joystick_skips_small_motion_near_deadband(self) -> None:
        dummy, sent_payloads = self._position_dummy()

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=4.0), patch(
            "wcs_hmi.ui.main_window.time.time", return_value=1004.0
        ):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.05)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=4.2), patch(
            "wcs_hmi.ui.main_window.time.time", return_value=1004.2
        ):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.05)

        MainWindow._flush_pending_joystick_position(dummy, force=True)

        self.assertEqual(sent_payloads, [])
        self.assertEqual(dummy._js_pending_pos_plans, {})

    def test_position_joystick_uses_joystick_specific_motion_limits(self) -> None:
        dummy, sent_payloads = self._position_dummy()
        dummy._joystick_cfg = lambda axis: SimpleNamespace(
            deadband=0.0,
            velocity=4.0 if axis == "PAN" else 3.0,
            accel=2.0,
            decel=1.5,
        )

        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=5.0):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)
        with patch("wcs_hmi.ui.main_window.time.monotonic", return_value=5.2):
            MainWindow._on_joystick_axis_position(dummy, "PAN", 0.5)

        MainWindow._flush_pending_joystick_position(dummy, force=True)

        self.assertEqual(len(sent_payloads), 1)
        payload = sent_payloads[0]
        self.assertAlmostEqual(payload["body"]["target_deg"], 0.2)
        self.assertAlmostEqual(payload["body"]["accel"], 2.0, places=4)
        self.assertAlmostEqual(payload["body"]["decel"], 1.5, places=4)

    def _position_dummy(self):
        sent_payloads: list[dict] = []
        pan_state = DriveState(axis_name="PAN", actual_deg=0.0)
        tilt_state = DriveState(axis_name="TILT", actual_deg=0.0)
        pan_state.comms.stale = False
        tilt_state.comms.stale = False

        class Builder:
            def cmd_move_to_position_deg(self, axis, deg, velocity, accel, decel, *, motion_source=None):
                return SimpleNamespace(
                    name="MoveToPositionDeg",
                    axis=axis,
                    body={
                        "target_deg": float(deg),
                        "velocity": velocity,
                        "accel": accel,
                        "decel": decel,
                        "motion_source": motion_source,
                    },
                )

            def cmd_motion_per_axis(self, name, *, pan=None, tilt=None, motion_source=None):
                return SimpleNamespace(
                    name=name,
                    axis="BOTH",
                    body={"axis": "BOTH", "motion_source": motion_source, "pan": pan, "tilt": tilt},
                )

            def build(self, req):
                return {"name": req.name, "body": dict(req.body), "meta": {"axis": req.axis}}

        dummy = type("DummyMainWindow", (), {})()
        dummy.model = type("Model", (), {"pan": pan_state, "tilt": tilt_state})()
        dummy._tracker = SimpleNamespace(enabled=False)
        dummy.safety_gate = SimpleNamespace(gate=lambda axis, command_kind: GateResult(True))
        dummy.command_builder = Builder()
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._maybe_resync_js_target_from_telemetry = lambda axis, state: None
        dummy._drive_cfg = lambda axis: SimpleNamespace(min_deg=-90.0, max_deg=90.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._joystick_cfg = lambda axis: SimpleNamespace(
            axis_index=0 if axis == "PAN" else 1,
            invert=False,
            deadband=0.0,
            velocity=10.0,
            accel=5.0,
            decel=5.0,
        )
        dummy._joystick_position_limits = lambda axis: (-90.0, 90.0)
        dummy._ui_deg_to_lcs_deg = lambda axis, deg: deg
        dummy._ui_deg_s_to_lcs_deg_s = lambda axis, deg_s: deg_s
        dummy._joystick_deadband = lambda axis: 0.0
        dummy._joystick_motion_limits = lambda axis: MainWindow._joystick_motion_limits(dummy, axis)
        dummy._js_last_nonzero = {"PAN": False, "TILT": False}
        dummy._js_motion_active = {"PAN": False, "TILT": False}
        dummy._js_last_motion_body = {"PAN": None, "TILT": None}
        dummy._js_target_deg = {"PAN": 0.0, "TILT": 0.0}
        dummy._js_last_sent_target_deg = {"PAN": None, "TILT": None}
        dummy._js_last_update_s = {"PAN": None, "TILT": None}
        dummy._last_js_sent = {}
        dummy._js_send_eps_deg = 0.02
        dummy._js_send_interval_ms = 20
        dummy._js_motion_min_mm_s = 1e-3
        dummy._js_motion_min_mm_s2 = 1e-3
        dummy._js_motion_min_speed_frac = 0.02
        dummy._js_pending_pos_plans = {}
        dummy._js_pending_pos_deadline_ms = 0
        dummy._js_combined_window_ms = 25
        dummy._jog_dir = {"PAN": 0, "TILT": 0}
        dummy._set_joystick_preview_target = lambda axis, target: None
        dummy._set_command_status = lambda *args, **kwargs: None
        dummy._set_safety_status = lambda *args, **kwargs: None
        dummy._motion_blocked_by_lock = lambda *args, **kwargs: None
        dummy._tag_tx = lambda payload, kind, axis: payload.setdefault("meta", {}).update({"pri_kind": kind, "axis": axis})
        dummy._send_command_guarded = lambda payload, blocked_reason="": sent_payloads.append(payload) or True
        dummy._send_dual_position_command = lambda kind, pan_plan, tilt_plan, *, blocked_reason: MainWindow._send_dual_position_command(
            dummy, kind, pan_plan, tilt_plan, blocked_reason=blocked_reason
        )
        dummy._flush_pending_joystick_position = lambda force=False: MainWindow._flush_pending_joystick_position(
            dummy, force=force
        )
        return dummy, sent_payloads


if __name__ == "__main__":
    unittest.main()







