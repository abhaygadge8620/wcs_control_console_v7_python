import tempfile
import unittest
from types import SimpleNamespace

from wcs_hmi.config import AppConfig, DriveSection
from wcs_hmi.controller.safety_gate import GateResult
from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.ui.drive_panel import UiCommand
from wcs_hmi.ui.main_window import MainWindow


class DriveLimitValidationTests(unittest.TestCase):
    def _load_from_ini(self, ini_text: str) -> AppConfig:
        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            f.write(ini_text)
            path = f.name
        return AppConfig.load(path)

    def test_load_reports_reversed_pan_limits(self) -> None:
        cfg = self._load_from_ini(
            """
[drive_pan]
min_deg = 90
max_deg = -90
            """.strip()
        )

        self.assertIn("PAN CONFIG INVALID", cfg.config_errors[0])
        self.assertIsNotNone(cfg.axis_limit_error("PAN"))

    def test_save_rejects_reversed_limits(self) -> None:
        cfg = AppConfig()
        cfg.drive_pan.min_deg = 90.0
        cfg.drive_pan.max_deg = -90.0

        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name

        with self.assertRaises(ValueError):
            cfg.save(path)

    def test_main_window_blocks_motion_when_axis_limits_invalid(self) -> None:
        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return GateResult(True)

        class _DummyTransport:
            def __init__(self) -> None:
                self.sent: list[dict] = []

            def send_command(self, payload: dict) -> None:
                self.sent.append(payload)

        class _DummyPanelIo:
            def snapshot(self):
                return type("Snap", (), {"connected": True, "description": "CONNECTED"})()

        class _DummyCommandBuilder:
            def build(self, req):
                return {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}}

            def cmd_velocity(self, axis, velocity, accel, decel):
                return {"axis": axis, "velocity": velocity, "accel": accel, "decel": decel}

        dummy = type("DummyMainWindow", (), {})()
        dummy.cfg = AppConfig()
        dummy.cfg.drive_pan = DriveSection(min_deg=90.0, max_deg=-90.0)
        dummy.cfg.validate()
        dummy.model = type("Model", (), {"pan": DriveState(axis_name="PAN"), "tilt": DriveState(axis_name="TILT")})()
        dummy.safety_gate = _DummySafetyGate()
        dummy.command_builder = _DummyCommandBuilder()
        dummy.transport = _DummyTransport()
        dummy.panel_io = _DummyPanelIo()
        dummy._jog_dir = {"PAN": 0, "TILT": 0}
        dummy._last_js_sent = {}
        dummy._set_safety_status_calls: list[str] = []
        dummy._set_safety_status = lambda text, good=False, tooltip=None: dummy._set_safety_status_calls.append(text)
        dummy._motion_blocked_by_lock = lambda axis, kind: None
        dummy._send_command_guarded = lambda payload, blocked_reason="": True
        dummy._tag_tx = lambda payload, kind, axis: None
        dummy._optimistic_update = lambda axis_state, cmd: None
        dummy._lcs_connected = lambda: True
        dummy._both_axes_parked = lambda: True
        dummy._set_system_status = lambda *args, **kwargs: None
        dummy._run_lock_unlock_both = lambda lock, source: None
        dummy._set_command_status = lambda *args, **kwargs: None
        dummy._axis_motion_config_error = lambda axis: MainWindow._axis_motion_config_error(dummy, axis)

        MainWindow._on_ui_command(dummy, UiCommand(kind="JOG_PLUS", axis="PAN"))

        self.assertTrue(dummy._set_safety_status_calls)
        self.assertIn("PAN CONFIG INVALID", dummy._set_safety_status_calls[-1])
        self.assertEqual(dummy.transport.sent, [])

    def test_tracker_hold_clamps_out_of_range_actual_position(self) -> None:
        statuses: list[tuple[str, bool | None, str | None]] = []

        dummy = type("DummyMainWindow", (), {})()
        dummy.cfg = AppConfig()
        dummy.cfg.drive_pan = DriveSection(min_deg=-90.0, max_deg=90.0)
        dummy.cfg.drive_tilt = DriveSection(min_deg=-10.0, max_deg=45.0)
        dummy.model = type(
            "Model",
            (),
            {
                "pan": DriveState(axis_name="PAN", actual_deg=96.0),
                "tilt": DriveState(axis_name="TILT", actual_deg=-12.0),
            },
        )()
        dummy._drive_cfg = lambda axis: dummy.cfg.drive_pan if axis == "PAN" else dummy.cfg.drive_tilt
        dummy._reset_tracker_target_gate = lambda: None
        dummy._set_command_status = lambda text, good=None, tooltip=None: statuses.append((text, good, tooltip))

        MainWindow._hold_tracker_position(dummy, "TRACK LOST")

        self.assertEqual(dummy.model.pan.commanded_deg, 90.0)
        self.assertEqual(dummy.model.tilt.commanded_deg, -10.0)
        self.assertEqual(statuses[-1][0], "TRACK HOLD")
        self.assertTrue(statuses[-1][1])
        self.assertIn("drive holds the last commanded target", statuses[-1][2])
        self.assertIn("TRACK LOST", statuses[-1][2])

    def test_reset_tracker_motion_source_repeats_last_motion_with_normal_source_once(self) -> None:
        resent: list[dict] = []

        dummy = type("DummyMainWindow", (), {})()
        dummy._tracker_motion_active = True
        dummy._tracker_last_motion_body = {"PAN": {"target_deg": 10.0}, "TILT": {"target_deg": -3.0}}
        dummy._repeat_motion_body_with_normal_source = (
            lambda axis_bodies, *, kind, reason: resent.append(
                {"axis_bodies": axis_bodies, "kind": kind, "reason": reason}
            )
            or True
        )

        MainWindow._reset_tracker_motion_source(dummy)

        self.assertEqual(
            resent,
            [
                {
                    "axis_bodies": {"PAN": {"target_deg": 10.0}, "TILT": {"target_deg": -3.0}},
                    "kind": "POS_HOLD",
                    "reason": "tracker end",
                }
            ],
        )
        self.assertFalse(dummy._tracker_motion_active)

    def test_send_pos_hold_includes_motion_params(self) -> None:
        built_payloads: list[dict] = []

        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return GateResult(True)

        class _DummyCommandBuilder:
            def cmd_home(self, axis, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None):
                return {
                    "name": "MoveToPositionDeg",
                    "axis": axis,
                    "target_deg": float(target_deg),
                    "velocity": velocity,
                    "accel": accel,
                    "decel": decel,
                    "motion_source": motion_source,
                }

            def build(self, req):
                body = {"axis": req["axis"], "target_deg": req["target_deg"]}
                if req["velocity"] is not None:
                    body["velocity"] = req["velocity"]
                if req["accel"] is not None:
                    body["accel"] = req["accel"]
                if req["decel"] is not None:
                    body["decel"] = req["decel"]
                payload = {"name": req["name"], "body": body}
                built_payloads.append(payload)
                return payload

        dummy = type("DummyMainWindow", (), {})()
        dummy.cfg = AppConfig()
        dummy.model = type(
            "Model",
            (),
            {"pan": DriveState(axis_name="PAN", commanded_deg=0.0), "tilt": DriveState(axis_name="TILT")},
        )()
        dummy.safety_gate = _DummySafetyGate()
        dummy.command_builder = _DummyCommandBuilder()
        dummy._axis_motion_config_error = lambda axis: None
        dummy._drive_cfg = lambda axis: SimpleNamespace(min_deg=-180.0, max_deg=180.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._ui_deg_to_lcs_deg = lambda axis, value: float(value)
        dummy._tag_tx = lambda payload, kind, axis: None
        dummy._send_command_guarded = lambda payload, blocked_reason="": True
        dummy._set_command_status = lambda *args, **kwargs: None

        MainWindow._send_pos_hold(dummy, "PAN", 12.5, "TRACK LOST")

        self.assertEqual(len(built_payloads), 1)
        payload = built_payloads[0]
        self.assertEqual(payload["name"], "MoveToPositionDeg")
        self.assertEqual(payload["body"]["axis"], "PAN")
        self.assertEqual(payload["body"]["target_deg"], 12.5)
        self.assertAlmostEqual(payload["body"]["velocity"], 10.0)
        self.assertAlmostEqual(payload["body"]["accel"], 5.0)
        self.assertAlmostEqual(payload["body"]["decel"], 5.0)

    def test_send_pos_hold_skips_send_when_target_is_unchanged(self) -> None:
        built_payloads: list[dict] = []

        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return GateResult(True)

        class _DummyCommandBuilder:
            def cmd_home(self, axis, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None):
                built_payloads.append({"axis": axis, "target_deg": float(target_deg), "motion_source": motion_source})
                return {
                    "name": "MoveToPositionDeg",
                    "axis": axis,
                    "target_deg": float(target_deg),
                    "motion_source": motion_source,
                }

            def build(self, req):
                return {"name": req["name"], "body": {"axis": req["axis"], "target_deg": req["target_deg"]}}

        sent_payloads: list[dict] = []
        statuses: list[str] = []

        dummy = type("DummyMainWindow", (), {})()
        dummy.cfg = AppConfig()
        dummy.model = type(
            "Model",
            (),
            {"pan": DriveState(axis_name="PAN", commanded_deg=12.5), "tilt": DriveState(axis_name="TILT")},
        )()
        dummy.safety_gate = _DummySafetyGate()
        dummy.command_builder = _DummyCommandBuilder()
        dummy._axis_motion_config_error = lambda axis: None
        dummy._ui_deg_to_lcs_deg = lambda axis, value: float(value)
        dummy._tag_tx = lambda payload, kind, axis: None
        dummy._send_command_guarded = lambda payload, blocked_reason="": sent_payloads.append(payload) or True
        dummy._set_command_status = lambda text, good=True, tooltip=None: statuses.append(text)

        MainWindow._send_pos_hold(dummy, "PAN", 12.5, "TRACK LOST")

        self.assertEqual(built_payloads, [])
        self.assertEqual(sent_payloads, [])
        self.assertTrue(statuses)

    def test_run_park_command_sends_combined_pan_tilt_frame(self) -> None:
        sent_payloads: list[dict] = []
        statuses: list[str] = []

        class _DummySafetyGate:
            def gate(self, axis, command_kind):
                return GateResult(True)

        class _DummyCommandBuilder:
            def cmd_home(self, axis, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None):
                body = {"target_deg": float(target_deg)}
                if velocity is not None:
                    body["velocity"] = float(velocity)
                if accel is not None:
                    body["accel"] = float(accel)
                if decel is not None:
                    body["decel"] = float(decel)
                if motion_source is not None:
                    body["motion_source"] = motion_source
                return SimpleNamespace(name="MoveToPositionDeg", axis=axis, body=body)

            def cmd_motion_per_axis(self, name, *, pan=None, tilt=None, motion_source=None):
                body = {}
                if motion_source is not None:
                    body["motion_source"] = motion_source
                if pan is not None:
                    body["pan"] = dict(pan)
                if tilt is not None:
                    body["tilt"] = dict(tilt)
                return SimpleNamespace(name=name, axis="BOTH", body=body)

            def build(self, req):
                body = dict(req.body)
                body.setdefault("axis", req.axis)
                return {"name": req.name, "body": body, "meta": {}}

        dummy = type("DummyMainWindow", (), {})()
        dummy.cfg = AppConfig()
        dummy.cfg.home_pan.velocity = 2.0
        dummy.cfg.home_pan.accel = 1.5
        dummy.cfg.home_tilt.velocity = 1.0
        dummy.cfg.home_tilt.accel = 0.75
        dummy.model = type(
            "Model",
            (),
            {"pan": DriveState(axis_name="PAN"), "tilt": DriveState(axis_name="TILT")},
        )()
        dummy.safety_gate = _DummySafetyGate()
        dummy.command_builder = _DummyCommandBuilder()
        dummy._axis_motion_config_error = lambda axis: ""
        dummy._drive_cfg = lambda axis: SimpleNamespace(min_deg=-180.0, max_deg=180.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._ui_deg_to_lcs_deg = lambda axis, value: float(value)
        dummy._lcs_connected = lambda: True
        dummy._tag_tx = lambda payload, kind, axis: payload.setdefault("meta", {}).update({"pri_kind": kind, "axis": axis})
        dummy._send_command_guarded = lambda payload, blocked_reason="": sent_payloads.append(payload) or True
        dummy._set_command_status = lambda text, good=True, tooltip=None: statuses.append(text)
        dummy._set_safety_status = lambda *args, **kwargs: None
        dummy._set_system_status = lambda *args, **kwargs: None
        dummy._refresh = lambda: None
        dummy._panel_park_active = False
        dummy._build_home_request = lambda axis: MainWindow._build_home_request(dummy, axis)
        dummy._build_home_plan = lambda axis: MainWindow._build_home_plan(dummy, axis)
        dummy._send_dual_position_command = (
            lambda kind, pan_plan, tilt_plan, blocked_reason: MainWindow._send_dual_position_command(
                dummy, kind, pan_plan, tilt_plan, blocked_reason=blocked_reason
            )
        )

        MainWindow._run_park_command(dummy, "panel")

        self.assertEqual(len(sent_payloads), 1)
        payload = sent_payloads[0]
        self.assertEqual(payload["name"], "MoveToPositionDeg")
        self.assertEqual(payload["meta"]["axis"], "BOTH")
        self.assertEqual(payload["body"]["axis"], "BOTH")
        self.assertIn("pan", payload["body"])
        self.assertIn("tilt", payload["body"])
        self.assertAlmostEqual(payload["body"]["pan"]["velocity"], 2.0)
        self.assertAlmostEqual(payload["body"]["pan"]["accel"], 1.5)
        self.assertAlmostEqual(payload["body"]["pan"]["decel"], 1.5)
        self.assertAlmostEqual(payload["body"]["tilt"]["velocity"], 1.0)
        self.assertAlmostEqual(payload["body"]["tilt"]["accel"], 0.75)
        self.assertAlmostEqual(payload["body"]["tilt"]["decel"], 0.75)
        self.assertEqual(dummy.model.pan.commanded_deg, 0.0)
        self.assertEqual(dummy.model.tilt.commanded_deg, 0.0)
        self.assertTrue(dummy._panel_park_active)

    def test_build_home_request_uses_dedicated_home_motion_settings(self) -> None:
        captured: dict[str, float | str | None] = {}

        class _DummyCommandBuilder:
            def cmd_home(self, axis, target_deg=0.0, velocity=None, accel=None, decel=None, motion_source=None):
                captured.update(
                    {
                        "axis": axis,
                        "target_deg": float(target_deg),
                        "velocity": velocity,
                        "accel": accel,
                        "decel": decel,
                        "motion_source": motion_source,
                    }
                )
                return SimpleNamespace(name="MoveToPositionDeg", axis=axis, body=dict(captured))

        dummy = type("DummyMainWindow", (), {})()
        dummy.cfg = AppConfig()
        dummy.cfg.home_pan.velocity = 2.5
        dummy.cfg.home_pan.accel = 1.25
        dummy.command_builder = _DummyCommandBuilder()
        dummy._axis_motion_config_error = lambda axis: None
        dummy._drive_cfg = lambda axis: SimpleNamespace(min_deg=-180.0, max_deg=180.0, velocity=10.0, accel=5.0, decel=5.0)
        dummy._ui_deg_to_lcs_deg = lambda axis, value: float(value)

        MainWindow._build_home_request(dummy, "PAN")

        self.assertEqual(captured["axis"], "PAN")
        self.assertEqual(captured["target_deg"], 0.0)
        self.assertAlmostEqual(float(captured["velocity"]), 2.5)
        self.assertAlmostEqual(float(captured["accel"]), 1.25)
        self.assertAlmostEqual(float(captured["decel"]), 1.25)


if __name__ == "__main__":
    unittest.main()
