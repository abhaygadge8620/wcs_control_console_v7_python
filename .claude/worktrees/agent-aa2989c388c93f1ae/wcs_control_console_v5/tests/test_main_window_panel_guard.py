import unittest
import time
from types import SimpleNamespace

from wcs_hmi.controller.panel_io import PanelElementState, PanelSnapshot
from wcs_hmi.ui.main_window import MainWindow, _command_name_to_ui


class _DummyStatusBar:
    def __init__(self) -> None:
        self.messages: list[str] = []

    def showMessage(self, msg: str) -> None:
        self.messages.append(msg)


class _DummyTransport:
    def __init__(self) -> None:
        self.sent: list[dict] = []

    def send_command(self, payload: dict) -> None:
        self.sent.append(payload)


class _DummyPanelIo:
    def __init__(self, connected: bool, description: str) -> None:
        self._snap = PanelSnapshot(connected=connected, description=description, last_rx_time_ms=None)

    def snapshot(self) -> PanelSnapshot:
        return self._snap


class MainWindowPanelGuardTests(unittest.TestCase):
    def test_joystick_home_command_name_maps_to_home_ui_command(self) -> None:
        ui_cmd = _command_name_to_ui("HOME", "TILT")

        self.assertIsNotNone(ui_cmd)
        self.assertEqual(ui_cmd.kind, "HOME")
        self.assertEqual(ui_cmd.axis, "TILT")

    def test_process_panel_inputs_uses_button_name_when_id_changes(self) -> None:
        triggered: list[str] = []
        dummy = type("DummyMainWindow", (), {})()
        dummy._panel_prev_values = {}
        dummy._trigger_panel_action = lambda action: triggered.append(action)
        dummy._panel_action_state = lambda snap, action: MainWindow._panel_action_state(dummy, snap, action)

        snap = PanelSnapshot(
            connected=True,
            description="CONNECTED",
            inputs_by_id={205: PanelElementState(id=205, name="PARK", value=1)},
            inputs_by_name={"PARK": PanelElementState(id=205, name="PARK", value=1)},
        )

        MainWindow._process_panel_inputs(dummy, snap)

        self.assertEqual(triggered, ["PARK"])
        self.assertEqual(dummy._panel_prev_values[205], 1)

    def test_send_command_guarded_blocks_when_panel_disconnected(self) -> None:
        dummy = type("DummyMainWindow", (), {})()
        dummy.panel_io = _DummyPanelIo(False, "WAITING 239.255.2.3:50100")
        dummy.transport = _DummyTransport()
        dummy._status = _DummyStatusBar()
        dummy._panel_command_ready = lambda: MainWindow._panel_command_ready(dummy)

        sent = MainWindow._send_command_guarded(dummy, {"type": "test"}, blocked_reason="MOVE blocked")

        self.assertFalse(sent)
        self.assertEqual(dummy.transport.sent, [])
        self.assertEqual(dummy._status.messages[-1], "MOVE blocked [WAITING 239.255.2.3:50100]")

    def test_send_command_guarded_allows_when_panel_connected(self) -> None:
        dummy = type("DummyMainWindow", (), {})()
        dummy.panel_io = _DummyPanelIo(True, "CONNECTED 239.255.2.3:50100 age=0ms")
        dummy.transport = _DummyTransport()
        dummy._status = _DummyStatusBar()
        dummy._panel_command_ready = lambda: MainWindow._panel_command_ready(dummy)

        sent = MainWindow._send_command_guarded(dummy, {"type": "test"})

        self.assertTrue(sent)
        self.assertEqual(dummy.transport.sent, [{"type": "test"}])
        self.assertEqual(dummy._status.messages, [])

    def test_motion_blocked_by_lock_alerts_user(self) -> None:
        class _DummyEventLog:
            def __init__(self) -> None:
                self.errors: list[str] = []

            def error(self, msg: str) -> None:
                self.errors.append(msg)

        dummy = type("DummyMainWindow", (), {})()
        dummy._status = _DummyStatusBar()
        dummy.event_log = _DummyEventLog()
        dummy._last_lock_alert_ms = {"PAN": 0, "TILT": 0, "BOTH": 0}

        MainWindow._motion_blocked_by_lock(dummy, "PAN", "MOVE")

        self.assertEqual(dummy._status.messages[-1], "PAN MOVE blocked: DRIVE LOCKED")
        self.assertEqual(dummy.event_log.errors[-1], "PAN MOVE blocked: DRIVE LOCKED")

    def test_lock_feedback_confirms_pending_unlock_from_telemetry(self) -> None:
        class _DummyEventLog:
            def __init__(self) -> None:
                self.errors: list[str] = []
                self.infos: list[str] = []
                self.warns: list[str] = []

            def error(self, msg: str) -> None:
                self.errors.append(msg)

            def info(self, msg: str) -> None:
                self.infos.append(msg)

            def warn(self, msg: str) -> None:
                self.warns.append(msg)

        statuses: list[tuple[str, bool | None, str | None]] = []
        safeties: list[tuple[str, bool | None, str | None]] = []
        dummy = type("DummyMainWindow", (), {})()
        dummy.event_log = _DummyEventLog()
        dummy._pending_lock_feedback = {
            "PAN": {"action": "UNLOCK", "expected_state": "UNLOCKED", "sent_ms": int(time.time() * 1000) - 50, "source": "ui"}
        }
        dummy._lock_state_event_seen = {"PAN": "", "TILT": ""}
        dummy.model = SimpleNamespace(
            pan=SimpleNamespace(lock_state_text="UNLOCKED", comms=SimpleNamespace(last_rx_time_ms=int(time.time() * 1000))),
            tilt=SimpleNamespace(lock_state_text="UNKNOWN", comms=SimpleNamespace(last_rx_time_ms=None)),
        )
        dummy._set_command_status = lambda text, *, good, tooltip=None: statuses.append((text, good, tooltip))
        dummy._set_safety_status = lambda text, *, good, tooltip=None: safeties.append((text, good, tooltip))
        dummy._publish_lock_state_event = lambda axis, state: MainWindow._publish_lock_state_event(dummy, axis, state)

        MainWindow._refresh_lock_feedback(dummy, "PAN")

        self.assertEqual(dummy._pending_lock_feedback, {})
        self.assertTrue(statuses)
        self.assertEqual(statuses[-1][0], "PAN UNLOCK confirmed by telemetry (ui)")
        self.assertTrue(statuses[-1][1])
        self.assertIn("PAN UNLOCK confirmed by telemetry (ui)", dummy.event_log.infos)
        self.assertEqual(safeties, [])

    def test_lock_feedback_timeout_logs_safety_error(self) -> None:
        class _DummyEventLog:
            def __init__(self) -> None:
                self.errors: list[str] = []
                self.infos: list[str] = []
                self.warns: list[str] = []

            def error(self, msg: str) -> None:
                self.errors.append(msg)

            def info(self, msg: str) -> None:
                self.infos.append(msg)

            def warn(self, msg: str) -> None:
                self.warns.append(msg)

        statuses: list[tuple[str, bool | None, str | None]] = []
        safeties: list[tuple[str, bool | None, str | None]] = []
        dummy = type("DummyMainWindow", (), {})()
        dummy.event_log = _DummyEventLog()
        dummy._pending_lock_feedback = {
            "PAN": {"action": "UNLOCK", "expected_state": "UNLOCKED", "sent_ms": int(time.time() * 1000) - 3000, "source": "ui"}
        }
        dummy._lock_state_event_seen = {"PAN": "UNLOCKED", "TILT": ""}
        dummy.model = SimpleNamespace(
            pan=SimpleNamespace(lock_state_text="LOCKED", comms=SimpleNamespace(last_rx_time_ms=int(time.time() * 1000))),
            tilt=SimpleNamespace(lock_state_text="UNKNOWN", comms=SimpleNamespace(last_rx_time_ms=None)),
        )
        dummy._set_command_status = lambda text, *, good, tooltip=None: statuses.append((text, good, tooltip))
        dummy._set_safety_status = lambda text, *, good, tooltip=None: safeties.append((text, good, tooltip))
        dummy._publish_lock_state_event = lambda axis, state: MainWindow._publish_lock_state_event(dummy, axis, state)

        MainWindow._refresh_lock_feedback(dummy, "PAN")

        self.assertEqual(dummy._pending_lock_feedback, {})
        self.assertEqual(statuses[-1][0], "PAN UNLOCK feedback mismatch")
        self.assertFalse(statuses[-1][1])
        self.assertTrue(safeties)
        self.assertIn("LOCK SAFETY: PAN UNLOCK feedback mismatch; telemetry=LOCKED", safeties[-1][0])
        self.assertIn("LOCK SAFETY: PAN UNLOCK feedback mismatch; telemetry=LOCKED", dummy.event_log.errors)

    def test_panel_lock_leds_follow_telemetry_state(self) -> None:
        dummy = type("DummyMainWindow", (), {})()
        dummy._panel_error_latch = {"LOCK": None, "UNLOCK": None}
        dummy.model = SimpleNamespace(
            pan=SimpleNamespace(lock_state_text="INTERMEDIATE"),
            tilt=SimpleNamespace(lock_state_text="UNLOCKED"),
        )

        self.assertEqual(MainWindow._panel_led_for_lock_axis(dummy, True, "PAN", True), 1)
        self.assertEqual(MainWindow._panel_led_for_lock_axis(dummy, True, "PAN", False), 0)
        self.assertEqual(MainWindow._panel_led_for_lock_axis(dummy, False, "PAN", True), 1)
        self.assertEqual(MainWindow._panel_led_for_lock_axis(dummy, True, "TILT", True), 0)
        self.assertEqual(MainWindow._panel_led_for_lock_axis(dummy, False, "TILT", True), 1)

    def test_log_track_tx_debug_tracks_single_axis_payload(self) -> None:
        class _DummyEventLog:
            def __init__(self) -> None:
                self.infos: list[str] = []

            def info(self, msg: str) -> None:
                self.infos.append(msg)

        dummy = type("DummyMainWindow", (), {})()
        dummy.event_log = _DummyEventLog()
        dummy._pending_track_debug = {}
        payload = {
            "name": "MoveToPositionDeg",
            "body": {"axis": "PAN", "target_deg": 12.5},
            "meta": {"pri_kind": "TRACK", "axis": "PAN"},
        }

        MainWindow._log_track_tx_debug(dummy, payload)

        self.assertIn("PAN", dummy._pending_track_debug)
        self.assertEqual(dummy._pending_track_debug["PAN"]["payload"], payload)
        self.assertTrue(dummy.event_log.infos)
        self.assertIn("TRACK TX JSON", dummy.event_log.infos[-1])


if __name__ == "__main__":
    unittest.main()
