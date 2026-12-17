import unittest
from types import SimpleNamespace

from wcs_hmi.ui.main_window import MainWindow


class EstopAxisScopeTests(unittest.TestCase):
    def _dummy_window(self, *, tx_allowed: bool = True):
        sent: list[dict] = []
        statuses: list[tuple[str, bool | None, str | None]] = []
        refreshed: list[bool] = []
        gate_calls: list[str] = []

        class _Builder:
            def cmd_estop(self, axis: str):
                return {"axis": axis}

            def build(self, req):
                return {"name": "EStop", "body": {"axis": req["axis"]}, "meta": {}}

        class _Gate:
            def gate(self, _axis_state, _kind: str):
                gate_calls.append(_kind)
                return SimpleNamespace(allowed=True, reason="")

        dummy = type("DummyMainWindow", (), {})()
        dummy.model = SimpleNamespace(
            pan=SimpleNamespace(estop_active=False),
            tilt=SimpleNamespace(estop_active=False),
        )
        dummy.command_builder = _Builder()
        dummy.safety_gate = _Gate()
        dummy._tag_tx = lambda payload, kind, axis: payload.setdefault("meta", {}).update({"pri_kind": kind, "axis": axis})
        dummy._send_command_guarded = lambda payload, blocked_reason="": (sent.append(payload) or True) if tx_allowed else False
        dummy._set_safety_status = lambda text, good=None, tooltip=None: statuses.append((text, good, tooltip))
        dummy._set_command_status = lambda text, good=None, tooltip=None: statuses.append((text, good, tooltip))
        dummy._refresh = lambda: refreshed.append(True)
        dummy._issue_estop = lambda axis: MainWindow._issue_estop(dummy, axis)
        return dummy, sent, statuses, refreshed, gate_calls

    def test_panel_estop_pan_only_targets_pan(self) -> None:
        dummy, sent, _statuses, refreshed, gate_calls = self._dummy_window()
        cmd = SimpleNamespace(kind="ESTOP", axis="PAN")

        MainWindow._on_ui_command(dummy, cmd)

        self.assertEqual(sent, [{"name": "EStop", "body": {"axis": "PAN"}, "meta": {"pri_kind": "ESTOP", "axis": "PAN"}}])
        self.assertTrue(dummy.model.pan.estop_active)
        self.assertFalse(dummy.model.tilt.estop_active)
        self.assertTrue(refreshed)
        self.assertEqual(gate_calls, [])

    def test_panel_estop_tilt_only_targets_tilt(self) -> None:
        dummy, sent, _statuses, refreshed, gate_calls = self._dummy_window()
        cmd = SimpleNamespace(kind="ESTOP", axis="TILT")

        MainWindow._on_ui_command(dummy, cmd)

        self.assertEqual(sent, [{"name": "EStop", "body": {"axis": "TILT"}, "meta": {"pri_kind": "ESTOP", "axis": "TILT"}}])
        self.assertFalse(dummy.model.pan.estop_active)
        self.assertTrue(dummy.model.tilt.estop_active)
        self.assertTrue(refreshed)
        self.assertEqual(gate_calls, [])

    def test_panel_estop_both_targets_both(self) -> None:
        dummy, sent, _statuses, refreshed, gate_calls = self._dummy_window()
        cmd = SimpleNamespace(kind="ESTOP", axis="BOTH")

        MainWindow._on_ui_command(dummy, cmd)

        self.assertEqual(
            sent,
            [
                {"name": "EStop", "body": {"axis": "PAN"}, "meta": {"pri_kind": "ESTOP", "axis": "PAN"}},
                {"name": "EStop", "body": {"axis": "TILT"}, "meta": {"pri_kind": "ESTOP", "axis": "TILT"}},
            ],
        )
        self.assertTrue(dummy.model.pan.estop_active)
        self.assertTrue(dummy.model.tilt.estop_active)
        self.assertTrue(refreshed)
        self.assertEqual(gate_calls, [])

    def test_estop_latches_local_when_tx_blocked(self) -> None:
        dummy, sent, statuses, refreshed, gate_calls = self._dummy_window(tx_allowed=False)
        cmd = SimpleNamespace(kind="ESTOP", axis="PAN")

        MainWindow._on_ui_command(dummy, cmd)

        self.assertEqual(sent, [])
        self.assertTrue(dummy.model.pan.estop_active)
        self.assertFalse(dummy.model.tilt.estop_active)
        self.assertIn(("ESTOP TX BLOCKED", False, "ESTOP TX BLOCKED (PAN); local emergency latch is active but LCS TX was not accepted."), statuses)
        self.assertIn(("ESTOP LOCAL ONLY", False, "ESTOP TX BLOCKED (PAN); local emergency latch is active but LCS TX was not accepted."), statuses)
        self.assertTrue(refreshed)
        self.assertEqual(gate_calls, [])


if __name__ == "__main__":
    unittest.main()
