import unittest
from unittest.mock import patch

from PyQt6.QtWidgets import QApplication

from wcs_hmi.config import AppConfig
from wcs_hmi.ui import settings_dialog as settings_dialog_module
from wcs_hmi.ui.settings_dialog import SettingsDialog


class _DummySignal:
    def __init__(self) -> None:
        self._callbacks = []

    def connect(self, callback) -> None:
        self._callbacks.append(callback)


class _DummyJoystick:
    def __init__(self) -> None:
        self.button_pressed = _DummySignal()


class _DummyStructs:
    def accepted_commands(self):
        return [{"name": "MOVE"}, {"name": "HOME"}]


class SettingsDialogApplyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._app = QApplication.instance() or QApplication([])

    def test_failed_save_does_not_mutate_live_config(self) -> None:
        cfg = AppConfig()
        original_port = cfg.transport.port
        original_pan_min = cfg.drive_pan.min_deg
        dialog = SettingsDialog(cfg, _DummyStructs(), _DummyJoystick())
        emitted: list[dict] = []
        warnings: list[tuple[str, str]] = []
        dialog.settings_applied.connect(emitted.append)

        dialog._port.setValue(original_port + 100)
        dialog._pan_min.setValue(original_pan_min + 5.0)

        with patch.object(AppConfig, "save", autospec=True, side_effect=ValueError("synthetic save failure")):
            with patch.object(
                settings_dialog_module.QMessageBox,
                "warning",
                side_effect=lambda parent, title, text: warnings.append((title, text)),
            ):
                dialog.apply()

        self.assertEqual(cfg.transport.port, original_port)
        self.assertEqual(cfg.drive_pan.min_deg, original_pan_min)
        self.assertEqual(emitted, [])
        self.assertEqual(warnings, [("Settings Not Applied", "synthetic save failure")])

    def test_tracker_settings_apply_immediately_and_emit_tracker_changed(self) -> None:
        cfg = AppConfig()
        dialog = SettingsDialog(cfg, _DummyStructs(), _DummyJoystick())
        emitted: list[dict] = []
        dialog.settings_applied.connect(emitted.append)

        dialog._trk_dead_pan.setValue(cfg.tracker_control.deadband_pan_deg + 0.15)
        dialog._trk_feedback_timeout.setValue(cfg.tracker_control.feedback_timeout_ms + 100)

        with patch.object(AppConfig, "save", autospec=True, return_value=None):
            dialog.apply()

        self.assertAlmostEqual(cfg.tracker_control.deadband_pan_deg, 0.20, places=6)
        self.assertEqual(cfg.tracker_control.feedback_timeout_ms, 850)
        self.assertTrue(emitted)
        self.assertTrue(emitted[-1]["tracker_changed"])
        self.assertTrue(emitted[-1]["tracking_runtime_reset_required"])

    def test_live_tracking_tuning_flush_applies_without_manual_apply(self) -> None:
        cfg = AppConfig()
        dialog = SettingsDialog(cfg, _DummyStructs(), _DummyJoystick())
        emitted: list[dict] = []
        dialog.settings_applied.connect(emitted.append)

        dialog._tracking_kp_pan.setValue(cfg.tracking_outer_loop.kp_pan + 0.5)

        with patch.object(AppConfig, "save", autospec=True, return_value=None):
            dialog._flush_pending_live_apply()

        self.assertAlmostEqual(cfg.tracking_outer_loop.kp_pan, 1.7, places=6)
        self.assertTrue(emitted)
        self.assertTrue(emitted[-1]["tracker_changed"])
        self.assertTrue(emitted[-1]["tracking_runtime_reset_required"])

    def test_tracker_transport_and_input_fields_apply(self) -> None:
        cfg = AppConfig()
        dialog = SettingsDialog(cfg, _DummyStructs(), _DummyJoystick())

        dialog._tracker_enabled.setChecked(False)
        dialog._tracker_group.setText("239.10.10.10")
        dialog._tracker_port.setValue(55000)
        dialog._tracker_iface.setText("169.254.1.10")
        dialog._tracker_loopback.setChecked(False)
        dialog._tracker_stale.setValue(222)
        dialog._tracking_input_is_angular_error.setChecked(False)
        dialog._tracking_require_tracker_timestamp.setChecked(False)
        dialog._tracking_require_mount_feedback.setChecked(False)
        dialog._tracking_pan_error_sign.setValue(-1.0)
        dialog._tracking_tilt_error_sign.setValue(-1.0)

        with patch.object(AppConfig, "save", autospec=True, return_value=None):
            dialog.apply()

        self.assertFalse(cfg.tracker_telemetry.enabled)
        self.assertEqual(cfg.tracker_telemetry.group_addr, "239.10.10.10")
        self.assertEqual(cfg.tracker_telemetry.port, 55000)
        self.assertEqual(cfg.tracker_telemetry.iface, "169.254.1.10")
        self.assertFalse(cfg.tracker_telemetry.loopback)
        self.assertEqual(cfg.tracker_telemetry.staleness_ms, 222)
        self.assertFalse(cfg.tracking_input.input_is_angular_error_deg)
        self.assertFalse(cfg.tracking_input.require_tracker_timestamp)
        self.assertFalse(cfg.tracking_input.require_mount_feedback)
        self.assertEqual(cfg.tracking_input.pan_error_sign, -1.0)
        self.assertEqual(cfg.tracking_input.tilt_error_sign, -1.0)

    def test_joystick_mapping_command_list_includes_home_shortcuts(self) -> None:
        dialog = SettingsDialog(AppConfig(), _DummyStructs(), _DummyJoystick())

        commands = [dialog._map_cmd.itemText(i) for i in range(dialog._map_cmd.count())]

        self.assertIn("HOME PAN", commands)
        self.assertIn("HOME TILT", commands)
        self.assertIn("HOME BOTH", commands)

    def test_home_shortcut_mapping_saves_as_home_axis_pair(self) -> None:
        cfg = AppConfig()
        dialog = SettingsDialog(cfg, _DummyStructs(), _DummyJoystick())

        dialog._map_btn_idx.setText("7")
        dialog._map_cmd.setCurrentText("HOME TILT")
        dialog._add_mapping()

        self.assertEqual(cfg.joystick_buttons[7], "HOME:TILT")
        self.assertEqual(dialog._map_axis.currentText(), "TILT")
        self.assertFalse(dialog._map_axis.isEnabled())

if __name__ == "__main__":
    unittest.main()
