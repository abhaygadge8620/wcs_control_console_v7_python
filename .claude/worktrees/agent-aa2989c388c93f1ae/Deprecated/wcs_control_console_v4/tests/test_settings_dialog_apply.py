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


if __name__ == "__main__":
    unittest.main()
