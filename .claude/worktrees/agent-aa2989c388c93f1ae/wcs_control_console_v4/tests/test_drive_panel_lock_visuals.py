import unittest

from PyQt6.QtWidgets import QApplication

from wcs_hmi.config import AppConfig
from wcs_hmi.model.drive_state import DriveState
from wcs_hmi.ui.drive_panel import DrivePanel


class DrivePanelLockVisualTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._app = QApplication.instance() or QApplication([])

    def test_locked_state_highlights_lock_button_red(self) -> None:
        cfg = AppConfig()
        panel = DrivePanel("PAN", cfg, cfg.drive_pan)
        state = DriveState(axis_name="PAN")
        state.comms.stale = False
        state.enabled = True
        state.locked = True
        state.lock_state_text = "LOCKED"
        state.lock_state_valid = True

        panel.update_from(state)

        self.assertEqual(panel._btn_lock.objectName(), "danger")
        self.assertEqual(panel._btn_unlock.objectName(), "")

    def test_intermediate_state_highlights_both_lock_buttons_yellow(self) -> None:
        cfg = AppConfig()
        panel = DrivePanel("TILT", cfg, cfg.drive_tilt)
        state = DriveState(axis_name="TILT")
        state.comms.stale = False
        state.enabled = True
        state.locked = None
        state.lock_state_text = "INTERMEDIATE"
        state.lock_state_valid = True

        panel.update_from(state)

        self.assertEqual(panel._btn_lock.objectName(), "warn")
        self.assertEqual(panel._btn_unlock.objectName(), "warn")


if __name__ == "__main__":
    unittest.main()
