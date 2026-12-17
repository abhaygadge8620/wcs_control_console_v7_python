import tempfile
import unittest
from pathlib import Path

from wcs_hmi.config import AppConfig


class TrackingConfigTests(unittest.TestCase):
    def test_new_tracking_sections_round_trip(self) -> None:
        cfg = AppConfig()
        cfg.tracking_input.stale_tracker_timeout_sec = 0.33
        cfg.tracking_estimator.alpha_pan = 0.81
        cfg.tracking_latency.drive_response_latency_sec = 0.09
        cfg.tracking_outer_loop.kp_pan = 1.7
        cfg.tracking_trajectory.max_following_error_deg = 2.2
        cfg.tracking_friction.enable_friction_compensation = True
        cfg.tracking_loss.prediction_hold_time_sec = 0.45

        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "config.ini"
            cfg.save(str(path))
            loaded = AppConfig.load(str(path))

        self.assertAlmostEqual(loaded.tracking_input.stale_tracker_timeout_sec, 0.33, places=6)
        self.assertAlmostEqual(loaded.tracking_estimator.alpha_pan, 0.81, places=6)
        self.assertAlmostEqual(loaded.tracking_latency.drive_response_latency_sec, 0.09, places=6)
        self.assertAlmostEqual(loaded.tracking_outer_loop.kp_pan, 1.7, places=6)
        self.assertAlmostEqual(loaded.tracking_trajectory.max_following_error_deg, 2.2, places=6)
        self.assertTrue(loaded.tracking_friction.enable_friction_compensation)
        self.assertAlmostEqual(loaded.tracking_loss.prediction_hold_time_sec, 0.45, places=6)


if __name__ == "__main__":
    unittest.main()
