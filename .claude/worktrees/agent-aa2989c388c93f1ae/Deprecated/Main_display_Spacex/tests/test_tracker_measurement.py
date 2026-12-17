import unittest

from modules.tracker_measurement import TrackerOutputSettings, shape_tracker_measurement


class TrackerMeasurementTests(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = TrackerOutputSettings()

    def test_jitter_and_hold_band_stay_zero(self) -> None:
        previous_pan = None
        outputs = []
        for pixel_dx in (0, 1, 2, 3, 5, 8):
            result = shape_tracker_measurement(
                raw_pixel_dx=float(pixel_dx),
                raw_pixel_dy=0.0,
                frame_width=1920,
                frame_height=1080,
                hfov_deg=10.0,
                vfov_deg=5.625,
                previous_pan_error_deg=previous_pan,
                previous_tilt_error_deg=0.0,
                config=self.cfg,
            )
            outputs.append(result.pan_error_deg)
            previous_pan = result.pan_error_deg
        self.assertEqual(outputs, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def test_output_is_bounded_and_jump_is_clamped(self) -> None:
        first = shape_tracker_measurement(
            raw_pixel_dx=250.0,
            raw_pixel_dy=0.0,
            frame_width=1920,
            frame_height=1080,
            hfov_deg=10.0,
            vfov_deg=5.625,
            previous_pan_error_deg=None,
            previous_tilt_error_deg=0.0,
            config=self.cfg,
        )
        second = shape_tracker_measurement(
            raw_pixel_dx=900.0,
            raw_pixel_dy=0.0,
            frame_width=1920,
            frame_height=1080,
            hfov_deg=10.0,
            vfov_deg=5.625,
            previous_pan_error_deg=first.pan_error_deg,
            previous_tilt_error_deg=0.0,
            config=self.cfg,
        )
        self.assertLessEqual(abs(first.pan_error_deg), self.cfg.max_pan_error_deg)
        self.assertLessEqual(abs(second.pan_error_deg), self.cfg.max_pan_error_deg)
        self.assertLessEqual(abs(second.pan_error_deg - first.pan_error_deg), self.cfg.max_measurement_jump_deg)

    def test_invalid_fov_returns_zero_invalid_measurement(self) -> None:
        result = shape_tracker_measurement(
            raw_pixel_dx=12.0,
            raw_pixel_dy=4.0,
            frame_width=1920,
            frame_height=1080,
            hfov_deg=0.0,
            vfov_deg=0.0,
            previous_pan_error_deg=None,
            previous_tilt_error_deg=None,
            config=self.cfg,
        )
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "invalid_fov")
        self.assertEqual(result.pan_error_deg, 0.0)
        self.assertEqual(result.tilt_error_deg, 0.0)


if __name__ == "__main__":
    unittest.main()
