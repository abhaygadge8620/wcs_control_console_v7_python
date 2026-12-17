from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from modules.tracker_measurement import TrackerOutputSettings, shape_tracker_measurement


def _pixels_to_angle_deg(pixel_error: float, frame_extent: int, fov_deg: float) -> float:
    half_extent = max(1.0, float(frame_extent) / 2.0)
    half_fov_rad = math.radians(max(1e-6, float(fov_deg))) / 2.0
    normalized = float(pixel_error) / half_extent
    return math.degrees(math.atan(normalized * math.tan(half_fov_rad)))


class TrackerMeasurementModeTests(unittest.TestCase):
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

    def test_none_mode_bypasses_tracker_output_processing(self) -> None:
        frame_width = 1920
        frame_height = 1080
        hfov_deg = 83.1
        vfov_deg = 53.0
        raw_pixel_dx = 3.0
        raw_pixel_dy = -2.0
        expected_pan = _pixels_to_angle_deg(raw_pixel_dx, frame_width, hfov_deg)
        expected_tilt = -_pixels_to_angle_deg(raw_pixel_dy, frame_height, vfov_deg)

        result = shape_tracker_measurement(
            raw_pixel_dx=raw_pixel_dx,
            raw_pixel_dy=raw_pixel_dy,
            frame_width=frame_width,
            frame_height=frame_height,
            hfov_deg=hfov_deg,
            vfov_deg=vfov_deg,
            previous_pan_error_deg=1.5,
            previous_tilt_error_deg=-1.5,
            config=TrackerOutputSettings(
                jitter_reduction_mode="none",
                pixel_deadband_px=10.0,
                pixel_hold_band_px=20.0,
                angular_deadband_deg=1.0,
                max_pan_error_deg=0.1,
                max_tilt_error_deg=0.1,
                measurement_lowpass_alpha=0.1,
                max_measurement_jump_deg=0.1,
            ),
        )

        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.pan_error_deg, expected_pan, places=9)
        self.assertAlmostEqual(result.tilt_error_deg, expected_tilt, places=9)
        self.assertEqual(result.reason, "pan:none,tilt:none")

    def test_unknown_mode_still_falls_back_to_legacy_processing(self) -> None:
        result = shape_tracker_measurement(
            raw_pixel_dx=3.0,
            raw_pixel_dy=0.0,
            frame_width=1920,
            frame_height=1080,
            hfov_deg=83.1,
            vfov_deg=53.0,
            previous_pan_error_deg=None,
            previous_tilt_error_deg=None,
            config=TrackerOutputSettings(
                jitter_reduction_mode="unexpected_mode",
                pixel_deadband_px=10.0,
                pixel_hold_band_px=20.0,
            ),
        )

        self.assertEqual(result.pan_error_deg, 0.0)
        self.assertEqual(result.reason, "pan:pixel_deadband,tilt:pixel_deadband")


if __name__ == "__main__":
    unittest.main()
