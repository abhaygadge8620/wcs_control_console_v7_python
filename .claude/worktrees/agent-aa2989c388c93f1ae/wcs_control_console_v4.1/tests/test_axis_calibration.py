import unittest

from wcs_hmi.axis_calibration import (
    abs_encoder_deg_to_ui_rel_deg,
    physical_deg_to_ui_deg,
    ui_deg_to_physical_deg,
    ui_target_abs_deg_to_drive_rel_deg,
    wrap_0_360,
    wrap_m180_180,
)


class AxisCalibrationTests(unittest.TestCase):
    def test_abs_encoder_wraps_to_signed_rel(self) -> None:
        abs_raw = -295.54
        zero_abs = 64.56
        abs_norm = wrap_0_360(abs_raw)
        rel = abs_encoder_deg_to_ui_rel_deg(abs_raw, zero_abs_deg=zero_abs)
        self.assertAlmostEqual(abs_norm, 64.46, places=2)
        self.assertAlmostEqual(rel, -0.10, places=2)

    def test_target_abs_boundary_wrap(self) -> None:
        zero_abs = 36.6
        rel_minus = ui_target_abs_deg_to_drive_rel_deg(36.5, zero_abs_deg=zero_abs)
        rel_plus = ui_target_abs_deg_to_drive_rel_deg(36.7, zero_abs_deg=zero_abs)
        self.assertAlmostEqual(rel_minus, -0.10, places=2)
        self.assertAlmostEqual(rel_plus, 0.10, places=2)

    def test_wrap_boundaries(self) -> None:
        cases = [
            (-0.1, 359.9, -0.1),
            (0.1, 0.1, 0.1),
            (359.9, 359.9, -0.1),
            (360.1, 0.1, 0.1),
            (-360.1, 359.9, -0.1),
        ]
        for raw, expected_0_360, expected_m180_180 in cases:
            with self.subTest(raw=raw):
                self.assertAlmostEqual(wrap_0_360(raw), expected_0_360, places=1)
                self.assertAlmostEqual(wrap_m180_180(raw), expected_m180_180, places=1)

    def test_ui_to_physical_round_trips_with_nonzero_zero_offset(self) -> None:
        zero_abs = 100.0
        ui_deg = 15.0

        physical = ui_deg_to_physical_deg(ui_deg, zero_offset_deg=zero_abs)
        ui_back = physical_deg_to_ui_deg(physical, zero_offset_deg=zero_abs)

        self.assertAlmostEqual(physical, 115.0, places=6)
        self.assertAlmostEqual(ui_back, ui_deg, places=6)

    def test_ui_to_physical_round_trips_negative_relative_angle(self) -> None:
        zero_abs = 36.6
        ui_deg = -0.1

        physical = ui_deg_to_physical_deg(ui_deg, zero_offset_deg=zero_abs)
        ui_back = physical_deg_to_ui_deg(physical, zero_offset_deg=zero_abs)

        self.assertAlmostEqual(ui_back, ui_deg, places=6)


if __name__ == "__main__":
    unittest.main()
