import unittest
from types import SimpleNamespace

from wcs_hmi.controller.tracker import TrackerController


class TrackerCorrectionTests(unittest.TestCase):
    def _controller(self) -> TrackerController:
        cfg = SimpleNamespace(
            tracker_control=SimpleNamespace(
                update_period_ms=80,
                command_gain_pct=35.0,
                max_position_step_deg=0.08,
                max_speed_pct=20.0,
                max_accel_pct=15.0,
                max_command_delta_deg=0.03,
                tracker_max_age_ms=250,
                tracker_min_command_interval_ms=60,
                tracker_feedback_max_age_ms=150,
                tracker_require_feedback_after_command=True,
                target_deadband_deg=0.15,
                target_hold_band_deg=0.25,
                lowpass_alpha=0.20,
                target_arrival_tol_deg=1.0,
                disable_arrival_tolerance=False,
                tracker_pan_invert=False,
                tracker_tilt_invert=False,
                deadband_px=6.0,
                measurement_noise_px=8.0,
                q_stationary=0.8,
                q_velocity=4.0,
                q_acceleration=12.0,
                p_stay_stationary=0.92,
                p_stay_velocity=0.90,
                p_stay_acceleration=0.80,
            )
        )
        controller = TrackerController(cfg)
        controller.set_toggle_button_state(True)
        return controller

    def test_update_initializes_from_actual_feedback_and_limits_step(self) -> None:
        controller = self._controller()
        tracker_state = SimpleNamespace(
            stale=False,
            tracker_bb_w=10,
            tracker_bb_h=10,
            tracker_enable_mode=1,
            track_cam_id=3,
            tracker_pan_offset_deg=0.25,
            tracker_tilt_offset_deg=-0.25,
            pan_deg=None,
            tilt_deg=None,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_age_ms=20,
        )
        drive_cfg = SimpleNamespace(min_deg=-180.0, max_deg=180.0)

        cmd = controller.update(
            now_ms=1000,
            tracker_state=tracker_state,
            pan_actual_deg=5.0,
            tilt_actual_deg=-3.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )

        self.assertTrue(cmd.enabled)
        self.assertTrue(cmd.track_valid)
        self.assertAlmostEqual(float(cmd.pan_target_deg), 5.0175, places=6)
        self.assertAlmostEqual(float(cmd.tilt_target_deg), -3.0175, places=6)

    def test_update_uses_persistent_target_not_actual_plus_raw_each_cycle(self) -> None:
        controller = self._controller()
        drive_cfg = SimpleNamespace(min_deg=-180.0, max_deg=180.0)
        tracker_state = SimpleNamespace(
            stale=False,
            tracker_bb_w=10,
            tracker_bb_h=10,
            tracker_enable_mode=1,
            track_cam_id=3,
            tracker_pan_offset_deg=0.25,
            tracker_tilt_offset_deg=0.0,
            pan_deg=None,
            tilt_deg=None,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_age_ms=20,
        )

        first = controller.update(
            now_ms=1000,
            tracker_state=tracker_state,
            pan_actual_deg=5.0,
            tilt_actual_deg=0.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )
        second = controller.update(
            now_ms=1085,
            tracker_state=tracker_state,
            pan_actual_deg=5.0,
            tilt_actual_deg=0.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )

        self.assertGreater(float(second.pan_target_deg), float(first.pan_target_deg))
        self.assertLess(float(second.pan_target_deg), 5.25)

    def test_update_references_live_feedback_instead_of_integrating_away_from_actual(self) -> None:
        controller = self._controller()
        drive_cfg = SimpleNamespace(min_deg=-180.0, max_deg=180.0)
        tracker_state = SimpleNamespace(
            stale=False,
            tracker_bb_w=10,
            tracker_bb_h=10,
            tracker_enable_mode=1,
            track_cam_id=3,
            tracker_pan_offset_deg=0.25,
            tracker_tilt_offset_deg=0.0,
            pan_deg=None,
            tilt_deg=None,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_age_ms=20,
        )

        first = controller.update(
            now_ms=1000,
            tracker_state=tracker_state,
            pan_actual_deg=5.0,
            tilt_actual_deg=0.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )
        second = controller.update(
            now_ms=1085,
            tracker_state=tracker_state,
            pan_actual_deg=5.3,
            tilt_actual_deg=0.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )

        self.assertGreater(float(second.pan_target_deg), 5.3)
        self.assertLess(float(second.pan_target_deg), 5.4)
        self.assertGreater(float(second.pan_target_deg), float(first.pan_target_deg))

    def test_update_deadbands_small_errors(self) -> None:
        controller = self._controller()
        tracker_state = SimpleNamespace(
            stale=False,
            tracker_bb_w=10,
            tracker_bb_h=10,
            tracker_enable_mode=1,
            track_cam_id=3,
            tracker_pan_offset_deg=0.04,
            tracker_tilt_offset_deg=0.08,
            pan_deg=None,
            tilt_deg=None,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_age_ms=20,
        )
        drive_cfg = SimpleNamespace(min_deg=-180.0, max_deg=180.0)

        cmd = controller.update(
            now_ms=1000,
            tracker_state=tracker_state,
            pan_actual_deg=5.0,
            tilt_actual_deg=-3.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )

        self.assertAlmostEqual(float(cmd.pan_target_deg), 5.0, places=6)
        self.assertAlmostEqual(float(cmd.tilt_target_deg), -3.0, places=6)

    def test_sign_reversal_inside_hold_band_does_not_violently_reverse(self) -> None:
        controller = self._controller()
        drive_cfg = SimpleNamespace(min_deg=-180.0, max_deg=180.0)
        positive = SimpleNamespace(
            stale=False,
            tracker_bb_w=10,
            tracker_bb_h=10,
            tracker_enable_mode=1,
            track_cam_id=3,
            tracker_pan_offset_deg=0.25,
            tracker_tilt_offset_deg=0.0,
            pan_deg=None,
            tilt_deg=None,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_age_ms=20,
        )
        reversal = SimpleNamespace(
            stale=False,
            tracker_bb_w=10,
            tracker_bb_h=10,
            tracker_enable_mode=1,
            track_cam_id=3,
            tracker_pan_offset_deg=-0.18,
            tracker_tilt_offset_deg=0.0,
            pan_deg=None,
            tilt_deg=None,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_age_ms=20,
        )

        first = controller.update(
            now_ms=1000,
            tracker_state=positive,
            pan_actual_deg=0.0,
            tilt_actual_deg=0.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )
        second = controller.update(
            now_ms=1085,
            tracker_state=reversal,
            pan_actual_deg=0.0,
            tilt_actual_deg=0.0,
            pan_drive_cfg=drive_cfg,
            tilt_drive_cfg=drive_cfg,
        )

        self.assertGreaterEqual(float(second.pan_target_deg), 0.0)

    def test_track_loss_disables_tracker_until_button_is_pressed_again(self) -> None:
        controller = self._controller()

        lost_cmd = controller.update(
            now_ms=1000,
            tracker_state=SimpleNamespace(
                stale=True,
                tracker_bb_w=0,
                tracker_bb_h=0,
                tracker_enable_mode=0,
                tracker_valid=False,
                tracker_status="LOST",
                tracker_age_ms=999,
            ),
            pan_actual_deg=5.0,
            tilt_actual_deg=-3.0,
            pan_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
            tilt_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
        )

        self.assertFalse(controller.enabled)
        self.assertFalse(lost_cmd.enabled)
        self.assertEqual(lost_cmd.reason, "TRACK LOST")

    def test_shaping_sequence_stays_bounded(self) -> None:
        controller = self._controller()
        drive_cfg = SimpleNamespace(min_deg=-180.0, max_deg=180.0)
        targets = []
        values = [0.00, 0.04, 0.08, 0.20, 0.25, 0.10, -0.05, -0.18, -0.25, 0.00]
        now_ms = 1000
        prev = 0.0

        for value in values:
            cmd = controller.update(
                now_ms=now_ms,
                tracker_state=SimpleNamespace(
                    stale=False,
                    tracker_bb_w=10,
                    tracker_bb_h=10,
                    tracker_enable_mode=1,
                    track_cam_id=3,
                    tracker_pan_offset_deg=value,
                    tracker_tilt_offset_deg=0.0,
                    pan_deg=None,
                    tilt_deg=None,
                    tracker_valid=True,
                    tracker_status="TRACKING",
                    tracker_age_ms=20,
                ),
                pan_actual_deg=0.0,
                tilt_actual_deg=0.0,
                pan_drive_cfg=drive_cfg,
                tilt_drive_cfg=drive_cfg,
            )
            current = float(cmd.pan_target_deg)
            targets.append(current)
            self.assertLessEqual(abs(current - prev), 0.08 + 1e-9)
            prev = current
            now_ms += 85

        self.assertAlmostEqual(targets[0], 0.0, places=6)
        self.assertAlmostEqual(targets[1], 0.0, places=6)
        self.assertLess(abs(targets[6] - targets[5]), 0.03)

    def test_tracker_valid_false_prevents_command_generation(self) -> None:
        controller = self._controller()

        cmd = controller.update(
            now_ms=1000,
            tracker_state=SimpleNamespace(
                stale=False,
                tracker_bb_w=10,
                tracker_bb_h=10,
                tracker_enable_mode=1,
                tracker_pan_offset_deg=0.25,
                tracker_tilt_offset_deg=0.25,
                tracker_valid=False,
                tracker_status="TRACKING",
                tracker_age_ms=10,
            ),
            pan_actual_deg=1.0,
            tilt_actual_deg=2.0,
            pan_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
            tilt_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
        )

        self.assertFalse(cmd.track_valid)
        self.assertEqual(cmd.reason, "TRACK LOST")

    def test_tracker_status_lost_prevents_command_generation(self) -> None:
        controller = self._controller()

        cmd = controller.update(
            now_ms=1000,
            tracker_state=SimpleNamespace(
                stale=False,
                tracker_bb_w=10,
                tracker_bb_h=10,
                tracker_enable_mode=1,
                tracker_pan_offset_deg=0.25,
                tracker_tilt_offset_deg=0.25,
                tracker_valid=True,
                tracker_status="LOST",
                tracker_age_ms=10,
            ),
            pan_actual_deg=1.0,
            tilt_actual_deg=2.0,
            pan_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
            tilt_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
        )

        self.assertFalse(cmd.track_valid)
        self.assertEqual(cmd.reason, "TRACK LOST")

    def test_tracker_age_too_old_prevents_command_generation(self) -> None:
        controller = self._controller()

        cmd = controller.update(
            now_ms=1000,
            tracker_state=SimpleNamespace(
                stale=False,
                tracker_bb_w=10,
                tracker_bb_h=10,
                tracker_enable_mode=1,
                tracker_pan_offset_deg=0.25,
                tracker_tilt_offset_deg=0.25,
                tracker_valid=True,
                tracker_status="TRACKING",
                tracker_age_ms=999,
            ),
            pan_actual_deg=1.0,
            tilt_actual_deg=2.0,
            pan_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
            tilt_drive_cfg=SimpleNamespace(min_deg=-180.0, max_deg=180.0),
        )

        self.assertFalse(cmd.track_valid)
        self.assertEqual(cmd.reason, "TRACK LOST")


if __name__ == "__main__":
    unittest.main()
