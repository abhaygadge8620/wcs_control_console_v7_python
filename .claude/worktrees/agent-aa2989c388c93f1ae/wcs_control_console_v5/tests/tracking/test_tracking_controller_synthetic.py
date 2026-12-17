import unittest

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample


class TrackingControllerSyntheticTests(unittest.TestCase):
    def _mount(self, angle: float, rate: float, t: float) -> MountAxisFeedback:
        return MountAxisFeedback(angle_deg=angle, rate_deg_s=rate, timestamp_sec=t, stale=False)

    def _sample(self, t: float, pan_error: float, tilt_error: float, valid: bool = True, confidence: float = 1.0) -> TrackingInputSample:
        return TrackingInputSample(
            timestamp_sec=t,
            pan_camera_error_deg=pan_error,
            tilt_camera_error_deg=tilt_error,
            target_valid=valid,
            tracker_confidence=confidence,
        )

    def test_los_measured_uses_mount_feedback_plus_camera_error(self) -> None:
        cfg = AppConfig()
        controller = TrackingController(cfg)

        result = controller.update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=2.0, tilt_error=-1.5),
            pan_mount=self._mount(angle=10.0, rate=4.0, t=1.0),
            tilt_mount=self._mount(angle=5.0, rate=-2.0, t=1.0),
        )

        self.assertAlmostEqual(result.pan.los_measured_deg, 12.0, places=6)
        self.assertAlmostEqual(result.tilt.los_measured_deg, 3.5, places=6)

    def test_zero_camera_error_still_tracks_mount_motion_in_estimator_prediction(self) -> None:
        cfg = AppConfig()
        controller = TrackingController(cfg)

        first = controller.update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=0.0, tilt_error=0.0),
            pan_mount=self._mount(angle=10.0, rate=40.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )
        second = controller.update(
            now_sec=1.1,
            sample=self._sample(1.1, pan_error=0.0, tilt_error=0.0),
            pan_mount=self._mount(angle=14.0, rate=40.0, t=1.1),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.1),
        )

        self.assertGreater(second.pan.estimated.rate_deg_s, 0.0)
        self.assertGreater(second.pan.predicted_angle_deg, second.pan.estimated.angle_deg)
        self.assertTrue(first.track_valid)
        self.assertTrue(second.track_valid)

    def test_temporary_target_loss_predicts_then_holds(self) -> None:
        cfg = AppConfig()
        cfg.tracking_loss.prediction_hold_time_sec = 0.5
        controller = TrackingController(cfg)

        controller.update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=1.0, tilt_error=0.0),
            pan_mount=self._mount(angle=10.0, rate=5.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )
        lost = controller.update(
            now_sec=1.2,
            sample=self._sample(1.0, pan_error=1.0, tilt_error=0.0, valid=False, confidence=0.0),
            pan_mount=self._mount(angle=11.0, rate=5.0, t=1.2),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.2),
        )

        self.assertTrue(lost.hold_only)
        self.assertEqual(lost.pan.target_loss_state, "PREDICT_HOLD")

    def test_stale_mount_feedback_blocks_tracking(self) -> None:
        cfg = AppConfig()
        cfg.tracking_input.stale_feedback_timeout_sec = 0.1
        controller = TrackingController(cfg)

        result = controller.update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=1.0, tilt_error=0.0),
            pan_mount=self._mount(angle=10.0, rate=0.0, t=0.7),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )

        self.assertFalse(result.track_valid)
        self.assertTrue(result.pan.stale_mount_feedback)

    def test_following_error_is_clamped_near_actual_feedback(self) -> None:
        cfg = AppConfig()
        cfg.tracking_trajectory.max_following_error_deg = 0.5
        controller = TrackingController(cfg)

        result = controller.update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=20.0, tilt_error=0.0),
            pan_mount=self._mount(angle=10.0, rate=0.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )

        self.assertLessEqual(abs(result.pan.following_error_deg), 0.5 + 1e-6)

    def test_legacy_profile_settings_do_not_change_new_controller_output(self) -> None:
        base_cfg = AppConfig()
        legacy_cfg = AppConfig()
        legacy_cfg.tracker_profile_selection.mode = "manual"
        legacy_cfg.tracker_profile_selection.manual_profile = "very_fast"
        legacy_cfg.tracker_profiles.very_fast.drive_pan_velocity = 99.0
        legacy_cfg.tracker_profiles.very_fast.tracker_control.ff_gain_pan = 9.0

        base = TrackingController(base_cfg).update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=2.0, tilt_error=0.0),
            pan_mount=self._mount(angle=10.0, rate=1.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )
        legacy = TrackingController(legacy_cfg).update(
            now_sec=1.0,
            sample=self._sample(1.0, pan_error=2.0, tilt_error=0.0),
            pan_mount=self._mount(angle=10.0, rate=1.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )

        self.assertAlmostEqual(base.pan.trajectory.command_position_deg, legacy.pan.trajectory.command_position_deg, places=6)
        self.assertAlmostEqual(base.pan.control.commanded_rate_deg_s, legacy.pan.control.commanded_rate_deg_s, places=6)


if __name__ == "__main__":
    unittest.main()
