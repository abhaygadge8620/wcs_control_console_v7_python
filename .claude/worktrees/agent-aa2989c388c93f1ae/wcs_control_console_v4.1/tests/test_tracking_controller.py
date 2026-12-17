import unittest

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample


class TrackingScenarioTests(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = AppConfig()
        self.controller = TrackingController(self.cfg)

    def _sample(self, t: float, pan_los: float, pan_mount: float, valid: bool = True, confidence: float = 1.0) -> TrackingInputSample:
        return TrackingInputSample(
            timestamp_sec=t,
            pan_camera_error_deg=pan_los - pan_mount,
            tilt_camera_error_deg=0.0,
            target_valid=valid,
            tracker_confidence=confidence,
        )

    def _mount(self, angle: float, rate: float, t: float) -> MountAxisFeedback:
        return MountAxisFeedback(angle_deg=angle, rate_deg_s=rate, timestamp_sec=t, stale=False)

    def _run_pan_ramp(self, rate_deg_s: float, duration_sec: float = 1.0):
        pan_cmd = 0.0
        last_result = None
        for i in range(1, int(duration_sec / 0.1) + 1):
            t = i * 0.1
            los = rate_deg_s * t
            mount = self._mount(angle=pan_cmd, rate=rate_deg_s if i > 1 else 0.0, t=t)
            last_result = self.controller.update(
                now_sec=t,
                sample=self._sample(t, pan_los=los, pan_mount=pan_cmd),
                pan_mount=mount,
                tilt_mount=self._mount(angle=0.0, rate=0.0, t=t),
            )
            pan_cmd = last_result.pan.trajectory.command_position_deg
        return last_result

    def test_static_los(self) -> None:
        result = self._run_pan_ramp(0.0)
        self.assertAlmostEqual(result.pan.trajectory.command_position_deg, 0.0, places=3)

    def test_slow_medium_fast_ramps(self) -> None:
        self.cfg.tracking_input.max_usable_camera_error_deg = 180.0
        self.controller = TrackingController(self.cfg)
        for rate in (1.0, 5.0, 10.0, 20.0, 40.0):
            with self.subTest(rate=rate):
                result = self._run_pan_ramp(rate)
                self.assertTrue(result.track_valid)
                self.assertLessEqual(
                    abs(result.pan.following_error_deg),
                    self.cfg.tracking_trajectory.max_following_error_deg + 1e-6,
                )

    def test_target_reversal(self) -> None:
        forward = self._run_pan_ramp(10.0, duration_sec=0.5)
        forward_cmd = forward.pan.trajectory.command_position_deg
        reverse_result = self.controller.update(
            now_sec=0.6,
            sample=self._sample(0.6, pan_los=4.0, pan_mount=forward_cmd),
            pan_mount=self._mount(angle=forward_cmd, rate=-10.0, t=0.6),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=0.6),
        )
        self.assertLess(reverse_result.pan.control.predicted_error_deg, 10.0)

    def test_noisy_measurement_and_delayed_timestamp(self) -> None:
        result = self.controller.update(
            now_sec=1.0,
            sample=TrackingInputSample(
                timestamp_sec=0.95,
                pan_camera_error_deg=1.2,
                tilt_camera_error_deg=0.0,
                target_valid=True,
                tracker_confidence=0.9,
            ),
            pan_mount=self._mount(angle=10.0, rate=2.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )
        self.assertTrue(result.track_valid)

    def test_stale_tracker_input(self) -> None:
        self.cfg.tracking_input.stale_tracker_timeout_sec = 0.05
        controller = TrackingController(self.cfg)
        result = controller.update(
            now_sec=1.0,
            sample=TrackingInputSample(
                timestamp_sec=0.8,
                pan_camera_error_deg=1.0,
                tilt_camera_error_deg=0.0,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=10.0, rate=0.0, t=1.0),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=1.0),
        )
        self.assertFalse(result.track_valid)
        self.assertTrue(result.pan.stale_tracker_input)

    def test_estimator_reanchors_and_stays_bounded_during_track_slew(self) -> None:
        result = None
        mount_angle = 0.0
        for i in range(1, 31):
            t = i * 0.02
            mount_angle += 0.35
            mount_rate = 15.0
            result = self.controller.update(
                now_sec=t,
                sample=TrackingInputSample(
                    timestamp_sec=t,
                    pan_camera_error_deg=-5.0,
                    tilt_camera_error_deg=-5.0,
                    target_valid=True,
                    tracker_confidence=1.0,
                ),
                pan_mount=self._mount(angle=mount_angle, rate=mount_rate, t=t),
                tilt_mount=self._mount(angle=20.0 + mount_angle, rate=mount_rate, t=t),
            )
        self.assertIsNotNone(result)
        self.assertLess(abs(result.pan.estimated.angle_deg), 100.0)
        self.assertLess(abs(result.tilt.estimated.angle_deg), 100.0)
        self.assertLessEqual(
            abs(result.pan.following_error_deg),
            self.cfg.tracking_trajectory.max_following_error_deg + 1e-6,
        )

    def test_large_valid_error_does_not_force_hold_only(self) -> None:
        self.cfg.tracking_input.max_usable_camera_error_deg = 45.0
        self.controller = TrackingController(self.cfg)
        result = None
        mount_angle = 0.0
        for i in range(1, 10):
            t = i * 0.02
            mount_angle += 0.30
            result = self.controller.update(
                now_sec=t,
                sample=TrackingInputSample(
                    timestamp_sec=t,
                    pan_camera_error_deg=30.0,
                    tilt_camera_error_deg=0.0,
                    target_valid=True,
                    tracker_confidence=1.0,
                ),
                pan_mount=self._mount(angle=mount_angle, rate=6.0, t=t),
                tilt_mount=self._mount(angle=0.0, rate=0.0, t=t),
            )
        self.assertIsNotNone(result)
        self.assertTrue(result.track_valid)
        self.assertFalse(result.hold_only)
        self.assertGreater(result.pan.trajectory.command_velocity_deg_s, 0.0)
        self.assertNotEqual(result.pan.target_loss_state, "DIVERGING")

    def test_large_error_guard_blocks_wild_tracking(self) -> None:
        self.cfg.tracking_input.max_usable_camera_error_deg = 12.0
        self.controller = TrackingController(self.cfg)
        result = self.controller.update(
            now_sec=0.02,
            sample=TrackingInputSample(
                timestamp_sec=0.02,
                pan_camera_error_deg=18.0,
                tilt_camera_error_deg=25.0,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.02),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=0.02),
        )
        self.assertFalse(result.track_valid)
        self.assertEqual(result.reason, "TRACK ERROR TOO LARGE")

    def test_small_closing_error_reduces_prediction_lead(self) -> None:
        self.cfg.tracking_latency.upstream_tracker_latency_sec = 0.03
        self.cfg.tracking_latency.processing_latency_sec = 0.007
        self.cfg.tracking_latency.tracker_filter_latency_sec = 0.005
        self.cfg.tracking_latency.command_transport_latency_sec = 0.008
        self.cfg.tracking_latency.drive_response_latency_sec = 0.01
        self.cfg.tracking_latency.min_lead_scale = 0.45
        self.cfg.tracking_latency.full_lead_error_deg = 1.5
        self.cfg.tracking_latency.closing_lead_scale = 0.65
        self.controller = TrackingController(self.cfg)

        result = None
        for i, err in enumerate((2.0, 1.0, 0.5), start=1):
            t = i * 0.1
            result = self.controller.update(
                now_sec=t,
                sample=TrackingInputSample(
                    timestamp_sec=t,
                    pan_camera_error_deg=err,
                    tilt_camera_error_deg=0.0,
                    target_valid=True,
                    tracker_confidence=1.0,
                ),
                pan_mount=self._mount(angle=10.0, rate=-2.0, t=t),
                tilt_mount=self._mount(angle=0.0, rate=0.0, t=t),
            )
        self.assertIsNotNone(result)
        self.assertLess(result.pan.control.predicted_error_deg, 1.0)
        self.assertLess(result.pan.trajectory.timestamp_sec, 1e9)  # smoke: trajectory updated
        self.assertLess(result.pan.predicted_angle_deg - result.pan.estimated.angle_deg, 0.06 * 2.5)

    def test_pan_stays_quiet_during_tilt_only_tracking_near_center(self) -> None:
        self.cfg.tracker_control.deadband_pan_deg = 0.10
        self.cfg.tracker_control.release_deadband_pan_deg = 0.14
        self.controller = TrackingController(self.cfg)

        result = None
        for i in range(1, 16):
            t = i * 0.05
            tilt_err = -1.5 + (0.1 * i)
            result = self.controller.update(
                now_sec=t,
                sample=TrackingInputSample(
                    timestamp_sec=t,
                    pan_camera_error_deg=0.002,
                    tilt_camera_error_deg=tilt_err,
                    target_valid=True,
                    tracker_confidence=1.0,
                ),
                pan_mount=self._mount(angle=-5.01, rate=0.0, t=t),
                tilt_mount=self._mount(angle=8.7, rate=0.0, t=t),
            )
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result.pan.control.commanded_rate_deg_s, 0.0, places=6)
        self.assertLess(abs(result.pan.following_error_deg), 0.1)

    def test_tilt_feedforward_is_damped_during_closing_reversal(self) -> None:
        self.cfg.tracking_outer_loop.ff_rate_scale_tilt = 0.8
        self.cfg.tracking_outer_loop.closing_ff_rate_scale = 0.7
        self.cfg.tracking_outer_loop.reversal_ff_rate_scale = 0.6
        self.controller = TrackingController(self.cfg)

        result = self.controller.update(
            now_sec=0.1,
            sample=TrackingInputSample(
                timestamp_sec=0.1,
                pan_camera_error_deg=0.0,
                tilt_camera_error_deg=0.8,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.1),
            tilt_mount=self._mount(angle=5.0, rate=0.0, t=0.1),
        )
        result = self.controller.update(
            now_sec=0.2,
            sample=TrackingInputSample(
                timestamp_sec=0.2,
                pan_camera_error_deg=0.0,
                tilt_camera_error_deg=0.4,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.2),
            tilt_mount=self._mount(angle=5.0, rate=0.0, t=0.2),
        )
        self.assertIsNotNone(result)
        self.assertLess(abs(result.tilt.control.commanded_rate_deg_s), 1.0)

    def test_center_hold_reanchors_axis_to_mount(self) -> None:
        self.cfg.tracker_control.deadband_pan_deg = 0.10
        self.cfg.tracker_control.release_deadband_pan_deg = 0.14
        self.controller = TrackingController(self.cfg)

        moving = self.controller.update(
            now_sec=0.1,
            sample=TrackingInputSample(
                timestamp_sec=0.1,
                pan_camera_error_deg=1.0,
                tilt_camera_error_deg=0.0,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.1),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=0.1),
        )
        held = self.controller.update(
            now_sec=0.2,
            sample=TrackingInputSample(
                timestamp_sec=0.2,
                pan_camera_error_deg=0.01,
                tilt_camera_error_deg=0.0,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.2),
            tilt_mount=self._mount(angle=0.0, rate=0.0, t=0.2),
        )
        self.assertGreater(abs(moving.pan.following_error_deg), 0.0)
        self.assertAlmostEqual(held.pan.trajectory.command_position_deg, 0.0, places=6)
        self.assertAlmostEqual(held.pan.trajectory.command_velocity_deg_s, 0.0, places=6)

    def test_tilt_center_hold_captures_small_vertical_error_during_horizontal_motion(self) -> None:
        self.cfg.tracker_control.deadband_tilt_deg = 0.254
        self.cfg.tracker_control.release_deadband_tilt_deg = 0.393
        self.controller = TrackingController(self.cfg)

        # Seed a residual tilt command state from prior motion.
        seeded = self.controller.update(
            now_sec=0.1,
            sample=TrackingInputSample(
                timestamp_sec=0.1,
                pan_camera_error_deg=1.0,
                tilt_camera_error_deg=-1.2,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.1),
            tilt_mount=self._mount(angle=2.29, rate=0.0, t=0.1),
        )
        held = self.controller.update(
            now_sec=0.2,
            sample=TrackingInputSample(
                timestamp_sec=0.2,
                pan_camera_error_deg=1.2,
                tilt_camera_error_deg=-0.35,
                target_valid=True,
                tracker_confidence=1.0,
            ),
            pan_mount=self._mount(angle=0.0, rate=0.0, t=0.2),
            tilt_mount=self._mount(angle=2.29, rate=0.0, t=0.2),
        )
        self.assertGreater(abs(seeded.tilt.following_error_deg), 0.0)
        self.assertAlmostEqual(held.tilt.trajectory.command_position_deg, 2.29, places=6)
        self.assertAlmostEqual(held.tilt.trajectory.command_velocity_deg_s, 0.0, places=6)

    def test_friction_bias_ramps_in_below_full_threshold(self) -> None:
        self.cfg.tracking_friction.enable_friction_compensation = True
        self.cfg.tracking_friction.pan_friction_rate_bias_deg_s = 0.4
        self.cfg.tracking_friction.friction_enable_threshold_deg_s = 0.6
        self.cfg.tracking_friction.friction_hysteresis_deg_s = 0.2
        self.controller = TrackingController(self.cfg)

        bias = self.controller._friction_bias(
            "PAN",
            "TRACKING",
            1.0,
            False,
            self._mount(angle=1.0, rate=0.0, t=0.1),
            1.5,
            0.5,
        )
        self.assertAlmostEqual(bias, 0.2, places=6)

    def test_friction_bias_uses_error_direction_when_predicted_rate_is_zero(self) -> None:
        self.cfg.tracking_friction.enable_friction_compensation = True
        self.cfg.tracking_friction.pan_friction_rate_bias_deg_s = 0.3
        self.cfg.tracking_friction.friction_enable_threshold_deg_s = 0.0
        self.cfg.tracking_friction.friction_hysteresis_deg_s = 0.0
        self.controller = TrackingController(self.cfg)

        positive_bias = self.controller._friction_bias(
            "PAN",
            "TRACKING",
            1.0,
            False,
            self._mount(angle=1.0, rate=0.0, t=0.1),
            1.2,
            0.0,
        )
        negative_bias = self.controller._friction_bias(
            "PAN",
            "TRACKING",
            1.0,
            False,
            self._mount(angle=1.0, rate=0.0, t=0.1),
            0.8,
            0.0,
        )
        self.assertAlmostEqual(positive_bias, 0.3, places=6)
        self.assertAlmostEqual(negative_bias, -0.3, places=6)


if __name__ == "__main__":
    unittest.main()
