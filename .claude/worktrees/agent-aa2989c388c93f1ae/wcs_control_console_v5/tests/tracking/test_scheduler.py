import math

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import TrackingController
from wcs_hmi.tracking.profiles import TrackingMode, TrackingProfile, blend_profiles
from wcs_hmi.tracking.scheduler import TrackingScheduler
from wcs_hmi.tracking.types import MountAxisFeedback, TargetLOSState, TrackingInputSample


def _sample(pan_error: float, tilt_error: float) -> TrackingInputSample:
    return TrackingInputSample(
        timestamp_sec=0.1,
        pan_camera_error_deg=pan_error,
        tilt_camera_error_deg=tilt_error,
        target_valid=True,
        tracker_confidence=1.0,
    )


def _mount() -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.1, stale=False)


def _state(rate: float = 0.0, accel: float = 0.0) -> TargetLOSState:
    return TargetLOSState(angle_deg=0.0, rate_deg_s=rate, accel_deg_s2=accel, timestamp_sec=0.1, valid=True)


def test_scheduler_classification_and_high_speed_gate() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)

    acquire = scheduler.update(
        now_sec=0.1,
        sample=_sample(30.0, 0.0),
        pan_state=_state(0.1),
        tilt_state=_state(0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert acquire.mode == TrackingMode.STATIC_ACQUIRE

    dynamic = scheduler.update(
        now_sec=0.2,
        sample=_sample(1.0, 0.0),
        pan_state=_state(12.0),
        tilt_state=_state(0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert dynamic.mode == TrackingMode.DYNAMIC_7_15

    limited = scheduler.update(
        now_sec=0.3,
        sample=_sample(1.0, 0.0),
        pan_state=_state(30.0),
        tilt_state=_state(0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert limited.mode == TrackingMode.SAFE_LIMITED_TRACK
    assert "disabled" in limited.reason

    cfg.tracking_scheduler.high_speed_enabled = True
    scheduler = TrackingScheduler(cfg)
    fast = scheduler.update(
        now_sec=0.4,
        sample=_sample(1.0, 0.0),
        pan_state=_state(30.0),
        tilt_state=_state(0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert fast.mode == TrackingMode.DYNAMIC_15_40


def test_scheduler_vector_scaling() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)
    result = scheduler.update(
        now_sec=0.1,
        sample=_sample(-33.0, 12.0),
        pan_state=_state(),
        tilt_state=_state(),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert math.isclose(result.vector_error_deg, math.hypot(33.0, 12.0), rel_tol=1e-6)
    assert math.isclose(result.pan_vector_scale, abs(-33.0) / math.hypot(33.0, 12.0), rel_tol=1e-6)
    assert math.isclose(result.tilt_vector_scale, abs(12.0) / math.hypot(33.0, 12.0), rel_tol=1e-6)


def test_profile_blending_numeric_fields() -> None:
    cfg = AppConfig()
    previous = cfg.tracking_profile_dynamic_0_7.to_tracking_profile("previous", TrackingMode.DYNAMIC_0_7)
    target = cfg.tracking_profile_static_acquire.to_tracking_profile("target", TrackingMode.STATIC_ACQUIRE)
    blended = blend_profiles(previous, target, 0.05)
    assert blended.name == target.name
    assert math.isclose(blended.kp_pan, 0.22 + ((1.5 - 0.22) * 0.05), rel_tol=1e-6)
    assert blended.synchronized_dispatch == target.synchronized_dispatch


def test_small_opposite_acceleration_does_not_cause_reversal_curved() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)

    result = scheduler.update(
        now_sec=0.1,
        sample=_sample(0.5, 0.0),
        pan_state=_state(5.0, -0.5),
        tilt_state=_state(),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )

    assert result.mode != TrackingMode.REVERSAL_CURVED


def test_meaningful_opposite_acceleration_causes_reversal_curved() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)

    result = scheduler.update(
        now_sec=0.1,
        sample=_sample(0.5, 0.0),
        pan_state=_state(5.0, -3.0),
        tilt_state=_state(),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )

    assert result.mode == TrackingMode.REVERSAL_CURVED


def test_vector_scaling_uses_blended_active_profile_values() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    cfg.tracking_scheduler.blend_time_sec = 1.0
    controller = TrackingController(cfg)

    controller.update(
        now_sec=0.1,
        sample=_sample(0.5, 0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
    )
    blended = controller.update(
        now_sec=0.2,
        sample=_sample(20.0, 0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
    )

    scheduled = blended.scheduler.scheduler_state
    pan_limits = controller._vector_scaled_limits(
        axis="PAN",
        camera_error_deg=20.0,
        limits=scheduled.pan_trajectory_limits,
        scheduled=scheduled,
    )

    expected_rate = min(
        scheduled.max_vector_rate_deg_s * scheduled.pan_vector_scale,
        scheduled.pan_trajectory_limits.max_rate_deg_s,
    )
    assert scheduled.active_profile_name == "static_acquire"
    assert scheduled.max_vector_rate_deg_s < cfg.tracking_profile_static_acquire.max_vector_rate_deg_s
    assert math.isclose(pan_limits.max_rate_deg_s, expected_rate, rel_tol=1e-6)
    assert not math.isclose(
        pan_limits.max_rate_deg_s,
        min(
            cfg.tracking_profile_static_acquire.max_vector_rate_deg_s * scheduled.pan_vector_scale,
            scheduled.pan_trajectory_limits.max_rate_deg_s,
        ),
        rel_tol=1e-6,
    )
