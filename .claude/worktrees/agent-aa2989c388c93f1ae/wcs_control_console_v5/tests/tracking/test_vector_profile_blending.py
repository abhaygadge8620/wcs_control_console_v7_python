import math

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import TrackingController
from wcs_hmi.tracking.scheduler import TrackingScheduler
from wcs_hmi.tracking.types import MountAxisFeedback, TargetLOSState, TrackingInputSample


def _mount(t: float = 0.1) -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=t, stale=False)


def _state(rate: float = 0.0, accel: float = 0.0, t: float = 0.1) -> TargetLOSState:
    return TargetLOSState(angle_deg=0.0, rate_deg_s=rate, accel_deg_s2=accel, timestamp_sec=t, valid=True)


def _sample(t: float, pan_error: float, tilt_error: float) -> TrackingInputSample:
    return TrackingInputSample(timestamp_sec=t, pan_camera_error_deg=pan_error, tilt_camera_error_deg=tilt_error, target_valid=True, tracker_confidence=1.0)


def test_vector_scale_ratios() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)
    result = scheduler.update(
        now_sec=0.1,
        sample=_sample(0.1, -33.0, 12.0),
        pan_state=_state(),
        tilt_state=_state(),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert math.isclose(result.pan_vector_scale, abs(-33.0) / math.hypot(33.0, 12.0), rel_tol=1e-2)
    assert math.isclose(result.tilt_vector_scale, abs(12.0) / math.hypot(33.0, 12.0), rel_tol=1e-2)


def test_single_axis_participation() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)
    result = scheduler.update(
        now_sec=0.1,
        sample=_sample(0.1, 20.0, 0.0),
        pan_state=_state(),
        tilt_state=_state(),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert result.pan_participates is True
    assert result.tilt_participates is False


def test_small_axis_error_does_not_participate() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    scheduler = TrackingScheduler(cfg)
    result = scheduler.update(
        now_sec=0.1,
        sample=_sample(0.1, 0.02, 10.0),
        pan_state=_state(),
        tilt_state=_state(),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert result.pan_participates is False
    assert result.tilt_participates is True


def test_active_blended_vector_rate_is_used() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    cfg.tracking_scheduler.blend_time_sec = 0.2
    controller = TrackingController(cfg)

    controller.update(
        now_sec=0.0,
        sample=_sample(0.0, 0.5, 0.0),
        pan_mount=_mount(0.0),
        tilt_mount=_mount(0.0),
    )
    result = controller.update(
        now_sec=0.4,
        sample=_sample(0.4, 20.0, 0.0),
        pan_mount=_mount(0.4),
        tilt_mount=_mount(0.4),
    )
    scheduled = result.scheduler.scheduler_state
    limits = controller._vector_scaled_limits(
        axis="PAN",
        camera_error_deg=20.0,
        limits=scheduled.pan_trajectory_limits,
        scheduled=scheduled,
    )
    assert math.isclose(
        limits.max_rate_deg_s,
        min(scheduled.pan_trajectory_limits.max_rate_deg_s, scheduled.max_vector_rate_deg_s * scheduled.pan_vector_scale),
        rel_tol=1e-6,
    )
