from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import TrackingController, TrackingInputSample, MountAxisFeedback
from wcs_hmi.tracking.profiles import TrackingMode


def _mount(t: float) -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=t, stale=False)


def test_center_hold_blocked_in_static_acquire_and_dynamic() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    controller = TrackingController(cfg)
    acquire = controller.update(
        now_sec=0.02,
        sample=TrackingInputSample(timestamp_sec=0.02, pan_camera_error_deg=5.0, tilt_camera_error_deg=0.0, target_valid=True, tracker_confidence=1.0),
        pan_mount=_mount(0.02),
        tilt_mount=_mount(0.02),
    )
    assert acquire.mode == TrackingMode.STATIC_ACQUIRE
    assert not acquire.center_hold_allowed

    dynamic = controller.update(
        now_sec=0.04,
        sample=TrackingInputSample(timestamp_sec=0.04, pan_camera_error_deg=0.5, tilt_camera_error_deg=0.0, target_valid=True, tracker_confidence=1.0),
        pan_mount=MountAxisFeedback(angle_deg=0.0, rate_deg_s=5.0, timestamp_sec=0.04, stale=False),
        tilt_mount=_mount(0.04),
    )
    assert dynamic.mode == TrackingMode.DYNAMIC_0_7
    assert not dynamic.center_hold_allowed

