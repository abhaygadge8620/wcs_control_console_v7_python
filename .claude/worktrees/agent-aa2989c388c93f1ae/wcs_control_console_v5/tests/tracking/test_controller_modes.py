from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import TrackingController, TrackingInputSample, MountAxisFeedback
from wcs_hmi.tracking.profiles import TrackingMode


def _mount(angle: float, rate: float, t: float) -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=angle, rate_deg_s=rate, timestamp_sec=t, stale=False)


def test_controller_modes_and_vector_scaling() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    controller = TrackingController(cfg)
    acquire = controller.update(
        now_sec=0.02,
        sample=TrackingInputSample(timestamp_sec=0.02, pan_camera_error_deg=-33.0, tilt_camera_error_deg=12.0, target_valid=True, tracker_confidence=1.0),
        pan_mount=_mount(0.0, 0.0, 0.02),
        tilt_mount=_mount(0.0, 0.0, 0.02),
    )
    assert acquire.mode == TrackingMode.STATIC_ACQUIRE
    assert acquire.synchronized_dispatch
    assert acquire.pan.scheduled is not None
    assert acquire.pan.scheduled.ff_rate_scale <= 0.02

    dynamic = controller.update(
        now_sec=0.04,
        sample=TrackingInputSample(timestamp_sec=0.04, pan_camera_error_deg=1.0, tilt_camera_error_deg=0.0, target_valid=True, tracker_confidence=1.0),
        pan_mount=_mount(0.0, 7.0, 0.04),
        tilt_mount=_mount(0.0, 0.0, 0.04),
    )
    assert dynamic.mode == TrackingMode.DYNAMIC_0_7
    assert not dynamic.center_hold_allowed

