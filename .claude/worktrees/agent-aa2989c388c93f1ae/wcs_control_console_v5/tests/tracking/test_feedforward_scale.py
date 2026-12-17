from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import TrackingController, TrackingInputSample, MountAxisFeedback


def test_feedforward_scale_allows_zero() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    cfg.tracking_profile_static_acquire.ff_rate_scale_pan = 0.0
    controller = TrackingController(cfg)
    mount = MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.02, stale=False)
    result = controller.update(
        now_sec=0.02,
        sample=TrackingInputSample(timestamp_sec=0.02, pan_camera_error_deg=5.0, tilt_camera_error_deg=0.0, target_valid=True, tracker_confidence=1.0),
        pan_mount=mount,
        tilt_mount=mount,
    )
    assert result.pan.scheduled is not None
    assert result.pan.scheduled.ff_rate_scale == 0.0

