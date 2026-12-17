from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.profiles import TrackingMode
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


def _update(cfg: AppConfig, *, pan_error: float, tilt_error: float, pan_rate: float, pan_accel: float, tilt_rate: float = 0.0, tilt_accel: float = 0.0):
    scheduler = TrackingScheduler(cfg)
    return scheduler.update(
        now_sec=0.1,
        sample=_sample(pan_error, tilt_error),
        pan_state=_state(pan_rate, pan_accel),
        tilt_state=_state(tilt_rate, tilt_accel),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )


def test_scheduler_thresholds() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True

    assert _update(cfg, pan_error=0.5, tilt_error=0.0, pan_rate=5.0, pan_accel=-0.1).mode != TrackingMode.REVERSAL_CURVED
    assert _update(cfg, pan_error=0.5, tilt_error=0.0, pan_rate=5.0, pan_accel=-5.0).mode == TrackingMode.REVERSAL_CURVED
    assert _update(cfg, pan_error=0.5, tilt_error=0.0, pan_rate=0.1, pan_accel=10.0).mode != TrackingMode.REVERSAL_CURVED
    assert _update(cfg, pan_error=0.2, tilt_error=0.0, pan_rate=0.2, pan_accel=10.0).mode != TrackingMode.REVERSAL_CURVED
    assert _update(cfg, pan_error=0.5, tilt_error=0.5, pan_rate=5.0, pan_accel=10.0, tilt_rate=0.0, tilt_accel=0.0).mode in {
        TrackingMode.REVERSAL_CURVED,
        TrackingMode.DYNAMIC_0_7,
    }
    assert _update(cfg, pan_error=10.0, tilt_error=0.0, pan_rate=0.1, pan_accel=10.0).mode == TrackingMode.STATIC_ACQUIRE
    assert _update(cfg, pan_error=1.0, tilt_error=0.0, pan_rate=30.0, pan_accel=1.0).mode != TrackingMode.DYNAMIC_15_40

    cfg.tracking_scheduler.high_speed_enabled = True
    cfg.tracking_profile_dynamic_15_40.enabled = True
    assert _update(cfg, pan_error=1.0, tilt_error=0.0, pan_rate=30.0, pan_accel=1.0).mode == TrackingMode.DYNAMIC_15_40
