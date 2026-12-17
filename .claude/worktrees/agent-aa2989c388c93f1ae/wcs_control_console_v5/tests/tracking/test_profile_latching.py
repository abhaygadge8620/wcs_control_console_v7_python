from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.scheduler import TrackingScheduler
from wcs_hmi.tracking.types import MountAxisFeedback, TargetLOSState, TrackingInputSample


def _mount() -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.0, stale=False)


def _state(rate: float = 0.0, accel: float = 0.0, t: float = 0.0) -> TargetLOSState:
    return TargetLOSState(angle_deg=0.0, rate_deg_s=rate, accel_deg_s2=accel, timestamp_sec=t, valid=True)


def _sample(t: float, pan_error: float, tilt_error: float) -> TrackingInputSample:
    return TrackingInputSample(
        timestamp_sec=t,
        pan_camera_error_deg=pan_error,
        tilt_camera_error_deg=tilt_error,
        target_valid=True,
        tracker_confidence=1.0,
    )


def test_boolean_latching_waits_for_dwell() -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    cfg.tracking_scheduler.blend_time_sec = 0.2
    scheduler = TrackingScheduler(cfg)

    acquire = scheduler.update(
        now_sec=0.0,
        sample=_sample(0.0, 10.0, 0.0),
        pan_state=_state(t=0.0),
        tilt_state=_state(t=0.0),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert acquire.center_hold_allowed is False

    settle_request = scheduler.update(
        now_sec=0.05,
        sample=_sample(0.05, 0.5, 0.0),
        pan_state=_state(t=0.05),
        tilt_state=_state(t=0.05),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert settle_request.target_profile_name == "static_settle"
    assert settle_request.center_hold_allowed is False

    settled = scheduler.update(
        now_sec=0.30,
        sample=_sample(0.30, 0.5, 0.0),
        pan_state=_state(t=0.30),
        tilt_state=_state(t=0.30),
        pan_mount=_mount(),
        tilt_mount=_mount(),
        tracking_valid=True,
        tracker_hold=False,
        diverging=False,
        manual_override=False,
    )
    assert settled.center_hold_allowed is True
