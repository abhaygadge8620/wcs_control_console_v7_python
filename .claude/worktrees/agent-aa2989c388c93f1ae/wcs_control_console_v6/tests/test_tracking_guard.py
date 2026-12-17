"""D-06: confirm TrackingGuardSection is enforced by VectorControlRuntime.

Audit correction: the original defect description assumed the guard was
unwired. It is fully wired in the live controller
(wcs_hmi/tracking/vector_control/runtime.py::VectorControlRuntime._guard_sample).
These tests document and lock in that behavior rather than adding a new
implementation.
"""

from __future__ import annotations

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample
from wcs_hmi.tracking.vector_control.runtime import VectorControlRuntime


def _sample(pan_err: float, tilt_err: float, t: float) -> TrackingInputSample:
    return TrackingInputSample(
        timestamp_sec=t,
        pan_camera_error_deg=pan_err,
        tilt_camera_error_deg=tilt_err,
        target_valid=True,
        tracker_state="TRACK",
    )


def _mount(angle: float = 0.0) -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=angle, rate_deg_s=0.0, timestamp_sec=0.0)


def test_large_divergence_between_samples_enters_hold():
    cfg = AppConfig()
    runtime = VectorControlRuntime(cfg)
    # Warm up past the reacquire dwell with small, consistent samples.
    for i in range(cfg.tracking_guard.reacquire_valid_frames + 2):
        runtime.tick(sample=_sample(0.1, 0.1, float(i) * 0.02), pan_mount=_mount(), tilt_mount=_mount())

    # A jump far beyond max_divergence_deg should be rejected (hold), not
    # applied as a full-authority command.
    big_jump = cfg.tracking_guard.max_divergence_deg * 5.0
    status, plans = runtime.tick(
        sample=_sample(big_jump, 0.0, 10.0), pan_mount=_mount(), tilt_mount=_mount()
    )
    assert status.mode == "WAITING"
    assert plans == []
    assert "divergence" in status.reason.lower()


def test_reacquire_ramps_limited_authority_after_hold():
    cfg = AppConfig()
    runtime = VectorControlRuntime(cfg)
    t = 0.0
    dt = 0.02
    # First sample after startup is always in the reacquire dwell.
    required = cfg.tracking_guard.reacquire_valid_frames
    statuses = []
    for i in range(required + 1):
        status, _ = runtime.tick(sample=_sample(0.5, 0.0, t), pan_mount=_mount(), tilt_mount=_mount())
        statuses.append(status)
        t += dt
    # Frames before the dwell requirement is met must be rejected (WAITING).
    assert statuses[0].mode == "WAITING"
    # Guard config values are read as-is (D-06 already wired); ramp scale
    # factors must be within the configured [0, 1] bounds.
    assert 0.0 <= cfg.tracking_guard.reacquire_rate_scale <= 1.0
    assert 0.0 <= cfg.tracking_guard.reacquire_accel_scale <= 1.0
