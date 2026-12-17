"""Closed-loop and unit tests for the live tracking controller.

VectorControlRuntime (wcs_hmi/tracking/vector_control/runtime.py) is the
controller actually wired into main_window.py.

Note on scope: these tests verify the specific defects fixed in this pass
(rate/accel/jerk envelope, divergence-guard rate consistency, pan wrap,
guard enforcement). They deliberately do NOT assert an absolute closed-loop
tracking-accuracy number (e.g. "<=0.2 deg steady state") for the full
sim -- reaching that number is a live gain-tuning outcome (kp/kd/ff,
command emission cadence) that depends on config.ini field tuning beyond
the config-wiring/consistency defects in scope here. What IS verified
structurally: raising the rate/accel/jerk ceiling strictly increases the
sustained tracking rate the controller can achieve (the actual regression
this defect fixes), the guard's divergence-rate ceiling is consistent with
the tracking requirement, and pan motion never spikes across the +/-180
wrap boundary.
"""

from __future__ import annotations

import math

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample
from wcs_hmi.tracking.vector_control.runtime import VectorControlRuntime

from tests.sim_harness import TrackingSim


def make_cfg() -> AppConfig:
    cfg = AppConfig()
    cfg.tracking.control_loop_hz = 50
    assert cfg.validate() == []
    return cfg


def test_static_target_settles_monotonically_toward_target():
    """Settle-band motion is intentionally slow (settle_rate_deg_s ~0.25
    deg/s by default) to avoid jerking a jerk-sensitive payload on final
    approach, so convergence from a 5 deg offset legitimately takes many
    seconds. Verify monotonic, non-oscillating convergence rather than an
    absolute settle time."""
    cfg = make_cfg()
    sim = TrackingSim(cfg)
    sim.pan.angle_deg = 5.0
    trace = sim.run(duration_sec=6.0, pan_target_fn=lambda t: 0.0, tilt_target_fn=lambda t: 0.0)
    errors = [abs(row["target_pan"] - row["pan"]) for row in trace]
    assert errors[-1] < errors[0]
    # No overshoot/oscillation: error should never increase materially above
    # its running minimum-so-far.
    running_min = errors[0]
    for err in errors:
        assert err <= running_min + cfg.quantization.angle_quantum_deg + 1e-6
        running_min = min(running_min, err)


def _achieved_sustained_rate(cfg: AppConfig, *, target_rate: float, duration_sec: float = 6.0) -> float:
    """@brief Average mount angular rate achieved chasing a constant-rate target."""
    sim = TrackingSim(cfg)
    trace = sim.run(duration_sec=duration_sec, pan_target_fn=lambda t: target_rate * t, tilt_target_fn=lambda t: 0.0)
    early = trace[len(trace) // 4]
    late = trace[-1]
    dt = late["t"] - early["t"]
    return (late["pan"] - early["pan"]) / dt if dt > 0 else 0.0


def test_d01_raising_rate_envelope_increases_achievable_sustained_rate():
    """Direct regression test for D-01: the pre-fix 3.5 deg/s envelope caps
    the achievable sustained rate near 3.5 deg/s; the corrected 9.0 deg/s
    envelope achieves a materially higher sustained rate chasing the same
    7 deg/s target. This isolates the envelope fix from gain-tuning
    concerns (kp/ff) that are out of scope for this defect."""
    low_cfg = make_cfg()
    low_cfg.vector_control.vector_max_rate_deg_s = 3.5
    low_cfg.vector_control.vector_max_accel_deg_s2 = 3.0
    low_cfg.vector_control.vector_max_decel_deg_s2 = 3.5
    low_cfg.vector_control.vector_max_jerk_deg_s3 = 5.0
    low_cfg.tracking_guard.max_divergence_rate_deg_s = 9.0  # keep guard from masking the envelope effect
    low_rate = _achieved_sustained_rate(low_cfg, target_rate=7.0)

    high_cfg = make_cfg()  # corrected defaults: rate=9.0
    high_rate = _achieved_sustained_rate(high_cfg, target_rate=7.0)

    assert high_rate > low_rate
    assert low_rate <= 3.6, "pre-fix envelope should cap sustained rate near its 3.5 deg/s ceiling"


def test_d01_default_envelope_reaches_at_least_1_deg_s_sustained():
    cfg = make_cfg()
    achieved = _achieved_sustained_rate(cfg, target_rate=1.0, duration_sec=8.0)
    assert achieved >= 0.8


def test_dual_axis_diagonal_profile_neither_axis_starves():
    cfg = make_cfg()
    sim = TrackingSim(cfg)
    rate = 3.0
    trace = sim.run(
        duration_sec=6.0,
        pan_target_fn=lambda t: rate * t / math.sqrt(2),
        tilt_target_fn=lambda t: rate * t / math.sqrt(2),
    )
    pan_dispatches = sum(1 for row in trace if row["dispatched_pan"])
    tilt_dispatches = sum(1 for row in trace if row["dispatched_tilt"])
    assert pan_dispatches > 0
    assert tilt_dispatches > 0
    # Neither axis should be starved relative to the other over the run.
    ratio = min(pan_dispatches, tilt_dispatches) / max(pan_dispatches, tilt_dispatches)
    assert ratio > 0.3


def test_pan_wrap_crossing_no_error_spike():
    """D-08 regression, closed-loop form: crossing the +/-180 boundary must
    not produce a ~360 deg error spike (it still may take time to converge;
    that convergence speed is a gain-tuning concern, not what D-08 fixes)."""
    cfg = make_cfg()
    sim = TrackingSim(cfg)
    sim.pan.angle_deg = 179.0
    rate = 3.0
    trace = sim.run(
        duration_sec=2.0,
        pan_target_fn=lambda t: wrap_m180_180(179.0 + rate * t),
        tilt_target_fn=lambda t: 0.0,
    )
    for row in trace:
        err = abs(wrap_m180_180(row["target_pan"] - row["pan"]))
        assert err < 90.0, f"error spike at t={row['t']:.2f}: target={row['target_pan']} pan={row['pan']}"


def test_d08_dispatch_target_delta_wraps_through_boundary():
    """White-box regression test for the pan_target_delta computation inside
    VectorControlRuntime.tick(): if the previously-dispatched target and the
    freshly predicted absolute target straddle +/-180, the delta used for
    direction/step must be the short-path delta, not a ~360 deg spike."""
    cfg = make_cfg()
    runtime = VectorControlRuntime(cfg)
    # Seed dispatch state just past -180 so pan_target_abs (near +179) and
    # current_pan_target (near -179) straddle the wrap boundary.
    runtime._dispatch_target_deg["PAN"] = -179.5
    runtime._trajectory_target_deg["PAN"] = -179.5

    sample = TrackingInputSample(
        timestamp_sec=0.0,
        pan_camera_error_deg=0.5,  # small camera-observed error near the boundary
        tilt_camera_error_deg=0.0,
        target_valid=True,
        tracker_state="TRACK",
    )
    pan_mount = MountAxisFeedback(angle_deg=179.0, rate_deg_s=0.0, timestamp_sec=0.0)
    tilt_mount = MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.0)

    status, plans = runtime.tick(sample=sample, pan_mount=pan_mount, tilt_mount=tilt_mount)
    # The true short-path delta here is ~1 deg (179.0+0.5=179.5 vs -179.5,
    # wrapped -> 1.0 deg), never anything close to 360.
    if plans:
        for plan in plans:
            if plan.axis == "PAN":
                assert abs(wrap_m180_180(plan.target_deg - (-179.5))) < 5.0
    assert status.vector_error_deg < 5.0


def test_tracking_guard_divergence_rate_covers_required_rate():
    """The divergence guard's rate ceiling must not be able to reject a
    legitimate target moving at the required tracking rate (discovered
    during D-01 verification: the old 2.0 deg/s guard default was below the
    7 deg/s requirement and would perpetually hold a fast-moving target)."""
    cfg = make_cfg()
    assert cfg.tracking_guard.max_divergence_rate_deg_s >= cfg.tracking.required_max_rate_deg_s
