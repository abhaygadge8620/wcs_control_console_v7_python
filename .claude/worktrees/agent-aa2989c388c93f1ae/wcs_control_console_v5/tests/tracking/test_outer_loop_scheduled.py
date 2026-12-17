from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.outer_loop import VisualServoOuterLoop
from wcs_hmi.tracking.profiles import AxisOuterLoopGains
from wcs_hmi.tracking.types import MountAxisFeedback, PredictedLOSState


def test_outer_loop_uses_scheduled_gains_and_zero_ff() -> None:
    loop = VisualServoOuterLoop(AppConfig())
    predicted = PredictedLOSState(angle_deg=2.0, rate_deg_s=5.0, accel_deg_s2=0.0, lead_time_sec=0.1)
    mount = MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.1, stale=False)
    gains = AxisOuterLoopGains(kp=0.5, kd=0.0, ki=0.0, integral_limit_deg=1.5, disable_integral_on_saturation=True)
    result = loop.update_axis(
        "PAN",
        predicted=predicted,
        mount=mount,
        dt_sec=0.02,
        allow_integral=False,
        gains=gains,
        friction_bias_deg_s=0.0,
        feedforward_scale=0.0,
    )
    assert result.feedforward_rate_deg_s == 0.0
    assert result.commanded_rate_deg_s == 1.0


def test_outer_loop_updates_between_cycles_without_reconstruction() -> None:
    loop = VisualServoOuterLoop(AppConfig())
    predicted = PredictedLOSState(angle_deg=1.0, rate_deg_s=0.0, accel_deg_s2=0.0, lead_time_sec=0.1)
    mount = MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.1, stale=False)
    low = AxisOuterLoopGains(kp=0.2, kd=0.0, ki=0.0, integral_limit_deg=1.5, disable_integral_on_saturation=True)
    high = AxisOuterLoopGains(kp=1.0, kd=0.0, ki=0.0, integral_limit_deg=1.5, disable_integral_on_saturation=True)
    first = loop.update_axis("PAN", predicted=predicted, mount=mount, dt_sec=0.02, allow_integral=False, gains=low, friction_bias_deg_s=0.0, feedforward_scale=0.0)
    second = loop.update_axis("PAN", predicted=predicted, mount=mount, dt_sec=0.02, allow_integral=False, gains=high, friction_bias_deg_s=0.0, feedforward_scale=0.0)
    assert second.commanded_rate_deg_s > first.commanded_rate_deg_s

