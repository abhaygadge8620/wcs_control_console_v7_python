import math

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.profiles import AxisTrajectoryLimits
from wcs_hmi.tracking.trajectory import SmoothTrajectoryGenerator
from wcs_hmi.tracking.types import AxisControlOutput, MountAxisFeedback


def _mount() -> MountAxisFeedback:
    return MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=0.0, stale=False)


def test_scheduled_trajectory_limits_and_reanchor_hold() -> None:
    traj = SmoothTrajectoryGenerator(AppConfig())
    fast = AxisTrajectoryLimits(max_rate_deg_s=5.0, max_accel_deg_s2=50.0, max_jerk_deg_s3=500.0, max_following_error_deg=5.0)
    state = traj.update_axis(
        "PAN",
        mount=_mount(),
        control=AxisControlOutput(commanded_rate_deg_s=20.0),
        timestamp_sec=0.1,
        hold_only=False,
        limits=fast,
    )
    assert state.command_velocity_deg_s <= 5.0

    held = traj.update_axis(
        "PAN",
        mount=_mount(),
        control=AxisControlOutput(reanchor_to_mount=True),
        timestamp_sec=0.2,
        hold_only=True,
        limits=fast,
    )
    assert math.isclose(held.command_position_deg, 0.0, abs_tol=1e-9)
    assert math.isclose(held.command_velocity_deg_s, 0.0, abs_tol=1e-9)

