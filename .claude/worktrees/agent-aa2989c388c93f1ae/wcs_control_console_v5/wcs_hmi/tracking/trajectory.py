from __future__ import annotations

from dataclasses import dataclass

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.profiles import AxisTrajectoryLimits
from wcs_hmi.tracking.types import AxisControlOutput, AxisTrajectoryState, MountAxisFeedback


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


@dataclass
class _AxisLimits:
    max_rate_deg_s: float
    max_accel_deg_s2: float
    max_jerk_deg_s3: float
    max_following_error_deg: float


class _AxisTrajectory:
    def __init__(self, axis: str, limits: _AxisLimits) -> None:
        self._axis = axis
        self._limits = limits
        self._state = AxisTrajectoryState()

    def reset(self) -> None:
        self._state = AxisTrajectoryState()

    def update(
        self,
        *,
        mount: MountAxisFeedback,
        control: AxisControlOutput,
        timestamp_sec: float,
        hold_only: bool,
        limits: AxisTrajectoryLimits | None = None,
    ) -> AxisTrajectoryState:
        if limits is not None:
            self._limits = _AxisLimits(
                max_rate_deg_s=float(limits.max_rate_deg_s),
                max_accel_deg_s2=float(limits.max_accel_deg_s2),
                max_jerk_deg_s3=float(limits.max_jerk_deg_s3),
                max_following_error_deg=float(limits.max_following_error_deg),
            )
        dt = max(1e-3, float(timestamp_sec) - float(self._state.timestamp_sec or timestamp_sec))
        if not self._state.initialized:
            self._state = AxisTrajectoryState(
                command_position_deg=float(mount.angle_deg),
                command_velocity_deg_s=float(mount.rate_deg_s),
                command_accel_deg_s2=0.0,
                timestamp_sec=float(timestamp_sec),
                initialized=True,
            )

        if bool(getattr(control, "reanchor_to_mount", False)):
            self._state = AxisTrajectoryState(
                command_position_deg=float(mount.angle_deg),
                command_velocity_deg_s=0.0,
                command_accel_deg_s2=0.0,
                timestamp_sec=float(timestamp_sec),
                initialized=True,
            )
            control.saturated = False
            return AxisTrajectoryState(**self._state.__dict__)

        current_following_error = self._delta_to_mount(
            float(self._state.command_position_deg),
            float(mount.angle_deg),
        )
        desired_rate = 0.0 if hold_only else _clamp(
            float(control.commanded_rate_deg_s),
            -self._limits.max_rate_deg_s,
            self._limits.max_rate_deg_s,
        )
        # If the stored command trajectory is already ahead of actual feedback,
        # but the controller now wants motion back through actual, re-anchor to
        # feedback instead of letting stale command state keep the axis on the
        # wrong side.
        if (
            abs(float(current_following_error)) >= (0.5 * self._limits.max_following_error_deg)
            and (float(current_following_error) * float(desired_rate) < 0.0)
        ):
            self._state.command_position_deg = float(mount.angle_deg)
            self._state.command_velocity_deg_s = float(mount.rate_deg_s)
            self._state.command_accel_deg_s2 = 0.0
            current_following_error = 0.0
        desired_accel = (desired_rate - float(self._state.command_velocity_deg_s)) / dt
        accel_delta = _clamp(
            desired_accel - float(self._state.command_accel_deg_s2),
            -self._limits.max_jerk_deg_s3 * dt,
            self._limits.max_jerk_deg_s3 * dt,
        )
        next_accel = _clamp(
            float(self._state.command_accel_deg_s2) + accel_delta,
            -self._limits.max_accel_deg_s2,
            self._limits.max_accel_deg_s2,
        )
        next_velocity = _clamp(
            float(self._state.command_velocity_deg_s) + (next_accel * dt),
            -self._limits.max_rate_deg_s,
            self._limits.max_rate_deg_s,
        )
        if hold_only and abs(next_velocity) < 1e-3:
            next_velocity = 0.0
            next_accel = 0.0

        next_position = float(self._state.command_position_deg) + (next_velocity * dt)
        following_error = self._delta_to_mount(next_position, float(mount.angle_deg))
        if abs(following_error) > self._limits.max_following_error_deg:
            next_position = float(mount.angle_deg) + _clamp(
                following_error,
                -self._limits.max_following_error_deg,
                self._limits.max_following_error_deg,
            )
            following_error = self._delta_to_mount(next_position, float(mount.angle_deg))

        if self._axis == "PAN":
            next_position = wrap_m180_180(next_position)

        self._state = AxisTrajectoryState(
            command_position_deg=float(next_position),
            command_velocity_deg_s=float(next_velocity),
            command_accel_deg_s2=float(next_accel),
            timestamp_sec=float(timestamp_sec),
            initialized=True,
        )
        control.saturated = abs(float(control.commanded_rate_deg_s) - desired_rate) > 1e-6
        return AxisTrajectoryState(**self._state.__dict__)

    def _delta_to_mount(self, command_position_deg: float, mount_angle_deg: float) -> float:
        delta = float(command_position_deg) - float(mount_angle_deg)
        if self._axis == "PAN":
            delta = wrap_m180_180(delta)
        return delta


class SmoothTrajectoryGenerator:
    """Generate cyclic position/velocity/acceleration commands with following-error reconciliation."""

    def __init__(self, cfg: object) -> None:
        traj = cfg.tracking_trajectory
        max_follow = float(traj.max_following_error_deg)
        self._pan = _AxisTrajectory(
            "PAN",
            _AxisLimits(
                max_rate_deg_s=float(traj.max_pan_rate_deg_s),
                max_accel_deg_s2=float(traj.max_pan_accel_deg_s2),
                max_jerk_deg_s3=float(traj.max_pan_jerk_deg_s3),
                max_following_error_deg=max_follow,
            ),
        )
        self._tilt = _AxisTrajectory(
            "TILT",
            _AxisLimits(
                max_rate_deg_s=float(traj.max_tilt_rate_deg_s),
                max_accel_deg_s2=float(traj.max_tilt_accel_deg_s2),
                max_jerk_deg_s3=float(traj.max_tilt_jerk_deg_s3),
                max_following_error_deg=max_follow,
            ),
        )

    def reset(self) -> None:
        self._pan.reset()
        self._tilt.reset()

    def update_axis(
        self,
        axis: str,
        *,
        mount: MountAxisFeedback,
        control: AxisControlOutput,
        timestamp_sec: float,
        hold_only: bool,
        limits: AxisTrajectoryLimits | None = None,
    ) -> AxisTrajectoryState:
        generator = self._pan if str(axis).upper() == "PAN" else self._tilt
        return generator.update(
            mount=mount,
            control=control,
            timestamp_sec=float(timestamp_sec),
            hold_only=bool(hold_only),
            limits=limits,
        )
