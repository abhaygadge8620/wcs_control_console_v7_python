from __future__ import annotations

from dataclasses import dataclass
import math

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.profiles import AxisTrajectoryLimits
from wcs_hmi.tracking.types import AxisControlOutput, AxisTrajectoryState, MountAxisFeedback
from wcs_hmi.units import normalize_signed_velocity_deg_s


def _clamp(value: float, low: float, high: float) -> float:
    low_f = float(low)
    high_f = float(high)
    try:
        value_f = float(value)
    except Exception:
        value_f = 0.0
    if not math.isfinite(value_f):
        value_f = 0.0
    return max(low_f, min(high_f, value_f))


def _clamp_pan_following_error(command_position_deg: float, mount_angle_deg: float, max_following_error_deg: float) -> float:
    delta_deg = wrap_m180_180(float(command_position_deg) - float(mount_angle_deg))
    delta_deg = _clamp(delta_deg, -float(max_following_error_deg), float(max_following_error_deg))
    return wrap_m180_180(float(mount_angle_deg) + float(delta_deg))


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
        feedback_valid: bool,
        limits: AxisTrajectoryLimits | None = None,
    ) -> AxisTrajectoryState:
        if limits is not None:
            self._limits = _AxisLimits(
                max_rate_deg_s=float(limits.max_rate_deg_s),
                max_accel_deg_s2=float(limits.max_accel_deg_s2),
                max_jerk_deg_s3=float(limits.max_jerk_deg_s3),
                max_following_error_deg=float(limits.max_following_error_deg),
            )

        dt_sec = max(1e-3, float(timestamp_sec) - float(self._state.timestamp_sec or timestamp_sec))
        if (not self._state.initialized) or (not feedback_valid):
            initial_position = wrap_m180_180(mount.angle_deg) if self._axis == "PAN" else float(mount.angle_deg)
            self._state = AxisTrajectoryState(
                command_position_deg=float(initial_position),
                command_velocity_deg_s=0.0,
                command_accel_deg_s2=0.0,
                command_jerk_deg_s3=0.0,
                timestamp_sec=float(timestamp_sec),
                initialized=bool(feedback_valid),
            )
            return AxisTrajectoryState(**self._state.__dict__)

        desired_rate = 0.0 if hold_only else float(control.commanded_rate_deg_s)
        desired_rate = _clamp(desired_rate, -self._limits.max_rate_deg_s, self._limits.max_rate_deg_s)
        desired_rate = normalize_signed_velocity_deg_s(desired_rate)
        accel_desired = (desired_rate - float(self._state.command_velocity_deg_s)) / dt_sec
        accel_delta = _clamp(
            accel_desired - float(self._state.command_accel_deg_s2),
            -self._limits.max_jerk_deg_s3 * dt_sec,
            self._limits.max_jerk_deg_s3 * dt_sec,
        )
        next_accel = _clamp(
            float(self._state.command_accel_deg_s2) + accel_delta,
            -self._limits.max_accel_deg_s2,
            self._limits.max_accel_deg_s2,
        )
        jerk_cmd = (next_accel - float(self._state.command_accel_deg_s2)) / dt_sec
        next_velocity = _clamp(
            float(self._state.command_velocity_deg_s) + (next_accel * dt_sec),
            -self._limits.max_rate_deg_s,
            self._limits.max_rate_deg_s,
        )
        next_velocity = float(normalize_signed_velocity_deg_s(next_velocity))
        if hold_only and abs(next_velocity) < 1e-3:
            next_velocity = 0.0
            next_accel = 0.0
            jerk_cmd = 0.0

        next_position = float(self._state.command_position_deg) + (next_velocity * dt_sec)
        unclamped_position = next_position
        if hold_only:
            if self._axis == "PAN":
                next_position = _clamp_pan_following_error(
                    next_position,
                    float(mount.angle_deg),
                    float(self._limits.max_following_error_deg),
                )
            else:
                lower = float(mount.angle_deg) - float(self._limits.max_following_error_deg)
                upper = float(mount.angle_deg) + float(self._limits.max_following_error_deg)
                next_position = _clamp(next_position, lower, upper)
        elif self._axis == "PAN":
            next_position = wrap_m180_180(next_position)

        if abs(float(unclamped_position) - float(next_position)) > 1e-6 and hold_only:
            next_velocity = 0.0
            next_accel = 0.0
            jerk_cmd = 0.0

        self._state = AxisTrajectoryState(
            command_position_deg=float(next_position),
            command_velocity_deg_s=float(next_velocity),
            command_accel_deg_s2=float(next_accel),
            command_jerk_deg_s3=float(jerk_cmd),
            timestamp_sec=float(timestamp_sec),
            initialized=True,
        )
        return AxisTrajectoryState(**self._state.__dict__)


class SmoothTrajectoryGenerator:
    """Jerk-limited short-horizon command generator."""

    def __init__(self, cfg: object) -> None:
        traj = cfg.tracking_trajectory
        follow = float(traj.max_following_error_deg)
        self._pan = _AxisTrajectory(
            "PAN",
            _AxisLimits(
                max_rate_deg_s=float(traj.max_pan_rate_deg_s),
                max_accel_deg_s2=float(traj.max_pan_accel_deg_s2),
                max_jerk_deg_s3=float(traj.max_pan_jerk_deg_s3),
                max_following_error_deg=follow,
            ),
        )
        self._tilt = _AxisTrajectory(
            "TILT",
            _AxisLimits(
                max_rate_deg_s=float(traj.max_tilt_rate_deg_s),
                max_accel_deg_s2=float(traj.max_tilt_accel_deg_s2),
                max_jerk_deg_s3=float(traj.max_tilt_jerk_deg_s3),
                max_following_error_deg=follow,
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
        feedback_valid: bool = True,
        limits: AxisTrajectoryLimits | None = None,
    ) -> AxisTrajectoryState:
        generator = self._pan if str(axis).upper() == "PAN" else self._tilt
        return generator.update(
            mount=mount,
            control=control,
            timestamp_sec=float(timestamp_sec),
            hold_only=bool(hold_only),
            feedback_valid=bool(feedback_valid),
            limits=limits,
        )
