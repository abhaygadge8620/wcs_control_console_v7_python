from __future__ import annotations

import math
from dataclasses import dataclass

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample


@dataclass(frozen=True)
class ScenarioGate:
    max_final_error_deg: float
    max_tail_error_deg: float
    require_hold_active_end: bool
    max_command_reversal_count: int
    max_actual_jerk_deg_s3: float


@dataclass
class ScenarioResult:
    name: str
    max_abs_pan_error_deg: float
    max_abs_tilt_error_deg: float
    max_vector_rate_deg_s: float
    max_vector_jerk_deg_s3: float
    tracker_dropouts: int
    final_error_deg: float
    tail_max_error_deg: float
    hold_active_end: bool
    command_reversal_count: int
    max_actual_jerk_deg_s3: float
    passed: bool
    gate: ScenarioGate


def _target_profile(name: str, t: float) -> tuple[float, float, bool]:
    if name == "static +3/+2":
        return 3.0, 2.0, True
    if name == "crawl 0.2 deg/s":
        return 0.2 * t, 0.0, True
    if name == "3 deg/s":
        return 3.0 * t, 0.5 * math.sin(t), True
    if name == "10 deg/s":
        return 10.0 * t, 0.0, True
    if name == "tracker dropout":
        valid = not (2.0 <= t <= 3.0)
        return 1.0 * t, 0.5 * t, valid
    raise ValueError(name)


def _scenario_gate(cfg: AppConfig, name: str) -> ScenarioGate:
    tracker = cfg.tracker_control
    traj = cfg.tracking_trajectory
    hold_error = max(
        float(getattr(tracker, "exit_hold_error_deg", 0.28)),
        float(getattr(tracker, "enter_hold_error_deg", 0.12)),
    )
    track_error = max(hold_error, float(getattr(tracker, "full_gain_error_deg", 1.0)))
    jerk_limit = max(
        1.0,
        float(getattr(traj, "max_vector_jerk_deg_s3", 0.0))
        or math.hypot(float(traj.max_pan_jerk_deg_s3), float(traj.max_tilt_jerk_deg_s3)),
    )
    moving_gate = ScenarioGate(
        max_final_error_deg=track_error,
        max_tail_error_deg=track_error,
        require_hold_active_end=False,
        max_command_reversal_count=4,
        max_actual_jerk_deg_s3=jerk_limit * 1.25,
    )
    gates = {
        "static +3/+2": ScenarioGate(
            max_final_error_deg=hold_error,
            max_tail_error_deg=hold_error,
            require_hold_active_end=True,
            max_command_reversal_count=2,
            max_actual_jerk_deg_s3=jerk_limit * 1.10,
        ),
        "crawl 0.2 deg/s": ScenarioGate(
            max_final_error_deg=track_error,
            max_tail_error_deg=track_error,
            require_hold_active_end=False,
            max_command_reversal_count=2,
            max_actual_jerk_deg_s3=jerk_limit * 1.15,
        ),
        "3 deg/s": moving_gate,
        "10 deg/s": ScenarioGate(
            max_final_error_deg=max(track_error, 1.5),
            max_tail_error_deg=max(track_error, 1.5),
            require_hold_active_end=False,
            max_command_reversal_count=1,
            max_actual_jerk_deg_s3=jerk_limit * 1.30,
        ),
        "tracker dropout": ScenarioGate(
            max_final_error_deg=max(track_error, 1.5),
            max_tail_error_deg=max(track_error, 2.0),
            require_hold_active_end=False,
            max_command_reversal_count=4,
            max_actual_jerk_deg_s3=jerk_limit * 1.30,
        ),
    }
    return gates.get(name, moving_gate)


def run_scenario(cfg: AppConfig, name: str, duration_sec: float = 10.0) -> ScenarioResult:
    controller = TrackingController(cfg)
    gate = _scenario_gate(cfg, name)
    dt = float(getattr(cfg.tracker_control, "command_period_sec", cfg.tracking_trajectory.command_period_sec))
    now = 0.0
    pan_actual = 0.0
    tilt_actual = 0.0
    pan_rate = 0.0
    tilt_rate = 0.0
    prev_pan_rate = 0.0
    prev_tilt_rate = 0.0
    prev_pan_accel = 0.0
    prev_tilt_accel = 0.0
    max_pan_error = 0.0
    max_tilt_error = 0.0
    max_vector_rate = 0.0
    max_vector_jerk = 0.0
    max_actual_jerk = 0.0
    dropouts = 0
    tail_start_sec = max(0.0, float(duration_sec) - 5.0)
    tail_max_error = 0.0
    final_error = 0.0
    hold_active_end = False
    command_reversal_count = 0
    last_pan_command_sign = 0
    last_tilt_command_sign = 0
    while now <= duration_sec:
        target_pan, target_tilt, tracker_valid = _target_profile(name, now)
        measured_pan_error = target_pan - pan_actual
        measured_tilt_error = target_tilt - tilt_actual
        if not tracker_valid:
            dropouts += 1
        sample = TrackingInputSample(
            timestamp_sec=now,
            pan_camera_error_deg=measured_pan_error,
            tilt_camera_error_deg=measured_tilt_error,
            target_valid=tracker_valid,
            tracker_confidence=1.0 if tracker_valid else 0.0,
            tracker_age_ms=0 if tracker_valid else 250,
        )
        result = controller.update(
            now_sec=now,
            sample=sample,
            pan_mount=MountAxisFeedback(angle_deg=pan_actual, rate_deg_s=pan_rate, timestamp_sec=now, stale=False),
            tilt_mount=MountAxisFeedback(angle_deg=tilt_actual, rate_deg_s=tilt_rate, timestamp_sec=now, stale=False),
        )
        pan_cmd_sign = 0 if abs(result.pan.trajectory.command_velocity_deg_s) < 1e-4 else (1 if result.pan.trajectory.command_velocity_deg_s > 0.0 else -1)
        tilt_cmd_sign = 0 if abs(result.tilt.trajectory.command_velocity_deg_s) < 1e-4 else (1 if result.tilt.trajectory.command_velocity_deg_s > 0.0 else -1)
        if last_pan_command_sign != 0 and pan_cmd_sign != 0 and pan_cmd_sign != last_pan_command_sign:
            command_reversal_count += 1
        if last_tilt_command_sign != 0 and tilt_cmd_sign != 0 and tilt_cmd_sign != last_tilt_command_sign:
            command_reversal_count += 1
        last_pan_command_sign = pan_cmd_sign
        last_tilt_command_sign = tilt_cmd_sign

        pan_rate += 0.25 * (result.pan.trajectory.command_velocity_deg_s - pan_rate)
        tilt_rate += 0.25 * (result.tilt.trajectory.command_velocity_deg_s - tilt_rate)
        pan_accel = (pan_rate - prev_pan_rate) / dt
        tilt_accel = (tilt_rate - prev_tilt_rate) / dt
        actual_jerk = math.hypot((pan_accel - prev_pan_accel) / dt, (tilt_accel - prev_tilt_accel) / dt)
        max_actual_jerk = max(max_actual_jerk, actual_jerk)
        prev_pan_rate = pan_rate
        prev_tilt_rate = tilt_rate
        prev_pan_accel = pan_accel
        prev_tilt_accel = tilt_accel

        pan_actual += pan_rate * dt
        tilt_actual += tilt_rate * dt
        pan_error = target_pan - pan_actual
        tilt_error = target_tilt - tilt_actual
        vector_error = math.hypot(pan_error, tilt_error)
        max_pan_error = max(max_pan_error, abs(pan_error))
        max_tilt_error = max(max_tilt_error, abs(tilt_error))
        vector_rate = math.hypot(result.pan.trajectory.command_velocity_deg_s, result.tilt.trajectory.command_velocity_deg_s)
        vector_jerk = math.hypot(result.pan.trajectory.command_jerk_deg_s3, result.tilt.trajectory.command_jerk_deg_s3)
        max_vector_rate = max(max_vector_rate, vector_rate)
        max_vector_jerk = max(max_vector_jerk, vector_jerk)
        if now >= tail_start_sec:
            tail_max_error = max(tail_max_error, vector_error)
        final_error = vector_error
        hold_active_end = bool(result.hold_only or result.pan.control.hold_active or result.tilt.control.hold_active)
        now += dt

    passed = (
        final_error <= gate.max_final_error_deg
        and tail_max_error <= gate.max_tail_error_deg
        and hold_active_end == gate.require_hold_active_end
        and command_reversal_count <= gate.max_command_reversal_count
        and max_actual_jerk <= gate.max_actual_jerk_deg_s3
    )
    return ScenarioResult(
        name=name,
        max_abs_pan_error_deg=max_pan_error,
        max_abs_tilt_error_deg=max_tilt_error,
        max_vector_rate_deg_s=max_vector_rate,
        max_vector_jerk_deg_s3=max_vector_jerk,
        tracker_dropouts=dropouts,
        final_error_deg=final_error,
        tail_max_error_deg=tail_max_error,
        hold_active_end=hold_active_end,
        command_reversal_count=command_reversal_count,
        max_actual_jerk_deg_s3=max_actual_jerk,
        passed=passed,
        gate=gate,
    )


def main() -> int:
    defaults_path = "config.ultra_conservative.in"
    cfg = AppConfig.load("config.ini", defaults_path=defaults_path)
    scenarios = ["static +3/+2", "crawl 0.2 deg/s", "3 deg/s", "10 deg/s", "tracker dropout"]
    results = [run_scenario(cfg, name) for name in scenarios]
    for item in results:
        print(
            f"{'PASS' if item.passed else 'FAIL'} {item.name}: "
            f"max_pan_err={item.max_abs_pan_error_deg:.3f}deg "
            f"max_tilt_err={item.max_abs_tilt_error_deg:.3f}deg "
            f"final_error={item.final_error_deg:.3f}deg/{item.gate.max_final_error_deg:.3f}deg "
            f"tail_max_error={item.tail_max_error_deg:.3f}deg/{item.gate.max_tail_error_deg:.3f}deg "
            f"hold_active_end={item.hold_active_end}/{item.gate.require_hold_active_end} "
            f"command_reversals={item.command_reversal_count}/{item.gate.max_command_reversal_count} "
            f"max_actual_jerk={item.max_actual_jerk_deg_s3:.3f}/{item.gate.max_actual_jerk_deg_s3:.3f}deg/s^3 "
            f"max_vector_rate={item.max_vector_rate_deg_s:.3f}deg/s "
            f"max_vector_jerk={item.max_vector_jerk_deg_s3:.3f}deg/s^3 "
            f"dropouts={item.tracker_dropouts}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
