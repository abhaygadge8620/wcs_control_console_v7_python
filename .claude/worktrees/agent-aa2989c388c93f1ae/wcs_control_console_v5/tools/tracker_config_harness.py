from __future__ import annotations

"""DEPRECATED LEGACY TRACKER PROFILE SYSTEM.
This module/tool is retained for backward compatibility only.
The active production visual-servo scheduler is:
    wcs_hmi.tracking.profiles
    wcs_hmi.tracking.scheduler
Do not add new visual-servo tuning logic here.
"""

import argparse
import logging
import math
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.config import AppConfig
from wcs_hmi.tracker.service import TrackerController

log = logging.getLogger("wcs_hmi.tracker.legacy")

DT_S = 0.02
DT_MS = int(DT_S * 1000.0)


@dataclass
class AxisPlant:
    pos_deg: float = 0.0
    vel_deg_s: float = 0.0
    cmd_target_deg: float = 0.0
    vmax_deg_s: float = 0.0
    accel_deg_s2: float = 0.0
    decel_deg_s2: float = 0.0

    def set_command(self, *, target_deg: float, vmax_deg_s: float, accel_deg_s2: float, decel_deg_s2: float) -> None:
        self.cmd_target_deg = float(target_deg)
        self.vmax_deg_s = max(0.01, float(vmax_deg_s))
        self.accel_deg_s2 = max(0.01, float(accel_deg_s2))
        self.decel_deg_s2 = max(0.01, float(decel_deg_s2))

    def step(self, dt_s: float) -> None:
        err = float(self.cmd_target_deg) - float(self.pos_deg)
        dist = abs(err)
        if dist <= 1e-9 and abs(self.vel_deg_s) <= 1e-6:
            self.pos_deg = float(self.cmd_target_deg)
            self.vel_deg_s = 0.0
            return

        direction = 1.0 if err > 0.0 else (-1.0 if err < 0.0 else 0.0)
        vel = float(self.vel_deg_s)
        speed = abs(vel)
        stop_dist = (speed * speed) / (2.0 * self.decel_deg_s2) if self.decel_deg_s2 > 1e-9 else 0.0

        if direction == 0.0:
            accel = -math.copysign(self.decel_deg_s2, vel) if speed > 1e-9 else 0.0
        elif math.copysign(1.0, vel) != direction and speed > 1e-9:
            accel = direction * self.decel_deg_s2
        elif stop_dist >= dist:
            accel = -direction * self.decel_deg_s2
        else:
            accel = direction * self.accel_deg_s2

        new_vel = vel + (accel * dt_s)
        if direction != 0.0:
            new_vel = max(-self.vmax_deg_s, min(self.vmax_deg_s, new_vel))
        if vel != 0.0 and new_vel != 0.0 and math.copysign(1.0, vel) != math.copysign(1.0, new_vel):
            new_vel = 0.0

        avg_vel = 0.5 * (vel + new_vel)
        new_pos = float(self.pos_deg) + (avg_vel * dt_s)
        crossed = (err > 0.0 and new_pos >= self.cmd_target_deg) or (err < 0.0 and new_pos <= self.cmd_target_deg)
        if crossed and abs(new_vel) <= self.decel_deg_s2 * dt_s * 1.5:
            self.pos_deg = float(self.cmd_target_deg)
            self.vel_deg_s = 0.0
            return

        self.pos_deg = new_pos
        self.vel_deg_s = new_vel


def clamp01(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


def adaptive_motion_limits(cfg: AppConfig, *, target_ui_deg: float, actual_deg: float, feedback_vel: float | None) -> tuple[float, float, float]:
    drive = cfg.drive_pan
    adaptive = cfg.tracker_adaptive_drive
    base_v = max(0.01, float(drive.velocity))
    base_a = max(0.01, float(drive.accel))
    base_d = max(0.01, float(drive.decel))
    if not getattr(adaptive, "enabled", True):
        return base_v, base_a, base_d

    error_deg = wrap_m180_180(float(target_ui_deg) - float(actual_deg))
    error_mag = abs(error_deg)
    low = max(0.01, float(getattr(adaptive, "error_low_deg", 0.60)))
    high = max(low + 0.01, float(getattr(adaptive, "error_high_deg", 4.00)))
    blend = clamp01((error_mag - low) / (high - low))

    v_min = max(0.10, float(getattr(adaptive, "velocity_min_scale", 0.75)))
    v_max = max(v_min, float(getattr(adaptive, "velocity_max_scale", 1.60)))
    a_min = max(0.10, float(getattr(adaptive, "accel_min_scale", 0.80)))
    a_max = max(a_min, float(getattr(adaptive, "accel_max_scale", 1.80)))
    v_scale = v_min + ((v_max - v_min) * blend)
    a_scale = a_min + ((a_max - a_min) * blend)

    actual_vel = abs(float(feedback_vel)) if feedback_vel is not None else 0.0
    catchup_error = max(low, float(getattr(adaptive, "catchup_error_deg", 1.50)))
    catchup_frac = clamp01(float(getattr(adaptive, "velocity_catchup_frac", 0.60)))
    if error_mag >= catchup_error and actual_vel < (base_v * max(0.05, catchup_frac)):
        v_scale = min(v_max, v_scale * 1.10)
        a_scale = min(a_max, a_scale * 1.15)

    if feedback_vel is not None and abs(float(feedback_vel)) > 0.05:
        vel_sign = 1.0 if float(feedback_vel) > 0.0 else -1.0
        err_sign = 1.0 if error_deg > 0.0 else (-1.0 if error_deg < 0.0 else 0.0)
        if err_sign != 0.0 and vel_sign != err_sign:
            v_scale = max(v_min, min(v_scale, 1.0))
            a_scale = max(a_min, min(a_scale, 1.0))

    return base_v * v_scale, base_a * a_scale, base_d * a_scale


def target_bounce(now_s: float, *, amplitude_deg: float, speed_deg_s: float) -> float:
    if speed_deg_s <= 0.0:
        return 0.0
    span = 2.0 * amplitude_deg
    period = (4.0 * amplitude_deg) / speed_deg_s
    phase = now_s % period
    if phase < (period / 2.0):
        return -amplitude_deg + (speed_deg_s * phase)
    return amplitude_deg - (speed_deg_s * (phase - (period / 2.0)))


def run_step_response(cfg: AppConfig, *, target_deg: float = 12.0, duration_s: float = 4.0) -> dict[str, float]:
    tracker = TrackerController(cfg)
    tracker.set_toggle_button_state(True)
    plant = AxisPlant()
    plant.set_command(target_deg=0.0, vmax_deg_s=cfg.drive_pan.velocity, accel_deg_s2=cfg.drive_pan.accel, decel_deg_s2=cfg.drive_pan.decel)

    peak_abs_error = 0.0
    settle_band_deg = 0.5
    zero_crossings = 0
    prev_error: float | None = None
    error_samples: list[float] = []
    vel_samples: list[float] = []

    for i in range(int(duration_s / DT_S)):
        now_ms = i * DT_MS
        t_s = i * DT_S
        desired = float(target_deg) if t_s >= 0.20 else 0.0
        tracker_state = SimpleNamespace(
            stale=False,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_enable_mode=1,
            tracker_pan_offset_deg=wrap_m180_180(desired - plant.pos_deg),
            tracker_tilt_offset_deg=0.0,
        )
        cmd = tracker.update(
            now_ms=now_ms,
            tracker_state=tracker_state,
            pan_actual_deg=plant.pos_deg,
            tilt_actual_deg=0.0,
            pan_actual_velocity_deg_s=plant.vel_deg_s,
            tilt_actual_velocity_deg_s=0.0,
            pan_feedback_ms=now_ms,
            tilt_feedback_ms=now_ms,
            pan_drive_cfg=cfg.drive_pan,
            tilt_drive_cfg=cfg.drive_tilt,
        )
        if cmd.track_valid and cmd.pan_target_deg is not None:
            vmax, accel, decel = adaptive_motion_limits(
                cfg,
                target_ui_deg=float(cmd.pan_target_deg),
                actual_deg=plant.pos_deg,
                feedback_vel=plant.vel_deg_s,
            )
            plant.set_command(
                target_deg=float(cmd.pan_target_deg),
                vmax_deg_s=vmax,
                accel_deg_s2=accel,
                decel_deg_s2=decel,
            )
            tracker.note_command_sent(float(cmd.pan_target_deg), 0.0)
        plant.step(DT_S)
        error = wrap_m180_180(desired - plant.pos_deg)
        peak_abs_error = max(peak_abs_error, abs(error))
        error_samples.append(error)
        vel_samples.append(plant.vel_deg_s)
        if prev_error is not None and abs(prev_error) > 0.2 and abs(error) > 0.2 and (prev_error * error) < 0.0:
            zero_crossings += 1
        prev_error = error

    settle_time_s: float | None = None
    start_idx = int(0.20 / DT_S)
    for idx in range(start_idx, len(error_samples)):
        if all(abs(err) <= settle_band_deg for err in error_samples[idx:]) and all(abs(vel) <= 0.25 for vel in vel_samples[idx:]):
            settle_time_s = (idx * DT_S) - 0.20
            break

    return {
        "peak_abs_error_deg": peak_abs_error,
        "settle_time_s": -1.0 if settle_time_s is None else settle_time_s,
        "zero_crossings": float(zero_crossings),
    }


def run_bounce_tracking(cfg: AppConfig, *, speed_deg_s: float, amplitude_deg: float = 20.0, duration_s: float = 14.0) -> dict[str, float]:
    tracker = TrackerController(cfg)
    tracker.set_toggle_button_state(True)
    plant = AxisPlant()
    plant.set_command(target_deg=0.0, vmax_deg_s=cfg.drive_pan.velocity, accel_deg_s2=cfg.drive_pan.accel, decel_deg_s2=cfg.drive_pan.decel)

    abs_errors: list[float] = []
    signed_errors: list[float] = []
    lag_samples: list[float] = []
    cmd_count = 0
    wait_count = 0
    sign_flips = 0
    prev_sign = 0

    for i in range(int(duration_s / DT_S)):
        now_ms = i * DT_MS
        now_s = i * DT_S
        desired = target_bounce(now_s, amplitude_deg=amplitude_deg, speed_deg_s=speed_deg_s)
        track_error = wrap_m180_180(desired - plant.pos_deg)
        tracker_state = SimpleNamespace(
            stale=False,
            tracker_valid=True,
            tracker_status="TRACKING",
            tracker_enable_mode=1,
            tracker_pan_offset_deg=track_error,
            tracker_tilt_offset_deg=0.0,
        )
        cmd = tracker.update(
            now_ms=now_ms,
            tracker_state=tracker_state,
            pan_actual_deg=plant.pos_deg,
            tilt_actual_deg=0.0,
            pan_actual_velocity_deg_s=plant.vel_deg_s,
            tilt_actual_velocity_deg_s=0.0,
            pan_feedback_ms=now_ms,
            tilt_feedback_ms=now_ms,
            pan_drive_cfg=cfg.drive_pan,
            tilt_drive_cfg=cfg.drive_tilt,
        )
        if cmd.track_valid and cmd.pan_target_deg is not None:
            vmax, accel, decel = adaptive_motion_limits(
                cfg,
                target_ui_deg=float(cmd.pan_target_deg),
                actual_deg=plant.pos_deg,
                feedback_vel=plant.vel_deg_s,
            )
            plant.set_command(
                target_deg=float(cmd.pan_target_deg),
                vmax_deg_s=vmax,
                accel_deg_s2=accel,
                decel_deg_s2=decel,
            )
            tracker.note_command_sent(float(cmd.pan_target_deg), 0.0)
            cmd_count += 1
        else:
            wait_count += 1

        plant.step(DT_S)
        post_error = wrap_m180_180(desired - plant.pos_deg)
        abs_errors.append(abs(post_error))
        signed_errors.append(post_error)
        if abs(speed_deg_s) > 1e-6:
            lag_samples.append(post_error / speed_deg_s)
        sign = 1 if post_error > 0.15 else (-1 if post_error < -0.15 else 0)
        if prev_sign != 0 and sign != 0 and sign != prev_sign:
            sign_flips += 1
        if sign != 0:
            prev_sign = sign

    rms = math.sqrt(sum(v * v for v in signed_errors) / max(1, len(signed_errors)))
    mean_abs = sum(abs_errors) / max(1, len(abs_errors))
    p95 = sorted(abs_errors)[int(0.95 * (len(abs_errors) - 1))]
    mean_lag = sum(lag_samples) / max(1, len(lag_samples))
    return {
        "speed_deg_s": speed_deg_s,
        "mean_abs_error_deg": mean_abs,
        "p95_abs_error_deg": p95,
        "rms_error_deg": rms,
        "mean_lag_s": mean_lag,
        "cmd_ratio": cmd_count / max(1, cmd_count + wait_count),
        "sign_flips": float(sign_flips),
    }


def main() -> int:
    log.warning("Legacy tracker profile tool invoked. This does not tune the scheduled visual-servo controller.")
    parser = argparse.ArgumentParser(description="Closed-loop tracker config harness for PAN axis.")
    parser.add_argument("--config", default="config.ini")
    args = parser.parse_args()

    cfg = AppConfig.load(str(Path(args.config)))
    step = run_step_response(cfg)
    low = run_bounce_tracking(cfg, speed_deg_s=1.0)
    medium = run_bounce_tracking(cfg, speed_deg_s=3.0)
    high = run_bounce_tracking(cfg, speed_deg_s=5.0)

    print("CONFIG")
    print(f"  drive_pan.velocity={cfg.drive_pan.velocity:.3f} accel={cfg.drive_pan.accel:.3f} decel={cfg.drive_pan.decel:.3f}")
    print(
        "  tracker_control.max_rate_pan_deg_s="
        f"{cfg.tracker_control.max_rate_pan_deg_s:.3f} ff_gain_pan={cfg.tracker_control.ff_gain_pan:.3f} "
        f"lookahead_ms={cfg.tracker_control.prediction_lookahead_ms}"
    )
    print(
        "  tracker_adaptive_drive.velocity_scale="
        f"{cfg.tracker_adaptive_drive.velocity_min_scale:.3f}-{cfg.tracker_adaptive_drive.velocity_max_scale:.3f} "
        f"accel_scale={cfg.tracker_adaptive_drive.accel_min_scale:.3f}-{cfg.tracker_adaptive_drive.accel_max_scale:.3f}"
    )
    print("STEP_RESPONSE")
    print(
        f"  peak_abs_error_deg={step['peak_abs_error_deg']:.3f} "
        f"settle_time_s={step['settle_time_s']:.3f} "
        f"zero_crossings={step['zero_crossings']:.0f}"
    )
    for label, result in (("LOW", low), ("MEDIUM", medium), ("HIGH", high)):
        print(label)
        print(
            f"  speed_deg_s={result['speed_deg_s']:.3f} mean_abs_error_deg={result['mean_abs_error_deg']:.3f} "
            f"p95_abs_error_deg={result['p95_abs_error_deg']:.3f} rms_error_deg={result['rms_error_deg']:.3f}"
        )
        print(
            f"  mean_lag_s={result['mean_lag_s']:.3f} cmd_ratio={result['cmd_ratio']:.3f} "
            f"sign_flips={result['sign_flips']:.0f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

