from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample


CSV_COLUMNS = [
    "time_sec",
    "tracking_mode",
    "active_profile_name",
    "target_profile_name",
    "scheduler_reason",
    "pan_target_los_deg",
    "tilt_target_los_deg",
    "pan_mount_deg",
    "tilt_mount_deg",
    "pan_camera_error_deg",
    "tilt_camera_error_deg",
    "vector_error_deg",
    "vector_rate_deg_s",
    "vector_accel_deg_s2",
    "pan_vector_scale",
    "tilt_vector_scale",
    "pan_participates",
    "tilt_participates",
    "scheduled_kp_pan",
    "scheduled_kd_pan",
    "scheduled_ff_pan",
    "scheduled_rate_pan",
    "scheduled_accel_pan",
    "scheduled_jerk_pan",
    "scheduled_kp_tilt",
    "scheduled_kd_tilt",
    "scheduled_ff_tilt",
    "scheduled_rate_tilt",
    "scheduled_accel_tilt",
    "scheduled_jerk_tilt",
    "command_position_pan",
    "command_velocity_pan",
    "command_position_tilt",
    "command_velocity_tilt",
    "center_hold_active",
    "synchronized_dispatch",
]


def _target_state(name: str, t: float, linear_speed: float) -> tuple[float, float]:
    if name == "static_large_error":
        return -33.0, 12.0
    if name == "static_small_error":
        return 1.5, 0.5
    if name == "dynamic_linear":
        return linear_speed * t, 0.0
    if name == "ellipse":
        w = max(0.4, linear_speed / 3.0)
        return 6.0 * math.sin(w * t), 3.0 * math.cos(w * t)
    if name == "figure_8":
        w = max(0.4, linear_speed / 3.0)
        return 6.0 * math.sin(w * t), 3.0 * math.sin(2.0 * w * t)
    raise ValueError(f"unsupported scenario: {name}")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Offline scheduled tracking simulation harness.")
    parser.add_argument("--scenario", default="static_large_error")
    parser.add_argument("--duration", "--seconds", dest="duration", type=float, default=5.0)
    parser.add_argument("--out", "--output", dest="output", type=Path, default=Path("tracking_profile_sim.csv"))
    parser.add_argument("--linear-speed", type=float, default=7.0)
    parser.add_argument("--dt", type=float, default=0.02)
    return parser


def main() -> int:
    parser = _build_parser()
    args = parser.parse_args()

    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    controller = TrackingController(cfg)

    dt = max(0.005, float(args.dt))
    pan_pos = 0.0
    tilt_pos = 0.0
    pan_vel = 0.0
    tilt_vel = 0.0
    steps = max(1, int(float(args.duration) / dt))
    args.output.parent.mkdir(parents=True, exist_ok=True)

    with args.output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        for idx in range(steps):
            now = (idx + 1) * dt
            target_pan, target_tilt = _target_state(str(args.scenario), now, float(args.linear_speed))
            pan_error = target_pan - pan_pos
            tilt_error = target_tilt - tilt_pos
            result = controller.update(
                now_sec=now,
                sample=TrackingInputSample(
                    timestamp_sec=now,
                    pan_camera_error_deg=pan_error,
                    tilt_camera_error_deg=tilt_error,
                    target_valid=True,
                    tracker_confidence=1.0,
                ),
                pan_mount=MountAxisFeedback(angle_deg=pan_pos, rate_deg_s=pan_vel, timestamp_sec=now, stale=False),
                tilt_mount=MountAxisFeedback(angle_deg=tilt_pos, rate_deg_s=tilt_vel, timestamp_sec=now, stale=False),
            )
            writer.writerow(
                {
                    "time_sec": now,
                    "tracking_mode": result.mode.value,
                    "active_profile_name": result.profile_name,
                    "target_profile_name": result.scheduler.scheduler_state.target_profile_name if result.scheduler else result.profile_name,
                    "scheduler_reason": result.scheduler_reason,
                    "pan_target_los_deg": target_pan,
                    "tilt_target_los_deg": target_tilt,
                    "pan_mount_deg": pan_pos,
                    "tilt_mount_deg": tilt_pos,
                    "pan_camera_error_deg": pan_error,
                    "tilt_camera_error_deg": tilt_error,
                    "vector_error_deg": result.vector_error_deg,
                    "vector_rate_deg_s": result.vector_rate_deg_s,
                    "vector_accel_deg_s2": result.vector_accel_deg_s2,
                    "pan_vector_scale": result.pan_vector_scale,
                    "tilt_vector_scale": result.tilt_vector_scale,
                    "pan_participates": result.pan_participates,
                    "tilt_participates": result.tilt_participates,
                    "scheduled_kp_pan": result.pan.scheduled.gains_kp if result.pan.scheduled else 0.0,
                    "scheduled_kd_pan": result.pan.scheduled.gains_kd if result.pan.scheduled else 0.0,
                    "scheduled_ff_pan": result.pan.scheduled.ff_rate_scale if result.pan.scheduled else 0.0,
                    "scheduled_rate_pan": result.pan.scheduled.max_rate_deg_s if result.pan.scheduled else 0.0,
                    "scheduled_accel_pan": result.pan.scheduled.max_accel_deg_s2 if result.pan.scheduled else 0.0,
                    "scheduled_jerk_pan": result.pan.scheduled.max_jerk_deg_s3 if result.pan.scheduled else 0.0,
                    "scheduled_kp_tilt": result.tilt.scheduled.gains_kp if result.tilt.scheduled else 0.0,
                    "scheduled_kd_tilt": result.tilt.scheduled.gains_kd if result.tilt.scheduled else 0.0,
                    "scheduled_ff_tilt": result.tilt.scheduled.ff_rate_scale if result.tilt.scheduled else 0.0,
                    "scheduled_rate_tilt": result.tilt.scheduled.max_rate_deg_s if result.tilt.scheduled else 0.0,
                    "scheduled_accel_tilt": result.tilt.scheduled.max_accel_deg_s2 if result.tilt.scheduled else 0.0,
                    "scheduled_jerk_tilt": result.tilt.scheduled.max_jerk_deg_s3 if result.tilt.scheduled else 0.0,
                    "command_position_pan": result.pan.trajectory.command_position_deg,
                    "command_velocity_pan": result.pan.trajectory.command_velocity_deg_s,
                    "command_position_tilt": result.tilt.trajectory.command_position_deg,
                    "command_velocity_tilt": result.tilt.trajectory.command_velocity_deg_s,
                    "center_hold_active": bool(controller._center_hold_active["PAN"] or controller._center_hold_active["TILT"]),
                    "synchronized_dispatch": result.synchronized_dispatch,
                }
            )
            pan_vel = result.pan.trajectory.command_velocity_deg_s
            tilt_vel = result.tilt.trajectory.command_velocity_deg_s
            pan_pos = result.pan.trajectory.command_position_deg
            tilt_pos = result.tilt.trajectory.command_position_deg
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
