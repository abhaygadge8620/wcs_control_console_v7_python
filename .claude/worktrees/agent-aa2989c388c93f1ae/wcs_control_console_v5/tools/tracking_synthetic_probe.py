from __future__ import annotations

from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample


def _target_los(name: str, t: float) -> tuple[float, bool]:
    if name == "static":
        return 5.0, True
    if name == "ramp_1":
        return 1.0 * t, True
    if name == "ramp_5":
        return 5.0 * t, True
    if name == "ramp_10":
        return 10.0 * t, True
    if name == "ramp_20":
        return 20.0 * t, True
    if name == "ramp_40":
        return 40.0 * t, True
    if name == "stop":
        return (10.0 * min(t, 1.0)), True
    if name == "reversal":
        rate = 12.0 if t < 1.0 else -12.0
        offset = 0.0 if t < 1.0 else 24.0
        return offset + (rate * (t if t < 1.0 else (t - 1.0))), True
    if name == "temporary_loss":
        return 8.0 * t, not (0.8 <= t <= 1.2)
    raise ValueError(f"Unknown scenario: {name}")


def _run_scenario(name: str, *, dt: float = 0.02, duration_sec: float = 2.0) -> None:
    cfg = AppConfig()
    controller = TrackingController(cfg)
    mount_angle = 0.0
    mount_rate = 0.0

    print(f"\n=== {name} ===")
    print("t, los_deg, valid, cam_err_deg, cmd_pos_deg, cmd_vel_deg_s, cmd_acc_deg_s2, follow_err_deg, state")
    for step in range(int(duration_sec / dt) + 1):
        t = step * dt
        los_deg, valid = _target_los(name, t)
        camera_error_deg = los_deg - mount_angle
        sample = TrackingInputSample(
            timestamp_sec=t,
            pan_camera_error_deg=camera_error_deg,
            tilt_camera_error_deg=0.0,
            target_valid=valid,
            tracker_confidence=1.0 if valid else 0.0,
        )
        result = controller.update(
            now_sec=t,
            sample=sample,
            pan_mount=MountAxisFeedback(angle_deg=mount_angle, rate_deg_s=mount_rate, timestamp_sec=t, stale=False),
            tilt_mount=MountAxisFeedback(angle_deg=0.0, rate_deg_s=0.0, timestamp_sec=t, stale=False),
        )
        mount_angle = result.pan.trajectory.command_position_deg
        mount_rate = result.pan.trajectory.command_velocity_deg_s
        if step % max(1, int(0.1 / dt)) == 0:
            print(
                f"{t:0.2f}, {los_deg:0.3f}, {int(valid)}, {camera_error_deg:0.3f}, "
                f"{result.pan.trajectory.command_position_deg:0.3f}, "
                f"{result.pan.trajectory.command_velocity_deg_s:0.3f}, "
                f"{result.pan.trajectory.command_accel_deg_s2:0.3f}, "
                f"{result.pan.following_error_deg:0.3f}, {result.reason}"
            )


def main() -> None:
    for scenario in (
        "static",
        "ramp_1",
        "ramp_5",
        "ramp_10",
        "ramp_20",
        "ramp_40",
        "stop",
        "reversal",
        "temporary_loss",
    ):
        _run_scenario(scenario)


if __name__ == "__main__":
    main()
