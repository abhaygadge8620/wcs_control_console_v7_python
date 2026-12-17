from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from wcs_hmi.config import AppConfig


class ReadinessMode(str, Enum):
    BENCH = "bench"
    GUARDED_HEAVY_MOUNT = "guarded-heavy-mount"
    PRODUCTION = "production"


SUSPICIOUS_FEEDBACK_TOKENS = ("target_pos", "target_position", "command_pos", "commanded", "setpoint", "target")


@dataclass
class ProductionCheckResult:
    name: str
    status: str
    message: str


def _result(name: str, status: str, message: str) -> ProductionCheckResult:
    return ProductionCheckResult(name=name, status=status, message=message)


def is_suspicious_actual_feedback_path(path: str) -> bool:
    normalized = str(path or "").strip().lower()
    return any(token in normalized for token in SUSPICIOUS_FEEDBACK_TOKENS)


def _feedback_paths_are_suspicious(cfg: AppConfig) -> bool:
    return is_suspicious_actual_feedback_path(cfg.telemetry.pan_actual_deg_path) or is_suspicious_actual_feedback_path(
        cfg.telemetry.tilt_actual_deg_path
    )


def build_tracking_startup_messages(cfg: AppConfig) -> list[tuple[str, str]]:
    messages: list[tuple[str, str]] = []
    suspicious_feedback = _feedback_paths_are_suspicious(cfg)
    override_allowed = bool(cfg.telemetry.allow_target_pos_as_actual_feedback)

    messages.append(("INFO", "Tracker architecture = visual-rate trajectory"))
    messages.append(("INFO", f"PAN tracker feedback source = measured angle_feedback_deg; fallback path = {cfg.telemetry.pan_actual_deg_path}"))
    messages.append(("INFO", f"TILT tracker feedback source = measured angle_feedback_deg; fallback path = {cfg.telemetry.tilt_actual_deg_path}"))
    messages.append(("INFO", f"PAN actual path = {cfg.telemetry.pan_actual_deg_path}"))
    messages.append(("INFO", f"TILT actual path = {cfg.telemetry.tilt_actual_deg_path}"))
    messages.append(
        (
            "INFO",
            "Optical-safe trajectory limits loaded: "
            f"pan_rate={float(cfg.tracking_trajectory.max_pan_rate_deg_s):.2f}deg/s "
            f"tilt_rate={float(cfg.tracking_trajectory.max_tilt_rate_deg_s):.2f}deg/s "
            f"pan_accel={float(cfg.tracking_trajectory.max_pan_accel_deg_s2):.2f}deg/s2 "
            f"tilt_accel={float(cfg.tracking_trajectory.max_tilt_accel_deg_s2):.2f}deg/s2 "
            f"pan_jerk={float(cfg.tracking_trajectory.max_pan_jerk_deg_s3):.2f}deg/s3 "
            f"tilt_jerk={float(cfg.tracking_trajectory.max_tilt_jerk_deg_s3):.2f}deg/s3 "
            f"max_follow={float(cfg.tracking_trajectory.max_following_error_deg):.2f}deg",
        )
    )
    if suspicious_feedback:
        messages.append(
            (
                "WARN",
                "Tracker actual feedback path contains suspicious target/command/setpoint terms. "
                "Tracker motion will require measured angle_feedback_deg at runtime.",
            )
        )
    if suspicious_feedback and override_allowed:
        messages.append(
            (
                "WARN",
                "allow_target_pos_as_actual_feedback=true explicitly accepts a suspicious actual feedback path.",
            )
        )
    return messages


def _check_feedback_paths(cfg: AppConfig, mode: ReadinessMode) -> ProductionCheckResult:
    suspicious_feedback = _feedback_paths_are_suspicious(cfg)
    override_allowed = bool(cfg.telemetry.allow_target_pos_as_actual_feedback)
    if not suspicious_feedback:
        return _result(
            "actual_feedback_paths",
            "PASS",
            "Actual feedback paths do not appear to reference target or commanded position fields.",
        )
    if mode is ReadinessMode.BENCH:
        return _result(
            "actual_feedback_paths",
            "WARN",
            "Actual feedback path appears to reference target_pos or commanded position. Production tuning requires "
            "true measured resolver/CAN feedback. Configure pan_actual_deg_path and tilt_actual_deg_path to measured "
            "angle feedback before guarded heavy-mount trials.",
        )
    if override_allowed and mode is ReadinessMode.GUARDED_HEAVY_MOUNT:
        return _result(
            "actual_feedback_paths",
            "WARN",
            "Suspicious actual feedback path explicitly overridden by allow_target_pos_as_actual_feedback=true. "
            "This may be acceptable for bench work but is not recommended for production.",
        )
    return _result(
        "actual_feedback_paths",
        "FAIL",
        "Actual feedback path appears to reference target_pos or commanded position. Production tuning requires true "
        "measured resolver/CAN feedback. Configure pan_actual_deg_path and tilt_actual_deg_path to measured angle "
        "feedback before guarded heavy-mount trials.",
    )


def run_tracking_production_checks(
    cfg: AppConfig,
    mode: str | ReadinessMode = ReadinessMode.PRODUCTION,
) -> list[ProductionCheckResult]:
    mode = mode if isinstance(mode, ReadinessMode) else ReadinessMode(mode)
    results: list[ProductionCheckResult] = []
    max_error = float(cfg.tracking_input.max_usable_camera_error_deg)
    results.append(_result("tracking_architecture", "PASS", "Single visual-rate trajectory path is active."))

    max_error_ok = max_error > 0.0
    results.append(
        _result(
            "max_usable_camera_error_deg",
            "PASS" if max_error_ok else "FAIL",
            f"max_usable_camera_error_deg={max_error:.3f}; live tracking must use a non-zero usable camera error limit.",
        )
    )
    results.append(_check_feedback_paths(cfg, mode))
    moving_follow_ok = float(cfg.tracking_trajectory.max_following_error_deg) > 0.0
    results.append(
        _result(
            "max_following_error_deg",
            "PASS" if moving_follow_ok else "FAIL",
            f"tracking_trajectory.max_following_error_deg={float(cfg.tracking_trajectory.max_following_error_deg):.3f}; must stay positive.",
        )
    )
    moving_limits_ok = (
        float(cfg.tracking_trajectory.max_pan_rate_deg_s) > 0.0
        and float(cfg.tracking_trajectory.max_pan_accel_deg_s2) > 0.0
        and float(cfg.tracking_trajectory.max_pan_jerk_deg_s3) > 0.0
        and float(cfg.tracking_trajectory.max_tilt_rate_deg_s) > 0.0
        and float(cfg.tracking_trajectory.max_tilt_accel_deg_s2) > 0.0
        and float(cfg.tracking_trajectory.max_tilt_jerk_deg_s3) > 0.0
        and float(cfg.tracking_trajectory.max_vector_rate_deg_s) > 0.0
        and float(cfg.tracking_trajectory.max_vector_accel_deg_s2) > 0.0
        and float(cfg.tracking_trajectory.max_vector_jerk_deg_s3) > 0.0
    )
    results.append(
        _result(
            "trajectory_limits_positive",
            "PASS" if moving_limits_ok else "FAIL",
            "Pan/tilt/vector rate, accel, and jerk limits must stay positive.",
        )
    )

    return results
