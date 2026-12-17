from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from wcs_hmi.config import AppConfig, TrackingProfileSection


class ReadinessMode(str, Enum):
    BENCH = "bench"
    GUARDED_HEAVY_MOUNT = "guarded-heavy-mount"
    PRODUCTION = "production"


SUSPICIOUS_FEEDBACK_TOKENS = (
    "target_pos",
    "target_position",
    "command_pos",
    "commanded",
    "setpoint",
    "target",
)

REQUIRED_PRODUCTION_SECTIONS = {
    "tracking_scheduler",
    "tracking_profile_static_acquire",
    "tracking_profile_static_settle",
    "tracking_profile_static_hold",
    "tracking_profile_dynamic_0_7",
    "tracking_profile_dynamic_7_15",
    "tracking_profile_dynamic_15_40",
    "tracking_profile_reversal_curved",
}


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
    scheduler_enabled = bool(cfg.tracking_scheduler.enabled)
    high_speed_enabled = bool(cfg.tracking_scheduler.high_speed_enabled)
    dynamic_15_40_enabled = bool(cfg.tracking_profile_dynamic_15_40.enabled)
    suspicious_feedback = _feedback_paths_are_suspicious(cfg)
    override_allowed = bool(cfg.telemetry.allow_target_pos_as_actual_feedback)

    if scheduler_enabled:
        messages.append(("INFO", "Tracking scheduler enabled. Scheduled tracking profiles active."))
    else:
        messages.append(
            (
                "WARN",
                "Tracking scheduler is disabled. System is running legacy single-profile visual-servo behaviour. "
                "This is not the production scheduled-profile controller.",
            )
        )
    if high_speed_enabled:
        messages.append(
            (
                "WARN",
                "HIGH SPEED TRACKING ENABLED. DYNAMIC_15_40 may be selected. This requires measured latency, "
                "true actual feedback, verified drive envelope and safety exclusion controls.",
            )
        )
    if dynamic_15_40_enabled and (not high_speed_enabled):
        messages.append(
            (
                "WARN",
                "DYNAMIC_15_40 profile is enabled in config but high_speed_enabled=false. High-speed profile will "
                "not be selected.",
            )
        )
    if high_speed_enabled and (not dynamic_15_40_enabled):
        messages.append(
            (
                "WARN",
                "high_speed_enabled=true but DYNAMIC_15_40 profile is disabled. High-speed mode will not be selected.",
            )
        )
    if suspicious_feedback:
        messages.append(
            (
                "WARN",
                "Actual feedback path appears to reference target/commanded position. Confirm true measured "
                "resolver/CAN feedback before production tuning.",
            )
        )
    if suspicious_feedback and override_allowed:
        messages.append(
            (
                "WARN",
                "allow_target_pos_as_actual_feedback=true explicitly accepts a suspicious actual feedback path. "
                "This is not recommended for production.",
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


def _moving_profiles(cfg: AppConfig) -> tuple[tuple[str, TrackingProfileSection], ...]:
    return (
        ("dynamic_0_7", cfg.tracking_profile_dynamic_0_7),
        ("dynamic_7_15", cfg.tracking_profile_dynamic_7_15),
        ("dynamic_15_40", cfg.tracking_profile_dynamic_15_40),
        ("reversal_curved", cfg.tracking_profile_reversal_curved),
    )


def _production_section_check(cfg: AppConfig) -> ProductionCheckResult:
    present_sections = {section.lower() for section in getattr(cfg, "loaded_sections", set())}
    missing = sorted(REQUIRED_PRODUCTION_SECTIONS - present_sections)
    if not missing:
        return _result("required_scheduler_sections", "PASS", "Required scheduler/profile sections are present.")
    return _result(
        "required_scheduler_sections",
        "FAIL",
        "Missing required scheduler/profile sections: " + ", ".join(missing),
    )


def run_tracking_production_checks(
    cfg: AppConfig,
    mode: str | ReadinessMode = ReadinessMode.PRODUCTION,
) -> list[ProductionCheckResult]:
    mode = mode if isinstance(mode, ReadinessMode) else ReadinessMode(mode)
    results: list[ProductionCheckResult] = []
    moving_profiles = _moving_profiles(cfg)

    scheduler_enabled = bool(cfg.tracking_scheduler.enabled)
    high_speed_enabled = bool(cfg.tracking_scheduler.high_speed_enabled)
    dynamic_15_40_enabled = bool(cfg.tracking_profile_dynamic_15_40.enabled)
    max_error = float(cfg.tracking_input.max_usable_camera_error_deg)
    static_acquire = cfg.tracking_profile_static_acquire
    dynamic_0_7 = cfg.tracking_profile_dynamic_0_7

    if mode is ReadinessMode.BENCH:
        scheduler_status = "PASS" if scheduler_enabled else "WARN"
        scheduler_message = (
            "tracking_scheduler.enabled=true."
            if scheduler_enabled
            else "tracking_scheduler.enabled=false; bench mode allows legacy single-profile operation."
        )
    else:
        scheduler_status = "PASS" if scheduler_enabled else "FAIL"
        scheduler_message = "tracking_scheduler.enabled must be true for scheduled-profile operation."
    results.append(_result("scheduler_enabled", scheduler_status, scheduler_message))

    max_error_ok = max_error > 0.0
    results.append(
        _result(
            "max_usable_camera_error_deg",
            "PASS" if max_error_ok else "FAIL",
            f"max_usable_camera_error_deg={max_error:.3f}; live tracking must use a non-zero usable camera error limit.",
        )
    )
    results.append(
        _result(
            "high_speed_enabled",
            "PASS" if not high_speed_enabled else "FAIL",
            "high_speed_enabled must remain false for bench, guarded heavy-mount, and production readiness.",
        )
    )
    results.append(
        _result(
            "dynamic_15_40_default_disabled",
            "PASS" if not dynamic_15_40_enabled else "FAIL",
            "DYNAMIC_15_40 must remain disabled by default.",
        )
    )
    results.append(_check_feedback_paths(cfg, mode))

    if mode is ReadinessMode.PRODUCTION:
        results.append(_production_section_check(cfg))

    if mode is ReadinessMode.BENCH:
        return results

    results.append(
        _result(
            "static_acquire_center_hold",
            "PASS" if not bool(static_acquire.center_hold_allowed) else "FAIL",
            "STATIC_ACQUIRE must keep center_hold_allowed=false.",
        )
    )
    results.append(
        _result(
            "dynamic_0_7_center_hold",
            "PASS" if not bool(dynamic_0_7.center_hold_allowed) else "FAIL",
            "DYNAMIC_0_7 must keep center_hold_allowed=false.",
        )
    )
    results.append(
        _result(
            "static_acquire_vector_coordination",
            "PASS" if bool(static_acquire.vector_coordination_enabled) else "FAIL",
            "STATIC_ACQUIRE must keep vector_coordination_enabled=true.",
        )
    )
    results.append(
        _result(
            "static_acquire_synchronized_dispatch",
            "PASS" if bool(static_acquire.synchronized_dispatch) else "FAIL",
            "STATIC_ACQUIRE must keep synchronized_dispatch=true.",
        )
    )

    static_ff_pan = float(static_acquire.ff_rate_scale_pan)
    static_ff_status = "PASS" if static_ff_pan <= 0.10 else ("WARN" if mode is ReadinessMode.GUARDED_HEAVY_MOUNT else "FAIL")
    results.append(
        _result(
            "static_acquire_ff_rate_scale",
            static_ff_status,
            f"STATIC_ACQUIRE ff_rate_scale_pan={static_ff_pan:.3f}; guarded/production tuning expects <= 0.10.",
        )
    )

    dynamic_ff_pan = float(dynamic_0_7.ff_rate_scale_pan)
    dynamic_ff_status = "PASS" if dynamic_ff_pan >= 0.90 else ("WARN" if mode is ReadinessMode.GUARDED_HEAVY_MOUNT else "FAIL")
    results.append(
        _result(
            "dynamic_0_7_ff_rate_scale",
            dynamic_ff_status,
            f"DYNAMIC_0_7 ff_rate_scale_pan={dynamic_ff_pan:.3f}; guarded/production tuning expects >= 0.90.",
        )
    )

    moving_follow_ok = all(float(profile.max_following_error_deg) >= 2.2 for _, profile in moving_profiles)
    results.append(
        _result(
            "moving_profile_following_error",
            "PASS" if moving_follow_ok else "FAIL",
            "All moving profiles must keep max_following_error_deg >= 2.2.",
        )
    )

    moving_limits_ok = all(
        float(profile.max_pan_rate_deg_s) > 0.0
        and float(profile.max_pan_accel_deg_s2) > 0.0
        and float(profile.max_pan_jerk_deg_s3) > 0.0
        and float(profile.max_tilt_rate_deg_s) > 0.0
        and float(profile.max_tilt_accel_deg_s2) > 0.0
        and float(profile.max_tilt_jerk_deg_s3) > 0.0
        for _, profile in moving_profiles
    )
    results.append(
        _result(
            "moving_profile_limits_positive",
            "PASS" if moving_limits_ok else "FAIL",
            "All moving profiles must keep positive pan/tilt rate, accel, and jerk limits.",
        )
    )

    return results
