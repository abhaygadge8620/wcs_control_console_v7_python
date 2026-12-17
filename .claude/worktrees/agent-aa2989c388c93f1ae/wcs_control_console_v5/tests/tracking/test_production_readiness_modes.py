from __future__ import annotations

from pathlib import Path

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.production_check import (
    REQUIRED_PRODUCTION_SECTIONS,
    ReadinessMode,
    build_tracking_startup_messages,
    run_tracking_production_checks,
)


def _status_map(cfg: AppConfig, mode: ReadinessMode) -> dict[str, str]:
    return {result.name: result.status for result in run_tracking_production_checks(cfg, mode=mode)}


def _guarded_ready_config() -> AppConfig:
    cfg = AppConfig()
    cfg.loaded_sections = set(REQUIRED_PRODUCTION_SECTIONS)
    cfg.tracking_scheduler.enabled = True
    cfg.tracking_scheduler.high_speed_enabled = False
    cfg.tracking_input.max_usable_camera_error_deg = 12.0
    cfg.telemetry.pan_actual_deg_path = "axes.PAN.state.actual_position_deg"
    cfg.telemetry.tilt_actual_deg_path = "axes.TILT.state.actual_position_deg"
    cfg.telemetry.allow_target_pos_as_actual_feedback = False
    cfg.tracking_profile_dynamic_15_40.enabled = False
    return cfg


def test_unsafe_legacy_config_fails_in_bench_and_production(tmp_path: Path) -> None:
    path = tmp_path / "legacy.ini"
    path.write_text("[tracking_input]\nmax_usable_camera_error_deg = 0\n", encoding="utf-8")
    cfg = AppConfig.load(str(path))

    bench = _status_map(cfg, ReadinessMode.BENCH)
    production = _status_map(cfg, ReadinessMode.PRODUCTION)

    assert bench["scheduler_enabled"] == "WARN"
    assert bench["max_usable_camera_error_deg"] == "FAIL"
    assert production["scheduler_enabled"] == "FAIL"
    assert production["max_usable_camera_error_deg"] == "FAIL"


def test_guarded_heavy_mount_config_passes_with_measured_feedback() -> None:
    cfg = _guarded_ready_config()

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert all(status == "PASS" for status in guarded.values())


def test_suspicious_feedback_path_warns_on_bench_and_fails_elsewhere() -> None:
    cfg = _guarded_ready_config()
    cfg.telemetry.pan_actual_deg_path = "axes.PAN.state.target_pos"
    cfg.telemetry.tilt_actual_deg_path = "axes.TILT.state.target_pos"

    bench = _status_map(cfg, ReadinessMode.BENCH)
    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)
    production = _status_map(cfg, ReadinessMode.PRODUCTION)

    assert bench["actual_feedback_paths"] == "WARN"
    assert guarded["actual_feedback_paths"] == "FAIL"
    assert production["actual_feedback_paths"] == "FAIL"


def test_high_speed_enabled_fails_guarded_and_production() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_scheduler.high_speed_enabled = True

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)
    production = _status_map(cfg, ReadinessMode.PRODUCTION)

    assert guarded["high_speed_enabled"] == "FAIL"
    assert production["high_speed_enabled"] == "FAIL"


def test_dynamic_15_40_enabled_fails_guarded_mode() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_profile_dynamic_15_40.enabled = True

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert guarded["dynamic_15_40_default_disabled"] == "FAIL"


def test_static_acquire_center_hold_true_fails_guarded_mode() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_profile_static_acquire.center_hold_allowed = True

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert guarded["static_acquire_center_hold"] == "FAIL"


def test_dynamic_0_7_center_hold_true_fails_guarded_mode() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_profile_dynamic_0_7.center_hold_allowed = True

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert guarded["dynamic_0_7_center_hold"] == "FAIL"


def test_static_acquire_vector_coordination_false_fails_guarded_mode() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_profile_static_acquire.vector_coordination_enabled = False

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert guarded["static_acquire_vector_coordination"] == "FAIL"


def test_static_acquire_synchronized_dispatch_false_fails_guarded_mode() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_profile_static_acquire.synchronized_dispatch = False

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert guarded["static_acquire_synchronized_dispatch"] == "FAIL"


def test_moving_profile_following_error_below_threshold_fails_guarded_mode() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_profile_dynamic_7_15.max_following_error_deg = 2.1

    guarded = _status_map(cfg, ReadinessMode.GUARDED_HEAVY_MOUNT)

    assert guarded["moving_profile_following_error"] == "FAIL"


def test_startup_messages_cover_scheduler_feedback_and_override_warnings() -> None:
    cfg = _guarded_ready_config()
    cfg.tracking_scheduler.enabled = False
    cfg.telemetry.pan_actual_deg_path = "axes.PAN.state.target_pos"
    cfg.telemetry.allow_target_pos_as_actual_feedback = True

    messages = build_tracking_startup_messages(cfg)
    rendered = [message for _, message in messages]

    assert any("legacy single-profile" in message for message in rendered)
    assert any("target/commanded position" in message for message in rendered)
    assert any("allow_target_pos_as_actual_feedback=true" in message for message in rendered)
