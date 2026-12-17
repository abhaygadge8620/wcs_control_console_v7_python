"""Tests for AppConfig defaults and validate() rules touched by the tracking refactor."""

from wcs_hmi.config import AppConfig


def test_default_config_validates_clean():
    cfg = AppConfig()
    assert cfg.validate() == []


def test_d01_default_rate_meets_requirement():
    cfg = AppConfig()
    assert cfg.vector_control.vector_max_rate_deg_s >= cfg.tracking.required_max_rate_deg_s
    assert cfg.tracking.required_max_rate_deg_s == 7.0


def test_d01_rate_below_requirement_fails_validate_with_actionable_message():
    cfg = AppConfig()
    cfg.vector_control.vector_max_rate_deg_s = 3.5
    errors = cfg.validate()
    assert any("vector_max_rate_deg_s" in e and "required_max_rate_deg_s" in e for e in errors)


def test_d02_angle_quantum_matches_documented_encoder_step():
    cfg = AppConfig()
    assert abs(cfg.quantization.angle_quantum_deg - 0.0879) < 1e-9
    assert cfg.quantization.min_effective_angle_deg >= cfg.quantization.angle_quantum_deg


def test_d04_degraded_timeout_must_be_less_than_lost_timeout():
    cfg = AppConfig()
    cfg.tracking.feedback_degraded_timeout_ms = 500
    cfg.tracking.feedback_lost_timeout_ms = 500
    errors = cfg.validate()
    assert any("feedback_degraded_timeout_ms" in e for e in errors)


def test_d04_default_timeouts_are_ordered():
    cfg = AppConfig()
    assert cfg.tracking.feedback_degraded_timeout_ms < cfg.tracking.feedback_lost_timeout_ms


def test_d05_direction_freeze_below_quantum_rejected():
    cfg = AppConfig()
    cfg.vector_settle.direction_freeze_below_error_deg = 0.01  # finer than one encoder step
    errors = cfg.validate()
    assert any("direction_freeze_below_error_deg" in e for e in errors)


def test_d05_direction_freeze_zero_rejected():
    cfg = AppConfig()
    cfg.vector_settle.direction_freeze_below_error_deg = 0.0
    errors = cfg.validate()
    assert any("direction_freeze_below_error_deg" in e for e in errors)


def test_config_roundtrip_preserves_new_sections(tmp_path):
    cfg = AppConfig()
    path = tmp_path / "roundtrip.ini"
    cfg.save(str(path))
    loaded = AppConfig.load(str(path))
    assert loaded.validate() == []
    assert loaded.command_dispatch.vector_window_ms == cfg.command_dispatch.vector_window_ms
    assert loaded.feedback_filter.jump_reject_base_allowance_deg == cfg.feedback_filter.jump_reject_base_allowance_deg
    assert loaded.tracking.required_max_rate_deg_s == cfg.tracking.required_max_rate_deg_s


def test_live_config_ini_validates_clean():
    cfg = AppConfig.load(str((__import__("pathlib").Path(__file__).resolve().parents[1] / "config.ini")))
    assert cfg.validate() == []
