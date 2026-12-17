from pathlib import Path

from wcs_hmi.config import AppConfig


def test_scheduled_profile_config_round_trip(tmp_path: Path) -> None:
    cfg = AppConfig()
    cfg.tracking_scheduler.enabled = True
    cfg.tracking_scheduler.high_speed_enabled = False
    cfg.telemetry.allow_target_pos_as_actual_feedback = True
    cfg.tracking_scheduler.reversal_min_rate_deg_s = 1.25
    cfg.tracking_scheduler.reversal_min_accel_deg_s2 = 2.75
    cfg.tracking_scheduler.curvature_min_rate_deg_s = 1.5
    cfg.tracking_scheduler.min_vector_axis_scale = 0.07
    cfg.tracking_scheduler.min_vector_axis_error_deg = 0.08
    cfg.tracking_center_hold.max_mount_rate_deg_s = 0.2
    cfg.tracking_center_hold.max_los_rate_deg_s = 0.3
    cfg.tracking_profile_static_acquire.kp_pan = 1.6
    cfg.tracking_profile_static_acquire.max_vector_rate_deg_s = 19.0
    cfg.tracking_profile_static_acquire.vector_coordination_enabled = True
    cfg.tracking_profile_static_settle.kd_pan = 0.95
    cfg.tracking_profile_dynamic_0_7.ff_rate_scale_pan = 0.96
    cfg.tracking_profile_dynamic_7_15.beta_pan = 0.14
    cfg.tracking_profile_dynamic_15_40.enabled = False
    cfg.tracking_profile_reversal_curved.reversal_ff_rate_scale = 0.22

    path = tmp_path / "config.ini"
    cfg.save(str(path))
    loaded = AppConfig.load(str(path))

    assert loaded.tracking_scheduler.enabled is True
    assert loaded.tracking_scheduler.high_speed_enabled is False
    assert loaded.telemetry.allow_target_pos_as_actual_feedback is True
    assert loaded.tracking_scheduler.reversal_min_rate_deg_s == 1.25
    assert loaded.tracking_scheduler.reversal_min_accel_deg_s2 == 2.75
    assert loaded.tracking_scheduler.curvature_min_rate_deg_s == 1.5
    assert loaded.tracking_scheduler.min_vector_axis_scale == 0.07
    assert loaded.tracking_scheduler.min_vector_axis_error_deg == 0.08
    assert loaded.tracking_center_hold.max_mount_rate_deg_s == 0.2
    assert loaded.tracking_center_hold.max_los_rate_deg_s == 0.3
    assert loaded.tracking_profile_static_acquire.kp_pan == 1.6
    assert loaded.tracking_profile_static_acquire.max_vector_rate_deg_s == 19.0
    assert loaded.tracking_profile_static_acquire.vector_coordination_enabled is True
    assert loaded.tracking_profile_static_settle.kd_pan == 0.95
    assert loaded.tracking_profile_dynamic_0_7.ff_rate_scale_pan == 0.96
    assert loaded.tracking_profile_dynamic_7_15.beta_pan == 0.14
    assert loaded.tracking_profile_dynamic_15_40.enabled is False
    assert loaded.tracking_profile_reversal_curved.reversal_ff_rate_scale == 0.22


def test_old_config_without_scheduler_sections_still_loads(tmp_path: Path) -> None:
    path = tmp_path / "legacy.ini"
    path.write_text("[tracking_input]\nmax_usable_camera_error_deg = 12.0\n", encoding="utf-8")

    loaded = AppConfig.load(str(path))

    assert loaded.tracking_scheduler.enabled is False
    assert loaded.tracking_profile_dynamic_15_40.enabled is False
    assert "tracking_scheduler" not in loaded.loaded_sections
