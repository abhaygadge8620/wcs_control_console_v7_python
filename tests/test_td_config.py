"""TD config: defaults, load/save round trip, validation and in-place persistence."""

from pathlib import Path

from wcs_hmi.config import AppConfig, td_config_errors, update_ini_keys


def test_defaults_are_safe_and_valid():
    cfg = AppConfig()
    td = cfg.target_designator
    assert td.feature_enabled is False
    assert td.drive_output_enabled is False
    assert td.dry_run is True
    assert td.td_on is False
    assert td.mode == "AUTONOMOUS"
    assert td.panel_button_id == 82
    assert cfg.td_receiver.port == 0 and cfg.td_receiver.enabled is False
    assert (cfg.td_diagnostics.multicast_group, cfg.td_diagnostics.multicast_port) == ("239.255.2.10", 50110)
    assert td_config_errors(cfg) == []


def test_load_without_td_sections_uses_defaults(tmp_path):
    path = tmp_path / "legacy.ini"
    path.write_text("[app]\nsimulated_telemetry = true\n", encoding="utf-8")
    cfg = AppConfig.load(str(path))
    assert cfg.target_designator.feature_enabled is False
    assert cfg.td_reference.orig_latitude is None
    assert td_config_errors(cfg) == []


def test_round_trip_preserves_td_values(tmp_path):
    cfg = AppConfig()
    cfg.target_designator.feature_enabled = True
    cfg.target_designator.mode = "CENTRALISED"
    cfg.target_designator.td_on = True
    cfg.td_receiver.enabled = True
    cfg.td_receiver.port = 50200
    cfg.td_receiver.multicast_group = "239.255.2.20"
    cfg.td_reference.ref_latitude = -33.5
    cfg.td_reference.ref_longitude = 151.25
    cfg.td_reference.ref_altitude_m = 12.5
    path = tmp_path / "rt.ini"
    cfg.save(str(path))
    loaded = AppConfig.load(str(path))
    assert loaded.target_designator.mode == "CENTRALISED"
    assert loaded.target_designator.td_on is True
    assert loaded.td_receiver.port == 50200
    assert loaded.td_reference.ref_latitude == -33.5
    assert loaded.td_reference.orig_latitude is None  # empty stays "not set"
    assert loaded.validate() == []


def _errors_after(mutator):
    cfg = AppConfig()
    mutator(cfg)
    return td_config_errors(cfg)


def test_invalid_values_are_reported():
    assert any("mode" in e for e in _errors_after(lambda c: setattr(c.target_designator, "mode", "MANUAL")))
    assert any("port" in e for e in _errors_after(lambda c: setattr(c.td_receiver, "port", 70000)))
    assert any("multicast" in e for e in _errors_after(lambda c: setattr(c.td_diagnostics, "multicast_group", "10.0.0.1")))
    assert any("whole number" in e for e in _errors_after(lambda c: setattr(c.target_designator, "pan_velocity", 5.5)))
    assert any("exceeds" in e for e in _errors_after(lambda c: setattr(c.target_designator, "pan_velocity", 99.0)))
    assert any("> 0" in e for e in _errors_after(lambda c: setattr(c.target_designator, "tilt_accel", 0.0)))
    assert any("arrival_tolerance" in e for e in _errors_after(lambda c: setattr(c.target_designator, "arrival_tolerance_deg", 0.01)))
    assert any("bind_ip" in e for e in _errors_after(lambda c: setattr(c.td_receiver, "bind_ip", "999.1.1.1")))


def test_partial_and_out_of_range_positions_rejected():
    def partial(c):
        c.td_reference.static_latitude = 10.0

    def bad_lat(c):
        c.td_reference.static_latitude, c.td_reference.static_longitude, c.td_reference.static_altitude_m = 95.0, 0.0, 0.0

    assert any("together" in e for e in _errors_after(partial))
    assert any("latitude" in e for e in _errors_after(bad_lat))


def test_multicast_receiver_requires_group_when_enabled():
    def enable(c):
        c.td_receiver.enabled = True
        c.td_receiver.port = 50200

    assert any("multicast_group is required" in e for e in _errors_after(enable))


def test_invalid_td_values_block_save(tmp_path):
    cfg = AppConfig()
    cfg.target_designator.mode = "BOGUS"
    try:
        cfg.save(str(tmp_path / "x.ini"))
    except ValueError as exc:
        assert "TD CONFIG INVALID" in str(exc)
    else:
        raise AssertionError("save must refuse invalid TD config")


def test_update_ini_keys_preserves_comments_and_other_sections(tmp_path):
    path = tmp_path / "c.ini"
    original = (
        "; site comment\n"
        "[app]\n"
        "log_dir = logs  \n"
        "\n"
        "[target_designator]\n"
        "# keep me\n"
        "feature_enabled = true\n"
        "td_on = false\n"
        "mode = CENTRALISED\n"
        "\n"
        "[custom_unknown]\n"
        "x = 1\n"
    )
    path.write_text(original, encoding="utf-8")
    update_ini_keys(str(path), "target_designator", {"td_on": "true"})
    text = path.read_text(encoding="utf-8")
    assert text == original.replace("td_on = false", "td_on = true")
    cfg = AppConfig.load(str(path))
    assert cfg.target_designator.td_on is True


def test_update_ini_keys_appends_missing_key_and_section(tmp_path):
    path = tmp_path / "c.ini"
    path.write_text("[app]\nlog_dir = logs\n", encoding="utf-8")
    update_ini_keys(str(path), "target_designator", {"td_on": "true"})
    assert AppConfig.load(str(path)).target_designator.td_on is True
    update_ini_keys(str(path), "target_designator", {"mode": "CENTRALISED"})
    loaded = AppConfig.load(str(path))
    assert loaded.target_designator.td_on is True and loaded.target_designator.mode == "CENTRALISED"
    assert "log_dir = logs" in path.read_text(encoding="utf-8")


def test_live_config_has_td_sections_and_safe_defaults():
    cfg_path = Path(__file__).resolve().parents[1] / "config.ini"
    cfg = AppConfig.load(str(cfg_path))
    assert cfg.has_loaded_section("target_designator")
    assert cfg.target_designator.drive_output_enabled is False
    assert cfg.target_designator.dry_run is True
    assert td_config_errors(cfg) == []
