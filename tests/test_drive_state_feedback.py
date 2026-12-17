"""D-10/D-11: DriveState feedback-filter tests.

Requires PyQt6 (DriveStateModel is a QObject). In this sandbox PyQt6's
native QtCore extension fails to load (DLL load error unrelated to this
change), so these tests are skipped here via importorskip; they are
expected to run on the real deployment environment where the application
itself runs.
"""

from __future__ import annotations

import pytest

pytest.importorskip("PyQt6.QtCore", reason="PyQt6 native extension unavailable in this environment")

from wcs_hmi.config import AppConfig  # noqa: E402
from wcs_hmi.model.drive_state import DriveStateModel  # noqa: E402
from wcs_hmi.telemetry.structs import TelemetryStructs  # noqa: E402
from wcs_hmi.wcs_log.event_log import EventLog  # noqa: E402


def make_model() -> DriveStateModel:
    cfg = AppConfig()
    structs = TelemetryStructs({})
    event_log = EventLog()
    return DriveStateModel(cfg, structs, event_log)


def test_jump_reject_accepts_sample_within_kinematic_allowance():
    model = make_model()
    axis = model.pan
    axis._feedback_prev_deg = 0.0
    axis._feedback_prev_time_ms = 1000
    max_rate = model.cfg.drive_pan.velocity
    dt_s = 0.1
    small_delta = max_rate * dt_s * 0.5  # well within allowance
    rejected = model._should_reject_feedback_sample(
        axis,
        actual_deg=small_delta,
        feedback_ms=1000 + int(dt_s * 1000),
        measured_velocity_deg_s=None,
        lcu_drv_timestamp_us=None,
        local_time_utc_us=None,
        source_tag="test",
    )
    assert rejected is False


def test_jump_reject_rejects_sample_outside_kinematic_allowance():
    model = make_model()
    axis = model.pan
    axis._feedback_prev_deg = 0.0
    axis._feedback_prev_time_ms = 1000
    dt_s = 0.05
    huge_delta = 90.0  # far beyond any plausible kinematic allowance in 50ms
    rejected = model._should_reject_feedback_sample(
        axis,
        actual_deg=huge_delta,
        feedback_ms=1000 + int(dt_s * 1000),
        measured_velocity_deg_s=None,
        lcu_drv_timestamp_us=None,
        local_time_utc_us=None,
        source_tag="test",
    )
    assert rejected is True


def test_jump_reject_allowance_tracks_config():
    """The kinematic allowance must track FeedbackFilterSection, not a fixed
    literal (D-10)."""
    model = make_model()
    axis_a = model.pan
    axis_a._feedback_prev_deg = 0.0
    axis_a._feedback_prev_time_ms = 1000
    dt_s = 0.05
    delta = 0.5

    model.cfg.feedback_filter.jump_reject_base_allowance_deg = 5.0
    model.cfg.feedback_filter.jump_reject_resolution_allowance_deg = 5.0
    accepted_with_wide_allowance = not model._should_reject_feedback_sample(
        axis_a,
        actual_deg=delta,
        feedback_ms=1000 + int(dt_s * 1000),
        measured_velocity_deg_s=None,
        lcu_drv_timestamp_us=None,
        local_time_utc_us=None,
        source_tag="test",
    )
    assert accepted_with_wide_allowance is True

    axis_b = model.tilt
    axis_b._feedback_prev_deg = 0.0
    axis_b._feedback_prev_time_ms = 1000
    model.cfg.feedback_filter.jump_reject_base_allowance_deg = 0.0
    model.cfg.feedback_filter.jump_reject_resolution_allowance_deg = 0.0
    model.cfg.feedback_filter.jump_reject_rate_margin_multiplier = 0.0
    model.cfg.feedback_filter.jump_reject_accel_margin_multiplier = 0.0
    rejected_with_tight_allowance = model._should_reject_feedback_sample(
        axis_b,
        actual_deg=delta,
        feedback_ms=1000 + int(dt_s * 1000),
        measured_velocity_deg_s=None,
        lcu_drv_timestamp_us=None,
        local_time_utc_us=None,
        source_tag="test",
    )
    assert rejected_with_tight_allowance is True


def test_velocity_fallback_substitutes_derived_velocity_when_speed_quantized_to_zero():
    model = make_model()
    axis = model.pan
    axis._feedback_prev_deg = 0.0
    axis._feedback_prev_time_ms = 1000
    axis._feedback_prev_velocity_deg_s = 0.0
    # Reported speed is 0.0 (quantization defect) but the angle advanced 0.3
    # deg in 0.1s -> derived velocity 3.0 deg/s, well above the substitution
    # gate, so the fallback should replace the zero.
    model._apply_feedback_sample(axis, 0.3, 1100, measured_velocity_deg_s=0.0)
    assert axis.feedback_velocity_deg_s is not None
    assert axis.feedback_velocity_deg_s > 1.0


def test_velocity_fallback_leaves_genuine_nonzero_speed_unmodified():
    model = make_model()
    axis = model.pan
    axis._feedback_prev_deg = 0.0
    axis._feedback_prev_time_ms = 1000
    axis._feedback_prev_velocity_deg_s = 0.0
    model._apply_feedback_sample(axis, 0.02, 1100, measured_velocity_deg_s=2.5)
    assert axis.feedback_velocity_deg_s == 2.5


def test_axis_state_target_does_not_seed_commanded_reference():
    model = make_model()
    axis = model.tilt
    applied = model._apply_axis_state_obj(
        axis,
        {
            "target_deg": 25.0,
            "target_pos": 25.0,
            "velocity": 1.0,
            "accel": 1.0,
            "decel": 1.0,
        },
    )
    assert applied is True
    assert axis.target_deg is not None
    assert axis.commanded_deg is None


def test_dio_limit_status_prefers_explicit_nested_limit_flags():
    model = make_model()

    class Meta:
        rx_time_ms = 1000
        topic_id = 1
        seq = 2
        timestamp_ms = 999

    applied = model._apply_lcu_telemetry_dio(
        Meta(),
        {
            "body": {
                "dio_connected": True,
                "di_bits": 0,
                "do_bits": 0,
                "limit_status": {
                    "valid": True,
                    "pan": {"min": True, "max": False},
                    "tilt": {"min": False, "max": True},
                },
            }
        },
    )

    assert applied is True
    assert model.pan.limit_min_active is True
    assert model.pan.limit_max_active is False
    assert model.tilt.limit_min_active is False
    assert model.tilt.limit_max_active is True
