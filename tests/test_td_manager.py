"""TD manager workflow: modes, review dedup, accept/reject, interlocks, dry-run, toggle."""

import json

from tests.td_helpers import FakeClock, FakeDrive, make_manager, td_config

from wcs_hmi.td.models import TdState
from wcs_hmi.td.parser import TargetParser


class Btn:
    def __init__(self, value):
        self.value = value


def feed(manager, clock, *records):
    parser = TargetParser()
    out = []
    for rec in records:
        rec = dict(rec)
        rec.setdefault("timestamp", clock.now)
        parsed, errors = parser.parse(json.dumps(rec).encode(), clock.now)
        assert errors == [], errors
        out.extend(parsed)
    manager.ingest(out)


def setup(**cfg_kwargs):
    clock = FakeClock()
    drive = FakeDrive(pan=0.0, tilt=0.0)
    cfg = td_config(**cfg_kwargs)
    manager = make_manager(cfg, drive, clock)
    reviews, closed = [], []
    manager.review_requested.connect(reviews.append)
    manager.review_closed.connect(lambda s, r, reason: closed.append(reason))
    manager.start()
    return manager, drive, clock, reviews, closed


def test_feature_disabled_starts_nothing():
    clock = FakeClock()
    drive = FakeDrive()
    cfg = td_config()
    cfg.target_designator.feature_enabled = False
    manager = make_manager(cfg, drive, clock)
    manager.start()
    assert not manager.running and manager.publisher is None and manager.receiver is None
    assert manager.publish_heartbeat() is False
    assert manager.fake_publisher.messages == []


def test_autonomous_receives_but_forwards_nothing():
    manager, drive, clock, reviews, _closed = setup(mode="AUTONOMOUS")
    assert manager.state is TdState.MONITORING
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 10, "elevation_angle": 5})
    assert len(manager.cache) == 1
    assert manager.run_selection() is None
    assert reviews == [] and drive.sent == []
    assert all(m["event"] == "HEARTBEAT" for m in manager.fake_publisher.messages)


def test_centralised_presents_nearest_and_only_one_review():
    manager, drive, clock, reviews, _closed = setup()
    drive.pan, drive.tilt = 30.0, 5.0
    feed(manager, clock,
         {"target_id": "FAR", "range": 1000, "bearing": 80, "elevation_angle": 5},
         {"target_id": "NEAR", "range": 1000, "bearing": 28, "elevation_angle": 6})
    review = manager.run_selection()
    assert review is not None and review.candidate.record.target_id == "NEAR"
    assert manager.state is TdState.REVIEW_PENDING and len(reviews) == 1
    # More targets while pending are cached but never presented.
    feed(manager, clock, {"target_id": "NEW", "range": 1000, "bearing": 30, "elevation_angle": 5})
    assert manager.run_selection() is None
    assert len(reviews) == 1 and len(manager.cache) == 3


def test_accept_sends_exactly_one_pan_tilt_move_with_td_params_and_blocks_until_arrival():
    manager, drive, clock, reviews, closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    ok, _detail = manager.accept(review.session_id, review.review_id)
    assert ok and len(drive.sent) == 1
    req = drive.sent[0]
    td = manager._cfg.target_designator  # noqa: SLF001
    assert (req.pan_deg, req.tilt_deg) == (20.0, 10.0)
    assert (req.pan_velocity, req.pan_accel, req.pan_decel) == (td.pan_velocity, td.pan_accel, td.pan_decel)
    assert (req.tilt_velocity, req.tilt_accel, req.tilt_decel) == (td.tilt_velocity, td.tilt_accel, td.tilt_decel)
    assert manager.state is TdState.ACCEPTED_MOVING and closed == ["accepted"]
    # Drive busy: a new target is not presented.
    feed(manager, clock, {"target_id": "B", "range": 1000, "bearing": 0, "elevation_angle": 0})
    assert manager.run_selection() is None and len(reviews) == 1
    # Not yet arrived (0.6 deg off > 0.5 tolerance).
    drive.pan, drive.tilt = 19.4, 10.0
    manager.poll()
    assert manager.state is TdState.ACCEPTED_MOVING
    drive.pan, drive.tilt = 20.3, 9.8
    manager.poll()
    assert manager.state is TdState.MONITORING
    review2 = manager.run_selection()
    assert review2 is not None and review2.candidate.record.target_id == "B"
    assert len(drive.sent) == 1


def test_move_timeout_releases_drive_busy():
    manager, drive, clock, _reviews, _closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    manager.accept(review.session_id, review.review_id)
    manager.mono.advance(29.0)
    manager.poll()
    assert manager.state is TdState.ACCEPTED_MOVING
    manager.mono.advance(1.5)
    manager.poll()
    assert manager.state is TdState.MONITORING
    clock.advance(0.1)
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    assert manager.run_selection() is None  # accepted position stays handled even on timeout
    clock.advance(0.1)
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 21, "elevation_angle": 10})
    assert manager.run_selection() is not None


def test_accepted_position_stays_hidden_until_target_moves():
    manager, drive, clock, reviews, _closed = setup()
    original = {"target_id": "A", "range": 1000, "bearing": 20.0, "elevation_angle": 10.0}
    feed(manager, clock, original)
    review = manager.run_selection()
    assert manager.accept(review.session_id, review.review_id)[0]
    drive.pan, drive.tilt = 20.0, 10.0
    manager.poll()
    assert manager.state is TdState.MONITORING

    # A fresh packet and an expired time suppression must not repeat the accepted position.
    clock.advance(0.5)
    manager.mono.advance(31.0)
    feed(manager, clock, original)
    manager.poll()
    assert manager.run_selection() is None and len(reviews) == 1

    # A sub-step angle change does not create a different drive position.
    clock.advance(0.5)
    feed(manager, clock, {**original, "bearing": 20.04})
    assert manager.run_selection() is None

    clock.advance(0.5)
    feed(manager, clock, {**original, "bearing": 20.08789})
    next_review = manager.run_selection()
    assert next_review is not None and next_review.candidate.record.target_id == "A"
    assert len(reviews) == 2


def test_changed_position_can_be_reviewed_immediately_after_arrival():
    manager, drive, clock, _reviews, _closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    assert manager.accept(review.session_id, review.review_id)[0]
    drive.pan, drive.tilt = 20, 10
    manager.poll()
    clock.advance(0.1)
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 21, "elevation_angle": 10})
    assert manager.run_selection() is not None  # does not wait for target_suppress_s


def test_accepted_position_does_not_repeat_after_timeout_with_pan_error():
    manager, drive, clock, reviews, _closed = setup()
    original = {"target_id": "A", "range": 1000, "bearing": 0, "elevation_angle": 35}
    feed(manager, clock, original)
    review = manager.run_selection()
    assert review is not None  # first offer is allowed even when drive is already there
    assert manager.accept(review.session_id, review.review_id)[0]
    drive.pan, drive.tilt = 0.97, 34.8
    manager.mono.advance(30.1)
    manager.poll()
    assert manager.state is TdState.MONITORING
    clock.advance(0.1)
    feed(manager, clock, original)
    assert manager.run_selection() is None and len(reviews) == 1

    assert manager.run_selection() is None  # PAN is outside arrival tolerance; popup still stays hidden
    clock.advance(0.1)
    feed(manager, clock, {**original, "elevation_angle": 36})
    assert manager.run_selection() is not None


def test_interlock_failure_blocks_send():
    manager, drive, clock, _reviews, closed = setup()
    drive.interlocks = ["auto-tracker slew is ON"]
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    ok, reason = manager.accept(review.session_id, review.review_id)
    assert not ok and "auto-tracker" in reason
    assert drive.sent == [] and manager.state is TdState.MONITORING
    assert closed and closed[0].startswith("cancelled") and "auto-tracker" in closed[0]


def test_stale_target_blocks_accept():
    manager, drive, clock, _reviews, _closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    clock.advance(2.0)
    ok, reason = manager.accept(review.session_id, review.review_id)
    assert not ok and "fresh" in reason and drive.sent == []


def test_dry_run_and_output_disabled_send_nothing():
    for kwargs in ({"dry_run": True}, {"drive_output": False, "dry_run": False}):
        manager, drive, clock, _reviews, _closed = setup(**kwargs)
        feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
        review = manager.run_selection()
        ok, _ = manager.accept(review.session_id, review.review_id)
        assert ok and drive.sent == []
        assert manager.state is TdState.ACCEPTED_MOVING
        manager.stop()


def test_send_failure_is_reported_and_cancels():
    manager, drive, clock, _reviews, _closed = setup()
    drive.send_result = (False, "panel not connected")
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    ok, reason = manager.accept(review.session_id, review.review_id)
    assert not ok and "panel not connected" in reason and manager.state is TdState.MONITORING


def test_reject_publishes_exact_message_and_returns_to_monitoring():
    manager, drive, clock, _reviews, closed = setup()
    feed(manager, clock, {"target_id": "R-17", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    assert manager.reject(review.session_id, review.review_id)
    rejects = [m for m in manager.fake_publisher.messages if m["event"] == "TARGET_REJECTED"]
    assert len(rejects) == 1
    msg = rejects[0]
    assert set(msg) == {"module", "event", "message", "target_id", "timestamp"}
    assert msg["module"] == "TD" and msg["message"] == "Operator Reject the TD" and msg["target_id"] == "R-17"
    assert msg["timestamp"].endswith("Z") and "T" in msg["timestamp"]
    assert manager.state is TdState.MONITORING and closed == ["rejected"] and drive.sent == []
    assert manager.history[-1]["event"] == "REJECTED" and manager.history[-1]["target_id"] == "R-17"
    # The rejected target is not immediately re-presented.
    clock.advance(0.1)
    feed(manager, clock, {"target_id": "R-17", "range": 1000, "bearing": 20, "elevation_angle": 10})
    assert manager.run_selection() is None


def test_mode_change_cancels_review_and_stale_events_are_ignored():
    manager, drive, clock, _reviews, closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    review = manager.run_selection()
    cfg = manager._cfg  # noqa: SLF001
    cfg.target_designator.mode = "AUTONOMOUS"
    manager.apply_config(cfg)
    assert manager.active_review is None and closed and closed[0].startswith("cancelled")
    assert manager.state is TdState.MONITORING
    ok, reason = manager.accept(review.session_id, review.review_id)
    assert not ok and reason == "stale review" and drive.sent == []
    assert manager.reject(review.session_id, review.review_id) is False


def test_out_of_limit_target_is_not_presented():
    manager, drive, clock, reviews, _closed = setup()
    feed(manager, clock, {"target_id": "BEHIND", "range": 1000, "bearing": 180, "elevation_angle": 10})
    assert manager.run_selection() is None and reviews == []


def test_2d_target_uses_default_tilt_flagged_assumed():
    manager, drive, clock, _reviews, _closed = setup()
    manager._cfg.target_designator.default_tilt_deg = 3.0  # noqa: SLF001
    feed(manager, clock, {"target_id": "G", "latitude": 10.001, "longitude": 20.0})
    review = manager.run_selection()
    sol = review.candidate.solution
    assert sol.tilt_assumed and sol.tilt_deg == 3.0 and abs(sol.pan_deg) < 1e-6


def test_panel_toggle_persists_and_ignores_release_and_repeats():
    manager, drive, clock, _reviews, _closed = setup(td_on=False)
    assert manager.state is TdState.DISABLED
    manager.on_panel_inputs({})  # priming
    manager.on_panel_inputs({82: Btn(1)})
    assert manager.td_on and manager.persisted == [True] and manager.state is TdState.MONITORING
    manager.on_panel_inputs({82: Btn(1)})  # held/repeated
    manager.on_panel_inputs({82: Btn(0)})  # release
    assert manager.persisted == [True]
    manager.mono.advance(1.0)
    manager.on_panel_inputs({82: Btn(1)})
    assert not manager.td_on and manager.persisted == [True, False] and manager.state is TdState.DISABLED
    assert manager._cfg.target_designator.td_on is False  # noqa: SLF001


def test_last_state_restored_on_start():
    manager, _drive, _clock, _reviews, _closed = setup(td_on=True)
    assert manager.td_on and manager.state is TdState.MONITORING
    manager2, *_ = setup(td_on=False)
    assert not manager2.td_on and manager2.state is TdState.DISABLED


def test_toggle_off_cancels_review():
    manager, drive, clock, _reviews, closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    manager.run_selection()
    manager.set_td_on(False, "test")
    assert manager.active_review is None and manager.state is TdState.DISABLED and closed


def test_conflicting_button_never_toggles():
    clock = FakeClock()
    drive = FakeDrive()
    cfg = td_config(td_on=False)
    cfg.target_designator.panel_button_id = 5
    manager = make_manager(cfg, drive, clock)
    manager.start()
    assert "PARK" in manager.panel_conflict and manager.status().panel_monitor_active is False
    for value in (0, 1, 0, 1):
        manager.mono.advance(1.0)
        manager.on_panel_inputs({5: Btn(value)})
    assert not manager.td_on and manager.persisted == []


def test_heartbeat_content_and_no_coordinates():
    manager, drive, clock, _reviews, _closed = setup()
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    manager.run_selection()
    assert manager.publish_heartbeat()
    hb = manager.fake_publisher.messages[-1]
    assert hb == {
        "module": "TD", "event": "HEARTBEAT", "td_on": True, "mode": "CENTRALISED", "state": "REVIEW_PENDING",
        "receiver_connected": False, "active_review": True, "drive_busy": False, "imu_fresh": False,
        "heading_source": "STATIC", "position_source": "STATIC", "static_fallback_active": False,
        "timestamp": hb["timestamp"],
    }
    text = json.dumps(manager.fake_publisher.messages)
    for forbidden in ("bearing", "range", "latitude", "pan", "tilt", "MoveToPositionDeg", "heading_deg", "lat", "lon"):
        assert forbidden not in text


def test_invalid_config_enters_error_and_does_not_present():
    clock = FakeClock()
    drive = FakeDrive()
    cfg = td_config()
    cfg.target_designator.pan_velocity = 99.0  # exceeds drive limit
    manager = make_manager(cfg, drive, clock)
    manager.start()
    assert manager.state is TdState.ERROR and manager.status().config_errors
    feed(manager, clock, {"target_id": "A", "range": 1000, "bearing": 20, "elevation_angle": 10})
    assert manager.run_selection() is None
    cfg.target_designator.pan_velocity = 6.0
    manager.apply_config(cfg)
    assert manager.state is TdState.MONITORING
