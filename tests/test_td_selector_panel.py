"""TD cache (duplicates/out-of-order/stale), nearest selection, panel button handling."""

from wcs_hmi.td.coordinate import ConversionConfig
from wcs_hmi.td.models import CoordinateType, DriveFeedback, TargetRecord
from wcs_hmi.td.panel_adapter import PanelButtonMonitor
from wcs_hmi.td.selector import (
    METRIC_ANGULAR,
    METRIC_MOUNT_DISTANCE,
    TargetCache,
    build_candidate,
    select_nearest,
)

NOW = 1_800_000_000.0
LIMITS = ((-90.0, 90.0), (0.0, 50.0))


def polar(tid, bearing, elev=None, rng=1000.0, ts=NOW):
    ctype = CoordinateType.POLAR3D if elev is not None else CoordinateType.POLAR2D
    return TargetRecord(tid, "S", ts, ts, ctype, range_m=rng, bearing_deg=bearing, elevation_deg=elev)


def cands(*records):
    return [build_candidate(r, ConversionConfig(), *LIMITS) for r in records]


# ---------------------------------------------------------------- cache
def test_cache_rejects_duplicates_out_of_order_stale_and_future():
    cache = TargetCache(max_targets=10, data_timeout_s=1.0)
    assert cache.ingest(polar("A", 1, ts=NOW), NOW) == (True, "")
    ok, why = cache.ingest(polar("A", 1, ts=NOW), NOW)
    assert not ok and "duplicate" in why
    ok, why = cache.ingest(polar("A", 1, ts=NOW - 0.5), NOW)
    assert not ok and "out-of-order" in why
    ok, why = cache.ingest(polar("B", 1, ts=NOW - 2.0), NOW)
    assert not ok and "stale" in why
    ok, why = cache.ingest(polar("C", 1, ts=NOW + 5.0), NOW)
    assert not ok and "future" in why
    assert cache.ingest(polar("A", 2, ts=NOW + 0.1), NOW + 0.1)[0]
    assert cache.get("A").bearing_deg == 2


def test_cache_bounded_and_expires():
    cache = TargetCache(max_targets=3, data_timeout_s=1.0)
    for i in range(5):
        cache.ingest(polar(f"T{i}", 1), NOW)
    assert len(cache) == 3 and cache.get("T0") is None and cache.get("T4") is not None
    assert cache.fresh_records(NOW + 2.0) == []
    assert cache.expire(NOW + 2.0) == 3 and len(cache) == 0


# ------------------------------------------------------------ selection
def test_nearest_by_angular_distance_from_pointing():
    feedback = DriveFeedback(pan_deg=40.0, tilt_deg=10.0)
    chosen, _ = select_nearest(cands(polar("A", 10, 5), polar("B", 45, 12), polar("C", 80, 1)), METRIC_ANGULAR, feedback)
    assert chosen.record.target_id == "B"
    assert "angular" in chosen.distance_label and abs(chosen.distance_value - (5 ** 2 + 2 ** 2) ** 0.5) < 1e-9


def test_ties_break_by_target_id_then_timestamp():
    feedback = DriveFeedback(0.0, 0.0)
    chosen, _ = select_nearest(cands(polar("Z", 10, 0), polar("M", -10, 0)), METRIC_ANGULAR, feedback)
    assert chosen.record.target_id == "M"


def test_out_of_limit_targets_never_selected():
    feedback = DriveFeedback(0.0, 0.0)
    candidates = cands(polar("BEHIND", 180.0, 5.0), polar("LOW", 0.0, -5.0))
    assert all(not c.usable and "out of drive limits" in c.reason for c in candidates)
    chosen, why = select_nearest(candidates, METRIC_ANGULAR, feedback)
    assert chosen is None and why == "no usable target"


def test_angular_metric_needs_feedback():
    chosen, why = select_nearest(cands(polar("A", 1, 1)), METRIC_ANGULAR, DriveFeedback(None, None, False))
    assert chosen is None and "feedback" in why


def test_mount_distance_metric_labels_3d_vs_reported():
    chosen, _ = select_nearest(cands(polar("FAR", 1, 1, rng=5000), polar("NEAR", 2, 1, rng=300)), METRIC_MOUNT_DISTANCE, None)
    assert chosen.record.target_id == "NEAR" and "3D" in chosen.distance_label
    chosen, _ = select_nearest(cands(polar("TWO_D", 1, None, rng=300)), METRIC_MOUNT_DISTANCE, None)
    assert "2D" in chosen.distance_label


# ---------------------------------------------------------------- panel
class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def test_rising_edge_only_release_and_repeats_ignored():
    clock = Clock()
    mon = PanelButtonMonitor(82, 250, clock=clock)
    assert mon.process_value(0) is False  # priming sample
    assert mon.process_value(1) is True
    assert mon.process_value(1) is False  # repeated 1
    clock.t += 1
    assert mon.process_value(0) is False  # release
    clock.t += 1
    assert mon.process_value(1) is True


def test_debounce_drops_fast_bounce():
    clock = Clock()
    mon = PanelButtonMonitor(82, 250, clock=clock)
    mon.process_value(0)
    assert mon.process_value(1) is True
    clock.t += 0.05
    mon.process_value(0)
    clock.t += 0.05
    assert mon.process_value(1) is False  # bounce inside 250 ms
    clock.t += 0.3
    mon.process_value(0)
    assert mon.process_value(1) is True


def test_button_held_at_startup_does_not_toggle_and_missing_is_released():
    mon = PanelButtonMonitor(82, 0, clock=Clock())
    assert mon.process_inputs({82: type("S", (), {"value": 1})()}) is False
    assert mon.process_inputs({}) is False  # absent -> treated as released
    assert mon.process_inputs({82: type("S", (), {"value": 1})()}) is True


def test_conflict_detection():
    reserved = {5: "panel action PARK", 21: "panel action LOCK", 94: "panel action UNLOCK"}
    assert PanelButtonMonitor(82, 250, reserved).conflict() == ""
    assert "PARK" in PanelButtonMonitor(5, 250, reserved).conflict()
