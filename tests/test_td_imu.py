"""TD moving-ship support: IMU adapter, lever arm, live heading/position, fallback, Accept re-validation."""

import ast
import json
import math
from pathlib import Path

import pytest

from tests.td_helpers import FakeClock, FakeDrive, make_manager, td_config
from wcs_hmi.config import AppConfig
from wcs_hmi.td.coordinate import (
    ConversionConfig,
    convert,
    ecef_to_enu,
    ecef_to_geodetic,
    geodetic_to_ecef,
    lever_arm_enu,
    resolve_pose,
)
from wcs_hmi.td.imu_adapter import TdImuAdapter, describe_live
from wcs_hmi.td.models import CoordinateType, GeoPosition, TargetRecord, TdState
from wcs_hmi.td.parser import TargetParser

ROOT = Path(__file__).resolve().parents[1]

# Real NAV_PARA1 body captured on the bench (same bytes as tests/test_imu_telemetry.py).
CAPTURED_NAV = json.loads(
    '{"t":{"epoch":1704107095,"usec":970000,"iso":"2024-01-01T11:04:55.970000Z","date":"2024-01-01",'
    '"time":"11:04:55.970000"},"ins":"POS:INER|ATT:INER|HDG:INER|VEL:INER|ALT:INER|VVL:BARO","hw":"ETHER|IPSTAT",'
    '"euler_deg":[0.123476,-0.428212,0.019674],"vned":[0.000,-0.000,0.000],'
    '"wgs84":{"lat":0.00022298,"lon":-0.00001006,"alt":0.001}}'
)
LAT0, LON0, ALT0 = 28.6, 77.2, 10.0


class MsClock:
    def __init__(self, start: int = 1_000_000) -> None:
        self.now = start

    def __call__(self) -> int:
        return self.now


def nav(heading=0.0, roll=0.0, pitch=0.0, lat=LAT0, lon=LON0, alt=ALT0):
    return {"euler_deg": [roll, pitch, heading], "wgs84": {"lat": lat, "lon": lon, "alt": alt}}


def adapter_with(clock=None, **nav_kwargs):
    clock = clock or MsClock()
    imu = TdImuAdapter(clock_ms=clock)
    imu.on_telemetry("IMU/NAV_PARA1", nav(**nav_kwargs))
    return imu, clock


def ref_section(**overrides):
    ref = AppConfig().td_reference
    ref.require_gps_fix = False  # GPS_PARA status format is unverified; tests opt out explicitly
    for key, value in overrides.items():
        setattr(ref, key, value)
    return ref


def geo_target(north_m=0.0, east_m=0.0, up_m=0.0, origin=GeoPosition(LAT0, LON0, ALT0), target_id="G1"):
    from wcs_hmi.td.coordinate import enu_to_ecef

    pos = ecef_to_geodetic(*enu_to_ecef((east_m, north_m, up_m), origin))
    return TargetRecord(target_id=target_id, source_id="T", timestamp=0.0, receive_timestamp=0.0,
                        coordinate_type=CoordinateType.GEO3D, latitude=pos.latitude, longitude=pos.longitude,
                        altitude_m=pos.altitude_m)


def polar_target(rng, bearing, elev=None):
    ctype = CoordinateType.POLAR3D if elev is not None else CoordinateType.POLAR2D
    return TargetRecord(target_id="P1", source_id="R", timestamp=0.0, receive_timestamp=0.0,
                        coordinate_type=ctype, range_m=rng, bearing_deg=bearing, elevation_deg=elev)


def conv_for(imu, **ref_overrides):
    cfg = AppConfig()
    cfg.td_reference = ref_section(**ref_overrides)
    imu.configure_from(cfg.td_reference)
    return ConversionConfig.from_app_config(cfg, imu)


# ------------------------------------------------------------------ adapter
def test_adapter_parses_captured_nav_para1_and_rejects_null_island_position():
    clock = MsClock()
    imu = TdImuAdapter(clock_ms=clock)
    imu.on_telemetry("IMU/NAV_PARA1", CAPTURED_NAV)
    s = imu.latest()
    assert (s.roll_deg, s.pitch_deg) == (0.123476, -0.428212)
    assert s.heading_deg == pytest.approx(0.019674) and s.heading_valid and s.attitude_valid
    assert not s.position_valid and "no GPS fix" in s.invalid_reason
    assert s.gps_fix_ok is None and s.rx_time_ms == clock.now
    pose = resolve_pose(ref_section(), s, imu.age_ms())
    assert pose.origin is None and "no valid ship heading/position" in pose.position_error
    assert pose.heading_label == "IMU"  # heading still usable


def test_receive_time_is_per_topic_and_staleness():
    imu, clock = adapter_with()
    t0 = clock.now
    clock.now += 300
    imu.on_telemetry("IMU/SENS_PARA", {"temp": 50.0})
    imu.on_telemetry("IMU/GPS_PARA", {"status": "3D", "dop": {"pdop": 1.2}})
    assert imu.latest().rx_time_ms == t0 and imu.age_ms() == 300
    assert imu.is_fresh(500)
    clock.now += 201
    assert not imu.is_fresh(500)
    pose = resolve_pose(ref_section(), imu.latest(), imu.age_ms())
    assert pose.heading_deg is None and "stale" in pose.heading_error and not pose.imu_fresh


@pytest.mark.parametrize("payload, fragment", [
    ({"euler_deg": [0, 0, float("nan")], "wgs84": {"lat": LAT0, "lon": LON0, "alt": 1}}, "heading not finite"),
    ({"euler_deg": [0, 0, "x"], "wgs84": {"lat": LAT0, "lon": LON0, "alt": 1}}, "heading not finite"),
    ({"wgs84": {"lat": LAT0, "lon": LON0, "alt": 1}}, "euler_deg missing"),
    ({"euler_deg": [0, 0, 10], "wgs84": {"lat": 91.0, "lon": LON0, "alt": 1}}, "out of range"),
    ({"euler_deg": [0, 0, 10], "wgs84": {"lat": LAT0, "lon": float("inf"), "alt": 1}}, "not finite"),
    ({"euler_deg": [0, 0, 10]}, "missing"),
])
def test_invalid_nav_values_are_flagged_never_used(payload, fragment):
    imu = TdImuAdapter(clock_ms=MsClock())
    imu.on_telemetry("IMU/NAV_PARA1", payload)
    s = imu.latest()
    assert fragment in s.invalid_reason
    pose = resolve_pose(ref_section(), s, imu.age_ms())
    assert pose.heading_deg is None or pose.origin is None


def test_gps_fix_unknown_blocks_position_only_when_required():
    imu, _ = adapter_with()
    imu.on_telemetry("IMU/GPS_PARA", {"status": 7, "dop": {"pdop": 1.0}})
    assert imu.latest().gps_fix_ok is None
    blocked = resolve_pose(ref_section(require_gps_fix=True), imu.latest(), imu.age_ms())
    assert blocked.origin is None and "GPS fix state unknown" in blocked.position_error
    allowed = resolve_pose(ref_section(require_gps_fix=False), imu.latest(), imu.age_ms())
    assert allowed.position_label == "IMU" and allowed.origin == GeoPosition(LAT0, LON0, ALT0)


@pytest.mark.parametrize("raw, sign, offset, expected", [
    (-10.0, 1, 0.0, 350.0),
    (370.0, 1, 0.0, 10.0),
    (10.0, -1, 0.0, 350.0),
    (358.0, 1, 5.0, 3.0),
    (-179.5, 1, 0.0, 180.5),
])
def test_heading_wrap_sign_and_offset(raw, sign, offset, expected):
    imu = TdImuAdapter(heading_sign=sign, heading_offset_deg=offset, clock_ms=MsClock())
    imu.on_telemetry("IMU/NAV_PARA1", nav(heading=raw))
    assert imu.latest().heading_deg == pytest.approx(expected)
    assert 0.0 <= imu.latest().heading_deg < 360.0
    imu.configure(1, 0.0)  # reconfigure re-derives the stored sample
    assert imu.latest().heading_deg == pytest.approx(raw % 360.0)


# --------------------------------------------------------------- lever arm
@pytest.mark.parametrize("heading, fwd, stbd, expected_en", [
    (0.0, 2.0, 0.0, (0.0, 2.0)),
    (90.0, 2.0, 0.0, (2.0, 0.0)),
    (180.0, 2.0, 0.0, (0.0, -2.0)),
    (270.0, 2.0, 0.0, (-2.0, 0.0)),
    (0.0, 0.0, 3.0, (3.0, 0.0)),
    (90.0, 0.0, 3.0, (0.0, -3.0)),
    (180.0, 0.0, 3.0, (-3.0, 0.0)),
    (270.0, 0.0, 3.0, (0.0, 3.0)),
    (45.0, 1.0, 1.0, (math.sqrt(2.0), 0.0)),
])
def test_lever_arm_enu_hand_computed(heading, fwd, stbd, expected_en):
    e, n, u = lever_arm_enu(fwd, stbd, 1.255, heading)
    assert (e, n) == pytest.approx(expected_en, abs=1e-12) and u == 1.255


def test_mount_position_is_imu_plus_lever_arm():
    imu, _ = adapter_with(heading=90.0)
    pose = resolve_pose(ref_section(mount_offset_forward_m=10.0, mount_offset_up_m=1.255), imu.latest(), imu.age_ms())
    mount = pose.mount_position()
    e, n, u = ecef_to_enu(geodetic_to_ecef(mount.latitude, mount.longitude, mount.altitude_m), pose.origin)
    assert (e, n, u) == pytest.approx((10.0, 0.0, 1.255), abs=1e-6)  # bow points East


# ------------------------------------------------------- geodetic conversion
def test_geodetic_azimuth_range_elevation_and_mount_height_effect():
    imu, _ = adapter_with(heading=0.0)
    conv = conv_for(imu, mount_offset_up_m=0.0)
    sol = convert(geo_target(north_m=3000.0, east_m=3000.0, up_m=500.0), conv)
    assert sol.bearing_deg == pytest.approx(45.0, abs=1e-6)
    assert sol.range_m == pytest.approx(math.sqrt(3000.0**2 * 2 + 500.0**2), abs=1e-3)
    assert sol.tilt_deg == pytest.approx(math.degrees(math.atan2(500.0, 3000.0 * math.sqrt(2))), abs=1e-6)
    assert sol.pan_deg == pytest.approx(45.0, abs=1e-6) and sol.heading_label == "IMU" and sol.position_label == "IMU"

    # A nearby target level with the IMU appears BELOW the mount, which is 1.255 m higher.
    near = geo_target(north_m=100.0)
    with_arm = convert(near, conv_for(imu, mount_offset_up_m=1.255))
    without = convert(near, conv_for(imu, mount_offset_up_m=0.0))
    assert without.tilt_deg == pytest.approx(0.0, abs=1e-6)
    assert with_arm.tilt_deg == pytest.approx(-math.degrees(math.atan2(1.255, 100.0)), abs=1e-6)


def test_moving_ship_true_north_target_follows_heading_ship_relative_does_not():
    target = geo_target(north_m=5000.0, east_m=5000.0, up_m=200.0)
    pans = {}
    for heading in (0.0, 30.0, 300.0):
        imu, _ = adapter_with(heading=heading)
        sol = convert(target, conv_for(imu))
        pans[heading] = sol.pan_deg
        assert sol.pan_deg == pytest.approx(((sol.bearing_deg - heading + 180.0) % 360.0) - 180.0, abs=1e-9)
    assert pans[0.0] - pans[30.0] == pytest.approx(30.0, abs=1e-9)
    assert pans[300.0] == pytest.approx(pans[0.0] + 60.0, abs=1e-9)

    radar_true = polar_target(4000.0, 45.0, 5.0)
    radar_rel = polar_target(4000.0, 45.0, 5.0)
    for heading in (0.0, 90.0):
        imu, _ = adapter_with(heading=heading)
        assert convert(radar_true, conv_for(imu)).pan_deg == pytest.approx(45.0 - heading)
        rel = convert(radar_rel, conv_for(imu, polar_bearing_reference="SHIP_RELATIVE"))
        assert rel.pan_deg == pytest.approx(45.0) and rel.tilt_deg == pytest.approx(5.0)


def test_ship_relative_polar_needs_no_imu_at_all():
    cfg = AppConfig()
    cfg.td_reference.polar_bearing_reference = "SHIP_RELATIVE"
    sol = convert(polar_target(1000.0, -20.0, 3.0), ConversionConfig.from_app_config(cfg, None))
    assert sol.pan_deg == pytest.approx(-20.0) and sol.tilt_deg == pytest.approx(3.0)


def test_polar_origin_imu_removes_lever_arm():
    imu, _ = adapter_with(heading=90.0)
    cfg = AppConfig()
    cfg.td_reference = ref_section(mount_offset_forward_m=0.0, mount_offset_starboard_m=10.0, mount_offset_up_m=0.0)
    cfg.td_receiver.polar_origin = "IMU"
    conv = ConversionConfig.from_app_config(cfg, imu)
    # Target 100 m dead ahead of the IMU; the mount is 10 m to starboard -> pan to port.
    sol = convert(polar_target(100.0, 90.0, 0.0), conv)
    assert sol.pan_deg == pytest.approx(-math.degrees(math.atan2(10.0, 100.0)), abs=1e-6)


def test_attitude_compensation_on_off():
    ahead = geo_target(north_m=1000.0)
    beam = geo_target(east_m=1000.0)
    imu, _ = adapter_with(heading=0.0, pitch=5.0)
    assert convert(ahead, conv_for(imu, mount_offset_up_m=0.0)).tilt_deg == pytest.approx(0.0, abs=1e-6)
    comp = convert(ahead, conv_for(imu, mount_offset_up_m=0.0, use_attitude_compensation=True))
    assert comp.tilt_deg == pytest.approx(-5.0, abs=1e-6) and comp.pan_deg == pytest.approx(0.0, abs=1e-6)
    assert comp.attitude_compensated

    imu, _ = adapter_with(heading=0.0, roll=10.0)  # starboard side down
    comp = convert(beam, conv_for(imu, mount_offset_up_m=0.0, use_attitude_compensation=True))
    assert comp.tilt_deg == pytest.approx(10.0, abs=1e-6) and comp.pan_deg == pytest.approx(90.0, abs=1e-6)
    plain = convert(beam, conv_for(imu, mount_offset_up_m=0.0))
    assert plain.tilt_deg == pytest.approx(0.0, abs=1e-6)


def test_attitude_compensation_without_fresh_imu_is_refused_unless_fallback():
    from wcs_hmi.td.coordinate import PoseUnavailableError

    imu, clock = adapter_with(heading=0.0, pitch=5.0)
    clock.now += 10_000
    with pytest.raises(PoseUnavailableError):
        convert(polar_target(1000.0, 10.0, 2.0), conv_for(imu, use_attitude_compensation=True))


def test_static_mode_and_fallback_flags():
    imu, clock = adapter_with(heading=50.0)
    clock.now += 5_000  # stale
    target = geo_target(north_m=1000.0, up_m=100.0, origin=GeoPosition(10.0, 20.0, 0.0))
    strict = dict(static_latitude=10.0, static_longitude=20.0, static_altitude_m=0.0, static_heading_deg=0.0)
    with pytest.raises(Exception, match="no valid ship heading/position"):
        convert(target, conv_for(imu, **strict))
    sol = convert(target, conv_for(imu, fallback_to_static=True, **strict))
    assert sol.static_fallback and sol.heading_label == "STATIC FALLBACK" and sol.position_label == "STATIC FALLBACK"
    assert sol.pan_deg == pytest.approx(0.0, abs=1e-6)
    static = convert(target, conv_for(imu, heading_source="STATIC", position_source="STATIC", **strict))
    assert not static.static_fallback and static.heading_label == "STATIC"


# ----------------------------------------------------------------- manager
def imu_manager(heading=0.0, **ref_overrides):
    clock = FakeClock()
    drive = FakeDrive()
    cfg = td_config()
    ref = cfg.td_reference
    ref.heading_source = ref.position_source = "IMU"
    ref.require_gps_fix = False
    for key, value in ref_overrides.items():
        setattr(ref, key, value)
    assert cfg.validate() == [], cfg.validate()
    ms = MsClock()
    imu = TdImuAdapter(clock_ms=ms)
    imu.on_telemetry("IMU/NAV_PARA1", nav(heading=heading))
    manager = make_manager(cfg, drive, clock, imu=imu)
    reviews, updates = [], []
    manager.review_requested.connect(reviews.append)
    manager.review_updated.connect(updates.append)
    manager.start()
    return manager, drive, clock, imu, ms, reviews, updates


def feed_polar(manager, clock, bearing, elev=10.0, target_id="A"):
    records, errors = TargetParser().parse(
        json.dumps({"target_id": target_id, "timestamp": clock.now, "range": 2000, "bearing": bearing,
                    "elevation_angle": elev}).encode(), clock.now)
    assert errors == []
    manager.ingest(records)


def test_popup_uses_live_heading_and_heartbeat_reports_imu():
    manager, drive, clock, imu, ms, reviews, _ = imu_manager(heading=20.0)
    feed_polar(manager, clock, bearing=50.0)
    review = manager.run_selection()
    sol = review.candidate.solution
    assert sol.pan_deg == pytest.approx(30.0) and sol.heading_deg == pytest.approx(20.0) and sol.heading_label == "IMU"
    assert manager.publish_heartbeat()
    hb = manager.fake_publisher.messages[-1]
    assert hb["imu_fresh"] is True and hb["heading_source"] == "IMU" and hb["static_fallback_active"] is False
    assert "20.0" not in json.dumps(hb) and "heading_deg" not in hb


def test_imu_stale_disables_accept_and_sends_nothing():
    manager, drive, clock, imu, ms, reviews, updates = imu_manager(heading=0.0)
    feed_polar(manager, clock, bearing=10.0)
    review = manager.run_selection()
    assert review.accept_allowed
    ms.now += 2_000  # IMU goes stale while the popup is open
    manager.poll()
    assert updates and not updates[-1].accept_allowed
    assert "no valid ship heading/position" in updates[-1].accept_block_reason
    assert updates[-1].candidate.solution is not None  # last geometry stays on screen
    ok, reason = manager.accept(review.session_id, review.review_id)
    assert not ok and "no valid ship heading/position" in reason and drive.sent == []
    assert manager.state is TdState.MONITORING
    assert "UNAVAILABLE" in manager.status().pose_description


def test_no_popup_without_imu_heading_and_reason_in_status():
    manager, drive, clock, imu, ms, reviews, _ = imu_manager(heading=0.0)
    ms.now += 5_000
    feed_polar(manager, clock, bearing=10.0)
    assert manager.run_selection() is None and reviews == []
    assert "stale" in manager.status().pose_description


def test_static_fallback_flagged_in_popup_and_heartbeat():
    manager, drive, clock, imu, ms, reviews, _ = imu_manager(heading=0.0, fallback_to_static=True,
                                                             static_heading_deg=5.0)
    ms.now += 5_000
    feed_polar(manager, clock, bearing=10.0)
    review = manager.run_selection()
    sol = review.candidate.solution
    assert review.accept_allowed and sol.static_fallback and sol.heading_label == "STATIC FALLBACK"
    assert sol.pan_deg == pytest.approx(5.0)
    manager.publish_heartbeat()
    assert manager.fake_publisher.messages[-1]["static_fallback_active"] is True
    ok, summary = manager.accept(review.session_id, review.review_id)
    assert ok and "STATIC FALLBACK" in summary and len(drive.sent) == 1


def test_accept_recomputes_with_fresh_heading():
    manager, drive, clock, imu, ms, reviews, _ = imu_manager(heading=0.0)
    feed_polar(manager, clock, bearing=40.0)
    review = manager.run_selection()
    assert review.candidate.solution.pan_deg == pytest.approx(40.0)
    ms.now += 100
    imu.on_telemetry("IMU/NAV_PARA1", nav(heading=15.0))  # ship turned before ACCEPT
    ok, _ = manager.accept(review.session_id, review.review_id)
    assert ok and len(drive.sent) == 1 and drive.sent[0].pan_deg == pytest.approx(25.0)


def test_accept_cancels_when_heading_change_puts_target_out_of_limits():
    manager, drive, clock, imu, ms, reviews, _ = imu_manager(heading=0.0)
    feed_polar(manager, clock, bearing=80.0)
    review = manager.run_selection()
    assert review.accept_allowed
    ms.now += 100
    imu.on_telemetry("IMU/NAV_PARA1", nav(heading=-30.0))  # pan becomes +110 > +90 limit
    ok, reason = manager.accept(review.session_id, review.review_id)
    assert not ok and "out of drive limits" in reason and drive.sent == []


def test_describe_live_texts():
    imu, _ = adapter_with(heading=12.5)
    texts = describe_live(ref_section(), imu)
    assert texts["imu_link"].startswith("LIVE") and texts["heading"].startswith("12.50")
    assert "[IMU]" in texts["mount_position"] and "UNKNOWN" in texts["gps_fix"]
    assert describe_live(ref_section(), None)["imu_link"].startswith("NO DATA")


# ------------------------------------------------------------------ config
def test_new_reference_keys_round_trip_and_legacy_keys_are_read(tmp_path):
    path = tmp_path / "config.ini"
    path.write_text(
        "[td_reference]\norig_latitude = 1.5\norig_longitude = 2.5\norig_altitude_m = 3.5\n"
        "mount_heading_deg = 90.0\npan_clockwise_positive = false\n", encoding="utf-8")
    cfg = AppConfig.load(str(path))
    ref = cfg.td_reference
    assert (ref.static_latitude, ref.static_longitude, ref.static_altitude_m) == (1.5, 2.5, 3.5)
    assert ref.static_heading_deg == 90.0 and ref.pan_sign == -1
    assert (ref.heading_source, ref.position_source, ref.mount_offset_up_m) == ("IMU", "IMU", 1.255)
    assert ref.require_gps_fix and not ref.fallback_to_static and ref.imu_max_age_ms == 500

    ref.heading_sign, ref.mount_offset_forward_m, ref.polar_bearing_reference = -1, 4.0, "SHIP_RELATIVE"
    ref.position_source, ref.fallback_to_static = "STATIC", True
    cfg.save(str(path))
    text = path.read_text(encoding="utf-8")
    assert "static_latitude = 1.5" in text and "orig_latitude" not in text and "mount_heading_deg" not in text
    again = AppConfig.load(str(path)).td_reference
    assert (again.heading_sign, again.mount_offset_forward_m, again.polar_bearing_reference) == (-1, 4.0, "SHIP_RELATIVE")
    assert again.position_source == "STATIC" and again.fallback_to_static and again.pan_sign == -1


@pytest.mark.parametrize("key, value, fragment", [
    ("heading_source", "GPS", "heading_source"),
    ("heading_sign", 2, "heading_sign"),
    ("pan_sign", 0, "pan_sign"),
    ("imu_max_age_ms", 10, "imu_max_age_ms"),
    ("mount_offset_up_m", float("nan"), "mount_offset_up_m"),
    ("polar_bearing_reference", "MAGNETIC", "polar_bearing_reference"),
])
def test_new_reference_validation(key, value, fragment):
    cfg = AppConfig()
    setattr(cfg.td_reference, key, value)
    assert any(fragment in e for e in cfg.validate())


# ------------------------------------------------------------ isolation
def test_imu_adapter_opens_no_socket_and_attaches_to_existing_signal():
    tree = ast.parse((ROOT / "wcs_hmi/td/imu_adapter.py").read_text(encoding="utf-8"))
    imported = {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    imported |= {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
    assert "socket" not in imported and not any(m.startswith("wcs_hmi.transport") for m in imported)
    main = (ROOT / "wcs_hmi/ui/main_window.py").read_text(encoding="utf-8-sig")
    assert main.count("self.imu_transport.telemetry_received.connect(self._td_imu.on_telemetry)") == 1
    assert main.count("ImuMulticastReceiver(") == 0
    app = (ROOT / "wcs_hmi/app.py").read_text(encoding="utf-8")
    assert app.count("ImuMulticastReceiver(") == 1
    assert "imu_transport.telemetry_received.connect(model.on_imu_telemetry)" in app
