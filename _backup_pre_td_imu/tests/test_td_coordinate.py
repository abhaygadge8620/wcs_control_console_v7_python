"""TD coordinate conversion with known values; drive-limit checks never clamp."""

import math

import pytest

from wcs_hmi.td.coordinate import (
    ConversionConfig,
    ConversionError,
    bearing_to_pan,
    check_drive_limits,
    convert,
    ecef_to_enu,
    enu_to_rbe,
    geodetic_to_ecef,
)
from wcs_hmi.td.models import CoordinateType, GeoPosition, TargetRecord

MOUNT = GeoPosition(0.0, 0.0, 0.0)


def rec(ctype, **kw):
    return TargetRecord(target_id="T", source_id="S", timestamp=1.0, receive_timestamp=1.0, coordinate_type=ctype, **kw)


def test_ecef_known_values():
    x, y, z = geodetic_to_ecef(0.0, 0.0, 0.0)
    assert (round(x, 3), round(y, 3), round(z, 3)) == (6378137.0, 0.0, 0.0)
    x, y, z = geodetic_to_ecef(90.0, 0.0, 0.0)
    assert abs(z - 6356752.314245) < 1e-3


def test_north_east_up_axes():
    # 0.001 deg of latitude at the equator = 110.574 m north.
    e, n, u = ecef_to_enu(geodetic_to_ecef(0.001, 0.0, 0.0), MOUNT)
    assert abs(e) < 1e-6 and abs(n - 110.574) < 0.01 and abs(u) < 0.01
    # 0.001 deg of longitude at the equator = 111.319 m east.
    e, n, u = ecef_to_enu(geodetic_to_ecef(0.0, 0.001, 0.0), MOUNT)
    assert abs(e - 111.319) < 0.01 and abs(n) < 1e-6
    # Straight up.
    e, n, u = ecef_to_enu(geodetic_to_ecef(0.0, 0.0, 100.0), MOUNT)
    assert abs(u - 100.0) < 1e-6


def test_enu_to_rbe_quadrants():
    assert enu_to_rbe(0, 100, 0)[1] == 0.0
    assert abs(enu_to_rbe(100, 0, 0)[1] - 90.0) < 1e-9
    assert abs(enu_to_rbe(0, -100, 0)[1] - 180.0) < 1e-9
    assert abs(enu_to_rbe(-100, 0, 0)[1] - 270.0) < 1e-9
    slant, _b, elev, horiz = enu_to_rbe(100, 0, 100)
    assert abs(elev - 45.0) < 1e-9 and abs(slant - math.sqrt(2) * 100) < 1e-9 and abs(horiz - 100) < 1e-9


def test_geo3d_east_target_elevated_45deg():
    east_m = 111.319
    sol = convert(rec(CoordinateType.GEO3D, latitude=0.0, longitude=0.001, altitude_m=east_m), ConversionConfig(mount=MOUNT))
    assert abs(sol.bearing_deg - 90.0) < 0.01
    assert abs(sol.elevation_deg - 45.0) < 0.05  # earth curvature makes it marginally lower
    assert sol.tilt_assumed is False and sol.origin_label == "MOUNT"
    assert abs(sol.pan_deg - 90.0) < 0.01 and abs(sol.tilt_deg - sol.elevation_deg) < 1e-12


def test_geo2d_tilt_assumed_and_no_fabricated_height():
    cfg = ConversionConfig(mount=MOUNT, default_tilt_deg=2.5)
    sol = convert(rec(CoordinateType.GEO2D, latitude=-0.001, longitude=0.0), cfg)
    assert abs(sol.bearing_deg - 180.0) < 1e-6
    assert sol.tilt_assumed is True and sol.tilt_deg == 2.5
    assert sol.elevation_deg is None and sol.range_m is None and sol.up_m is None
    assert abs(sol.horizontal_m - 110.574) < 0.01


def test_geo_needs_a_position_and_falls_back_to_reference():
    with pytest.raises(ConversionError):
        convert(rec(CoordinateType.GEO2D, latitude=0.0, longitude=0.001), ConversionConfig())
    sol = convert(rec(CoordinateType.GEO2D, latitude=0.0, longitude=0.001), ConversionConfig(reference=MOUNT))
    assert sol.origin_label == "REFERENCE" and any("reference" in n for n in sol.notes)


def test_height_above_reference_uses_reference_altitude():
    ref = GeoPosition(0.0, 0.0, 50.0)
    mount = GeoPosition(0.0, 0.0, 50.0)
    record = rec(
        CoordinateType.GEO3D_ELEV, latitude=0.001, longitude=0.0, elevation_height_m=110.574,
        elevation_meaning="height_above_reference",
    )
    sol = convert(record, ConversionConfig(reference=ref, mount=mount))
    assert abs(sol.elevation_deg - 45.0) < 0.05
    with pytest.raises(ConversionError):
        convert(record, ConversionConfig(mount=mount))


def test_polar_mount_origin_passthrough():
    sol = convert(rec(CoordinateType.POLAR3D, range_m=1000.0, bearing_deg=30.0, elevation_deg=5.0), ConversionConfig())
    assert (sol.pan_deg, sol.tilt_deg, sol.tilt_assumed) == (30.0, 5.0, False)
    sol2 = convert(rec(CoordinateType.POLAR2D, range_m=1000.0, bearing_deg=300.0), ConversionConfig(default_tilt_deg=1.0))
    assert abs(sol2.pan_deg - (-60.0)) < 1e-9 and sol2.tilt_deg == 1.0 and sol2.tilt_assumed


def test_polar_reference_origin_parallax():
    ref = GeoPosition(0.0, 0.0, 0.0)
    mount = GeoPosition(0.0, 0.0009, 0.0)  # ~100 m east of the reference (sensor)
    cfg = ConversionConfig(reference=ref, mount=mount, polar_origin="REFERENCE")
    # Target 100 m east of the sensor at the same height -> right above/at the mount.
    # Target 1000 m north of the sensor -> from the mount it is north-west.
    sol = convert(rec(CoordinateType.POLAR3D, range_m=1000.0, bearing_deg=0.0, elevation_deg=0.0), cfg)
    assert 270.0 < sol.bearing_deg < 360.0
    assert abs(sol.bearing_deg - (360.0 - math.degrees(math.atan2(100.19, 1000.0)))) < 0.05
    with pytest.raises(ConversionError):
        convert(rec(CoordinateType.POLAR2D, range_m=1.0, bearing_deg=0.0), ConversionConfig(mount=mount, polar_origin="REFERENCE"))


def test_heading_offset_and_pan_direction():
    assert bearing_to_pan(100.0, ConversionConfig(mount_heading_deg=90.0)) == 10.0
    assert bearing_to_pan(80.0, ConversionConfig(mount_heading_deg=90.0)) == -10.0
    assert bearing_to_pan(350.0, ConversionConfig(mount_heading_deg=10.0)) == -20.0
    assert bearing_to_pan(100.0, ConversionConfig(mount_heading_deg=90.0, pan_clockwise_positive=False)) == -10.0


def test_limits_reported_not_clamped():
    assert check_drive_limits(10.0, 5.0, (-90, 90), (0, 50)) == ""
    reason = check_drive_limits(120.0, -3.0, (-90, 90), (0, 50))
    assert "PAN +120.00" in reason and "TILT -3.00" in reason


def test_unsupported_datum():
    with pytest.raises(ConversionError):
        convert(rec(CoordinateType.POLAR2D, range_m=1.0, bearing_deg=0.0), ConversionConfig(datum="ED50"))
