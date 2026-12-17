"""TD parser: Target Generator v1 packets (nested 'coordinates' + explicit 'mode')."""

import json

import pytest

from wcs_hmi.td.coordinate import ConversionConfig, convert
from wcs_hmi.td.models import CoordinateType, GeoPosition
from wcs_hmi.td.parser import TargetParser

NOW = 1_795_082_400.0  # 2026-11-19T10:00:00Z


def tg(_mode, _coordinates, _units, **extra):
    packet = {
        "protocol_version": 1,
        "target_id": "TGT-001",
        "sequence": 7,
        "timestamp": "2026-11-19T10:00:00.000Z",
        "mode": _mode,
        "dimension": len(_coordinates),
        "elapsed_s": 3.5,
        "coordinates": _coordinates,
        "units": _units,
    }
    packet.update(extra)
    return json.dumps(packet, separators=(",", ":")).encode()


def parse(data, **kwargs):
    return TargetParser(**kwargs).parse(data, NOW)


def one(data, **kwargs):
    records, errors = parse(data, **kwargs)
    assert errors == [], errors
    assert len(records) == 1
    return records[0]


def test_range_bearing_elevation_is_polar3d_with_elevation_angle():
    r = one(tg("range_bearing_elevation", {"range": 5000.0, "bearing": 45.0, "elevation": 10.0},
               {"range": "m", "bearing": "deg", "elevation": "deg"}))
    assert r.coordinate_type is CoordinateType.POLAR3D
    assert (r.range_m, r.bearing_deg, r.elevation_deg) == (5000.0, 45.0, 10.0)
    assert r.target_id == "TGT-001" and r.timestamp == NOW
    assert r.raw_message["coordinates"]["range"] == 5000.0  # original packet kept
    sol = convert(r, ConversionConfig())
    assert (sol.pan_deg, sol.tilt_deg, sol.tilt_assumed) == (45.0, 10.0, False)


def test_range_bearing_is_polar2d_tilt_assumed():
    r = one(tg("range_bearing", {"range": 5000.0, "bearing": 45.0}, {"range": "m", "bearing": "deg"}))
    assert r.coordinate_type is CoordinateType.POLAR2D and r.elevation_deg is None
    sol = convert(r, ConversionConfig(default_tilt_deg=0.0))
    assert sol.pan_deg == 45.0 and sol.tilt_assumed


def test_lat_lon_alt_is_geo3d():
    r = one(tg("latitude_longitude_altitude", {"latitude": 28.6139, "longitude": 77.209, "altitude": 1000.0},
               {"latitude": "deg", "longitude": "deg", "altitude": "m"}))
    assert r.coordinate_type is CoordinateType.GEO3D and r.altitude_m == 1000.0
    sol = convert(r, ConversionConfig(mount=GeoPosition(28.6, 77.2, 200.0)))
    assert abs(sol.pan_deg - 29.74) < 0.01 and abs(sol.tilt_deg - 24.26) < 0.01


def test_lat_lon_is_geo2d():
    r = one(tg("latitude_longitude", {"latitude": 28.6139, "longitude": 77.209}, {"latitude": "deg", "longitude": "deg"}))
    assert r.coordinate_type is CoordinateType.GEO2D and r.altitude_m is None


def test_lat_lon_elevation_angle_mode_is_rejected():
    records, errors = parse(tg("latitude_longitude_elevation", {"latitude": 28.6, "longitude": 77.2, "elevation": 10.0},
                               {"latitude": "deg", "longitude": "deg", "elevation": "deg"}))
    assert records == [] and "latitude_longitude_elevation" in errors[0] and "unsupported" in errors[0]


@pytest.mark.parametrize(
    "data, fragment",
    [
        (tg("range_bearing", {"range": 1.0}, {}), "requires coordinates.bearing"),
        (tg("range_bearing", {"range": 1.0, "bearing": 1.0, "altitude": 3.0}, {}), "unexpected coordinates"),
        (tg("helix", {"range": 1.0, "bearing": 1.0}, {}), "unsupported Target Generator mode"),
        (tg("range_bearing", {"range": 1.0, "bearing": 1.0}, {}, protocol_version=2), "protocol_version"),
        (tg("range_bearing", {"range": 1.0, "bearing": 1.0}, {}, dimension=3), "dimension"),
        (tg("range_bearing", {"range": 1.0, "bearing": 1.0}, {}, range=5.0), "ambiguous"),
        (tg("range_bearing", {"range": 1.0, "bearing": 1.0}, {"range": "km"}), "unit"),
        (tg("range_bearing", {"range": -1.0, "bearing": 1.0}, {}), "range"),
        (tg("range_bearing_elevation", {"range": 1.0, "bearing": 1.0, "elevation": 95.0}, {}), "elevation"),
        (tg("range_bearing", {"range": 1.0, "bearing": 1.0}, {}, mode=None), "mode"),
    ],
)
def test_invalid_target_generator_packets(data, fragment):
    records, errors = parse(data)
    assert records == [] and len(errors) == 1 and fragment in errors[0], errors


def test_forced_schema_must_match_packet_mode():
    data = tg("range_bearing", {"range": 1.0, "bearing": 1.0}, {})
    records, errors = parse(data, schema="POLAR3D")
    assert records == [] and "configured schema" in errors[0]
    assert one(data, schema="POLAR2D").coordinate_type is CoordinateType.POLAR2D


def test_native_flat_format_still_works():
    r = one(json.dumps({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 2, "elevation": 3}).encode())
    assert r.coordinate_type is CoordinateType.POLAR3D and r.elevation_deg == 3.0
