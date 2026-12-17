"""TD parser: five schemas, missing fields, malformed input, units, timestamps."""

import json

import pytest

from wcs_hmi.td.models import CoordinateType
from wcs_hmi.td.parser import ParseError, TargetParser, normalize_record

NOW = 1_800_000_000.0


def parse(obj, **kwargs):
    parser = TargetParser(**kwargs)
    data = obj if isinstance(obj, bytes) else json.dumps(obj).encode()
    return parser.parse(data, NOW)


def one(obj, **kwargs):
    records, errors = parse(obj, **kwargs)
    assert errors == [], errors
    assert len(records) == 1
    return records[0]


def test_geo3d():
    r = one({"target_id": "T1", "timestamp": NOW, "latitude": 10.0, "longitude": 20.0, "altitude": 150.0})
    assert r.coordinate_type is CoordinateType.GEO3D
    assert (r.latitude, r.longitude, r.altitude_m) == (10.0, 20.0, 150.0)
    assert r.range_m is None and r.bearing_deg is None and r.elevation_deg is None


def test_geo3d_elevation_height_above_ellipsoid():
    r = one({"id": 7, "timestamp": NOW, "lat": 10.0, "lon": 20.0, "elevation": 300.0})
    assert r.coordinate_type is CoordinateType.GEO3D_ELEV
    assert r.target_id == "7"
    assert r.altitude_m == 300.0 and r.elevation_height_m == 300.0
    assert r.elevation_meaning == "height_above_ellipsoid"


def test_geo3d_elevation_height_above_reference_defers_altitude():
    r = one(
        {"target_id": "T", "timestamp": NOW, "lat": 10.0, "lon": 20.0, "elevation": 30.0},
        elevation_meaning="height_above_reference",
    )
    assert r.altitude_m is None and r.elevation_height_m == 30.0
    assert r.elevation_meaning == "height_above_reference"


def test_geo2d_leaves_altitude_none():
    r = one({"target_id": "T", "timestamp": NOW, "latitude": 1.0, "longitude": 2.0})
    assert r.coordinate_type is CoordinateType.GEO2D
    assert r.altitude_m is None


def test_polar3d_and_polar2d():
    r3 = one({"target_id": "P", "timestamp": NOW, "range": 1500.0, "bearing": 45.0, "elevation_angle": 3.0})
    assert r3.coordinate_type is CoordinateType.POLAR3D and r3.elevation_deg == 3.0
    r3b = one({"target_id": "P", "timestamp": NOW, "range_m": 10.0, "bearing_deg": 1.0, "elevation": -2.0})
    assert r3b.coordinate_type is CoordinateType.POLAR3D and r3b.elevation_deg == -2.0
    r2 = one({"target_id": "Q", "timestamp": NOW, "range": 800.0, "bearing": 360.0})
    assert r2.coordinate_type is CoordinateType.POLAR2D
    assert r2.elevation_deg is None and r2.bearing_deg == 0.0


def test_targets_list_and_default_source():
    records, errors = parse(
        {"targets": [
            {"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1},
            {"target_id": "B", "timestamp": NOW, "range": 1, "bearing": 1, "source_id": "RADAR9"},
            {"target_id": "C", "timestamp": NOW},
        ]},
        default_source="RADAR1",
    )
    assert [r.target_id for r in records] == ["A", "B"]
    assert [r.source_id for r in records] == ["RADAR1", "RADAR9"]
    assert len(errors) == 1 and "unsupported schema" in errors[0]


@pytest.mark.parametrize(
    "obj, fragment",
    [
        ({"timestamp": NOW, "range": 1, "bearing": 1}, "target_id"),
        ({"target_id": "A", "range": 1, "bearing": 1}, "timestamp"),
        ({"target_id": "A", "timestamp": NOW, "range": 1}, "range and bearing"),
        ({"target_id": "A", "timestamp": NOW, "latitude": 1}, "latitude and longitude"),
        ({"target_id": "A", "timestamp": NOW, "latitude": 91, "longitude": 0}, "latitude"),
        ({"target_id": "A", "timestamp": NOW, "latitude": 0, "longitude": 181}, "longitude"),
        ({"target_id": "A", "timestamp": NOW, "range": -1, "bearing": 1}, "range"),
        ({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 361}, "bearing"),
        ({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1, "elevation_angle": 95}, "elevation"),
        ({"target_id": "A", "timestamp": NOW, "range": "1", "bearing": 1}, "number"),
        ({"target_id": "A", "timestamp": NOW, "range": True, "bearing": 1}, "number"),
        ({"target_id": "A", "timestamp": NOW, "latitude": 1, "longitude": 1, "range": 1, "bearing": 1}, "ambiguous"),
        ({"target_id": "A", "timestamp": NOW, "latitude": 1, "longitude": 1, "altitude": 1, "elevation": 1}, "ambiguous"),
        ({"target_id": "A", "timestamp": NOW * 1000, "range": 1, "bearing": 1}, "milliseconds"),
        ({"target_id": "A", "timestamp": "2026-11-19T10:00:00", "range": 1, "bearing": 1}, "timezone"),
        ({"target_id": "A", "timestamp": "yesterday", "range": 1, "bearing": 1}, "ISO-8601"),
        ({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1, "units": {"range": "km"}}, "unit"),
        ({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1, "units": {"bearing": "rad"}}, "unit"),
        ({"target_id": "A", "timestamp": NOW, "range": 1, "range_m": 2, "bearing": 1}, "conflicting"),
    ],
)
def test_invalid_records_rejected_with_reason(obj, fragment):
    records, errors = parse(obj)
    assert records == []
    assert len(errors) == 1 and fragment in errors[0], errors


def test_iso_timestamp_and_timestamp_ms():
    r = one({"target_id": "A", "timestamp": "2026-11-19T10:00:00.500Z", "range": 1, "bearing": 1})
    assert abs(r.timestamp - 1795082400.5) < 1e-6
    r2 = one({"target_id": "A", "timestamp_ms": 1795082400500, "range": 1, "bearing": 1})
    assert abs(r2.timestamp - 1795082400.5) < 1e-6


def test_explicit_metric_units_accepted():
    r = one({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1, "units": {"range": "m", "bearing": "deg"}})
    assert r.range_m == 1.0


@pytest.mark.parametrize(
    "data, fragment",
    [
        (b"{not json", "malformed JSON"),
        (b"[1,2,3]", "top-level"),
        (b'{"targets": 5}', "'targets' must be a list"),
        (b'{"targets": []}', "empty"),
        (b'{"targets": [1]}', "JSON object"),
        (b"\xff\xfe", "UTF-8"),
        (b'{"target_id":"A","timestamp":1,"range":NaN,"bearing":1}', "non-finite"),
        (b"", "empty packet"),
    ],
)
def test_malformed_packets(data, fragment):
    records, errors = parse(data)
    assert records == [] and len(errors) == 1 and fragment in errors[0], errors


def test_max_packet_size():
    data = json.dumps({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1, "pad": "x" * 500}).encode()
    records, errors = TargetParser(max_packet_bytes=100).parse(data, NOW)
    assert records == [] and "too large" in errors[0]


def test_forced_schema_requires_its_fields():
    records, errors = parse({"target_id": "A", "timestamp": NOW, "range": 1, "bearing": 1}, schema="GEO3D")
    assert records == [] and "latitude" in errors[0]
    r = one({"target_id": "A", "timestamp": NOW, "lat": 1.0, "lon": 1.0, "alt": 9.0}, schema="GEO2D")
    assert r.coordinate_type is CoordinateType.GEO2D and r.altitude_m is None


def test_normalize_record_raises_parse_error():
    with pytest.raises(ParseError):
        normalize_record({}, schema="AUTO", elevation_meaning="height_above_ellipsoid", default_source="", receive_timestamp=NOW)
