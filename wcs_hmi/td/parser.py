"""
@file       parser.py
@brief      Parser-adapter architecture for TD target messages (JSON first).

@details
Pipeline: ``bytes --(MessageAdapter)--> list[dict] --(normalize_record)--> TargetRecord``.
A new wire format is added by implementing :class:`MessageAdapter` and registering it
in :data:`ADAPTERS`; normalisation/validation is shared.

JSON envelope: a single target object, or ``{"targets": [ {...}, ... ]}``.

Common fields (every record)
    ``target_id`` (alias ``id``)   str/int, mandatory
    ``timestamp``                  ISO-8601 with timezone (e.g. ``2026-11-19T10:00:00.250Z``)
                                   or UNIX epoch **seconds** (number). Alternatively
                                   ``timestamp_ms`` = UNIX epoch milliseconds. Mandatory.
    ``source_id`` (alias ``source``) optional; defaults to the configured source name
    ``quality``                    optional finite number (source-defined scale, passed through)
    ``units``                      optional object; only ``m`` for lengths and ``deg``
                                   for angles are accepted. Anything else is rejected
                                   (units are never guessed or converted).

Schemas (units fixed: metres, degrees; bearing 0 = true North, clockwise positive;
elevation angle positive above the local horizontal)
    GEO3D       latitude/lat, longitude/lon, altitude/altitude_m/alt (WGS84 ellipsoidal m)
    GEO3D_ELEV  latitude, longitude, elevation (metres; meaning from config
                ``elevation_meaning``: ``height_above_ellipsoid`` or
                ``height_above_reference`` = metres above the configured reference
                position altitude)
    GEO2D       latitude, longitude                    (no height -> tilt assumed)
    POLAR3D     range/range_m, bearing/bearing_deg, elevation_angle/elevation_deg/elevation
    POLAR2D     range, bearing                         (no elevation -> tilt assumed)

AUTO detection (per record): lat+lon with range/bearing -> rejected (ambiguous);
lat+lon+altitude -> GEO3D; lat+lon+elevation -> GEO3D_ELEV; lat+lon+altitude+elevation ->
rejected (ambiguous); lat+lon -> GEO2D; range+bearing+elevation angle -> POLAR3D;
range+bearing -> POLAR2D; anything else -> unsupported schema.
Missing optional quantities are left ``None``; nothing is fabricated.

Target Generator v1 records (recognised by a ``coordinates`` object) are accepted too:
``{"protocol_version":1,"target_id":..,"timestamp":..,"mode":<mode>,"coordinates":{..},
"units":{..}}``. The ``mode`` field selects the schema explicitly (no auto-detection):

    latitude_longitude_altitude   -> GEO3D
    latitude_longitude            -> GEO2D
    range_bearing_elevation       -> POLAR3D  (``elevation`` is the elevation ANGLE)
    range_bearing                 -> POLAR2D
    latitude_longitude_elevation  -> REJECTED: an elevation angle paired with a
                                     geographic position has no defined origin, and
                                     must not be confused with GEO3D_ELEV (a height).

``sequence``, ``dimension`` and ``elapsed_s`` are informational; ``dimension`` must
agree with the mode when present. If the configured schema is not AUTO it must match
the packet's mode.
"""

from __future__ import annotations

import json
import math
from datetime import datetime
from typing import Any, Dict, List, Optional, Protocol, Tuple

from wcs_hmi.td.models import CoordinateType, TargetRecord

MAX_RECORDS_PER_PACKET = 256
_MAX_EPOCH_SECONDS = 1.0e11  # values above this look like milliseconds -> rejected as ambiguous

_LAT_KEYS = ("latitude", "lat")
_LON_KEYS = ("longitude", "lon")
_ALT_KEYS = ("altitude", "altitude_m", "alt")
_RANGE_KEYS = ("range", "range_m")
_BEARING_KEYS = ("bearing", "bearing_deg")
_ELEV_ANGLE_KEYS = ("elevation_angle", "elevation_deg")
_LENGTH_UNITS = {"m", "meter", "meters", "metre", "metres"}
_ANGLE_UNITS = {"deg", "degree", "degrees"}


class ParseError(ValueError):
    """Raised with an operator-readable reason when a packet/record is rejected."""


class MessageAdapter(Protocol):
    name: str

    def decode(self, data: bytes) -> List[Dict[str, Any]]:
        """Return raw record dicts or raise ParseError."""


class JsonAdapter:
    name = "JSON"

    def decode(self, data: bytes) -> List[Dict[str, Any]]:
        try:
            text = data.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ParseError(f"not UTF-8 ({exc.reason})") from None
        try:
            obj = json.loads(text, parse_constant=_reject_constant)
        except ParseError:
            raise
        except (ValueError, RecursionError) as exc:
            raise ParseError(f"malformed JSON ({exc})") from None
        if isinstance(obj, dict) and "targets" in obj:
            targets = obj.get("targets")
            if not isinstance(targets, list):
                raise ParseError("'targets' must be a list")
            if not targets:
                raise ParseError("'targets' list is empty")
            if len(targets) > MAX_RECORDS_PER_PACKET:
                raise ParseError(f"too many records in one packet ({len(targets)} > {MAX_RECORDS_PER_PACKET})")
            records = targets
        elif isinstance(obj, dict):
            records = [obj]
        else:
            raise ParseError("top-level JSON must be an object")
        for item in records:
            if not isinstance(item, dict):
                raise ParseError("each target record must be a JSON object")
        return records


def _reject_constant(name: str) -> Any:
    raise ParseError(f"non-finite JSON constant '{name}'")


ADAPTERS: Dict[str, MessageAdapter] = {"JSON": JsonAdapter()}


def _first(record: Dict[str, Any], keys: Tuple[str, ...]) -> Tuple[Optional[str], Any]:
    found = [(k, record[k]) for k in keys if k in record and record[k] is not None]
    if len(found) > 1:
        names = ", ".join(k for k, _v in found)
        raise ParseError(f"conflicting duplicate fields ({names})")
    return found[0] if found else (None, None)


def _num(record: Dict[str, Any], keys: Tuple[str, ...], label: str) -> Optional[float]:
    key, value = _first(record, keys)
    if key is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ParseError(f"{label} ('{key}') must be a number")
    value = float(value)
    if not math.isfinite(value):
        raise ParseError(f"{label} ('{key}') must be finite")
    return value


def _parse_timestamp(record: Dict[str, Any]) -> float:
    has_ts = "timestamp" in record and record["timestamp"] is not None
    has_ms = "timestamp_ms" in record and record["timestamp_ms"] is not None
    if has_ts and has_ms:
        raise ParseError("both 'timestamp' and 'timestamp_ms' given")
    if has_ms:
        value = record["timestamp_ms"]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            raise ParseError("timestamp_ms must be a finite number")
        return float(value) / 1000.0
    if not has_ts:
        raise ParseError("missing mandatory field 'timestamp'")
    value = record["timestamp"]
    if isinstance(value, bool):
        raise ParseError("timestamp must be ISO-8601 text or epoch seconds")
    if isinstance(value, (int, float)):
        value = float(value)
        if not math.isfinite(value) or value <= 0.0:
            raise ParseError("timestamp must be a positive finite epoch-seconds value")
        if value > _MAX_EPOCH_SECONDS:
            raise ParseError("numeric timestamp looks like milliseconds; send seconds or use 'timestamp_ms'")
        return value
    if isinstance(value, str):
        text = value.strip()
        if text.endswith("Z") or text.endswith("z"):
            text = text[:-1] + "+00:00"
        try:
            dt = datetime.fromisoformat(text)
        except ValueError:
            raise ParseError(f"timestamp '{value}' is not ISO-8601") from None
        if dt.tzinfo is None:
            raise ParseError("ISO-8601 timestamp has no timezone (ambiguous)")
        return dt.timestamp()
    raise ParseError("timestamp must be ISO-8601 text or epoch seconds")


def _check_units(record: Dict[str, Any]) -> None:
    units = record.get("units")
    if units is None:
        return
    if not isinstance(units, dict):
        raise ParseError("'units' must be an object")
    for key, unit in units.items():
        unit_norm = str(unit).strip().lower()
        key_norm = str(key).strip().lower()
        if key_norm in ("range", "altitude", "elevation_height", "length", "distance", "height"):
            if unit_norm not in _LENGTH_UNITS:
                raise ParseError(f"unsupported unit '{unit}' for {key} (only metres accepted)")
        elif key_norm in ("bearing", "elevation_angle", "angle", "latitude", "longitude", "lat", "lon"):
            if unit_norm not in _ANGLE_UNITS:
                raise ParseError(f"unsupported unit '{unit}' for {key} (only degrees accepted)")
        elif key_norm == "elevation":
            if unit_norm not in _LENGTH_UNITS | _ANGLE_UNITS:
                raise ParseError(f"unsupported unit '{unit}' for elevation")
        else:
            raise ParseError(f"unknown units entry '{key}'")


_TG_MODES: Dict[str, Tuple[CoordinateType, Tuple[str, ...]]] = {
    "latitude_longitude_altitude": (CoordinateType.GEO3D, ("latitude", "longitude", "altitude")),
    "latitude_longitude": (CoordinateType.GEO2D, ("latitude", "longitude")),
    "range_bearing_elevation": (CoordinateType.POLAR3D, ("range", "bearing", "elevation")),
    "range_bearing": (CoordinateType.POLAR2D, ("range", "bearing")),
}
_TG_REJECTED_MODES = {
    "latitude_longitude_elevation": (
        "Target Generator mode 'latitude_longitude_elevation' carries an elevation ANGLE with a "
        "geographic position (no defined origin); unsupported"
    ),
}
_ALL_COORD_KEYS = _LAT_KEYS + _LON_KEYS + _ALT_KEYS + _RANGE_KEYS + _BEARING_KEYS + _ELEV_ANGLE_KEYS + ("elevation",)


def is_target_generator_v1(record: Dict[str, Any]) -> bool:
    return isinstance(record.get("coordinates"), dict) or "coordinates" in record


def adapt_target_generator_v1(record: Dict[str, Any]) -> Tuple[Dict[str, Any], CoordinateType]:
    """Flatten a Target Generator v1 record into the native field names; return its schema."""
    version = record.get("protocol_version")
    if version is not None and (isinstance(version, bool) or version != 1):
        raise ParseError(f"unsupported Target Generator protocol_version {version!r}")
    coords = record.get("coordinates")
    if not isinstance(coords, dict):
        raise ParseError("'coordinates' must be an object")
    mode = record.get("mode")
    if not isinstance(mode, str) or not mode.strip():
        raise ParseError("Target Generator record needs a 'mode'")
    mode = mode.strip().lower()
    if mode in _TG_REJECTED_MODES:
        raise ParseError(_TG_REJECTED_MODES[mode])
    if mode not in _TG_MODES:
        raise ParseError(f"unsupported Target Generator mode '{mode}'")
    ctype, keys = _TG_MODES[mode]
    clash = [k for k in _ALL_COORD_KEYS if k in record and record[k] is not None]
    if clash:
        raise ParseError(f"ambiguous record: coordinate fields both inside and outside 'coordinates' ({', '.join(clash)})")
    missing = [k for k in keys if coords.get(k) is None]
    if missing:
        raise ParseError(f"mode '{mode}' requires coordinates.{', coordinates.'.join(missing)}")
    extra = [k for k in coords if k not in keys]
    if extra:
        raise ParseError(f"unexpected coordinates for mode '{mode}': {', '.join(sorted(map(str, extra)))}")
    dimension = record.get("dimension")
    if dimension is not None and (isinstance(dimension, bool) or dimension != len(keys)):
        raise ParseError(f"dimension {dimension!r} does not match mode '{mode}'")

    is_polar = ctype in (CoordinateType.POLAR3D, CoordinateType.POLAR2D)
    rename = {"elevation": "elevation_angle"} if is_polar else {}
    flat = {k: v for k, v in record.items() if k not in ("coordinates", "units", "mode")}
    for key in keys:
        flat[rename.get(key, key)] = coords[key]
    units = record.get("units")
    if units is not None:
        if not isinstance(units, dict):
            raise ParseError("'units' must be an object")
        flat["units"] = {rename.get(str(k), str(k)): v for k, v in units.items()}
    return flat, ctype


def detect_schema(record: Dict[str, Any]) -> CoordinateType:
    def has(keys: Tuple[str, ...]) -> bool:
        return any(k in record and record[k] is not None for k in keys)

    has_geo = has(_LAT_KEYS) or has(_LON_KEYS)
    has_polar = has(_RANGE_KEYS) or has(_BEARING_KEYS)
    has_elev = "elevation" in record and record["elevation"] is not None
    if has_geo and has_polar:
        raise ParseError("ambiguous record: both geographic and polar fields present")
    if has_geo:
        if not (has(_LAT_KEYS) and has(_LON_KEYS)):
            raise ParseError("geographic record needs both latitude and longitude")
        if has(_ALT_KEYS) and has_elev:
            raise ParseError("ambiguous record: both altitude and elevation present")
        if has(_ALT_KEYS):
            return CoordinateType.GEO3D
        if has_elev:
            return CoordinateType.GEO3D_ELEV
        return CoordinateType.GEO2D
    if has_polar:
        if not (has(_RANGE_KEYS) and has(_BEARING_KEYS)):
            raise ParseError("polar record needs both range and bearing")
        if has(_ELEV_ANGLE_KEYS) or has_elev:
            return CoordinateType.POLAR3D
        return CoordinateType.POLAR2D
    raise ParseError("unsupported schema: no recognised coordinate fields")


def normalize_record(
    record: Dict[str, Any],
    *,
    schema: str,
    elevation_meaning: str,
    default_source: str,
    receive_timestamp: float,
) -> TargetRecord:
    """Validate one raw record and return a normalised :class:`TargetRecord`."""
    original = record
    packet_schema: Optional[CoordinateType] = None
    if is_target_generator_v1(record):
        record, packet_schema = adapt_target_generator_v1(record)
    _check_units(record)
    tid_key, tid = _first(record, ("target_id", "id"))
    if tid_key is None or isinstance(tid, bool) or not isinstance(tid, (str, int)):
        raise ParseError("missing mandatory field 'target_id'")
    target_id = str(tid).strip()
    if not target_id or len(target_id) > 64:
        raise ParseError("target_id must be 1..64 characters")
    src_key, src = _first(record, ("source_id", "source"))
    source_id = str(src).strip()[:64] if src_key is not None else str(default_source)
    timestamp = _parse_timestamp(record)
    quality = _num(record, ("quality",), "quality")

    schema_norm = str(schema or "AUTO").strip().upper()
    if schema_norm == "AUTO":
        ctype = packet_schema if packet_schema is not None else detect_schema(record)
    else:
        try:
            ctype = CoordinateType(schema_norm)
        except ValueError:
            raise ParseError(f"unsupported configured schema '{schema}'") from None
        if packet_schema is not None and packet_schema is not ctype:
            raise ParseError(f"packet mode is {packet_schema.value} but configured schema is {ctype.value}")

    lat = lon = alt = rng = brg = elev_angle = elev_height = None
    meaning: Optional[str] = None
    if ctype.is_geographic:
        lat = _num(record, _LAT_KEYS, "latitude")
        lon = _num(record, _LON_KEYS, "longitude")
        if lat is None or lon is None:
            raise ParseError(f"{ctype.value} requires latitude and longitude")
        if not -90.0 <= lat <= 90.0:
            raise ParseError(f"latitude {lat} out of range -90..90")
        if not -180.0 <= lon <= 180.0:
            raise ParseError(f"longitude {lon} out of range -180..180")
        if ctype is CoordinateType.GEO3D:
            alt = _num(record, _ALT_KEYS, "altitude")
            if alt is None:
                raise ParseError("GEO3D requires altitude")
        elif ctype is CoordinateType.GEO3D_ELEV:
            elev_height = _num(record, ("elevation",), "elevation")
            if elev_height is None:
                raise ParseError("GEO3D_ELEV requires elevation")
            meaning = str(elevation_meaning or "").strip().lower()
            if meaning not in ("height_above_ellipsoid", "height_above_reference"):
                raise ParseError("elevation_meaning not configured; cannot interpret 'elevation'")
            if meaning == "height_above_ellipsoid":
                alt = elev_height
            # height_above_reference: converted to altitude by the coordinate stage,
            # which knows the configured reference altitude.
        for value, label in ((alt, "altitude"), (elev_height, "elevation")):
            if value is not None and not -1000.0 <= value <= 100_000.0:
                raise ParseError(f"{label} {value} m out of range -1000..100000")
    else:
        rng = _num(record, _RANGE_KEYS, "range")
        brg = _num(record, _BEARING_KEYS, "bearing")
        if rng is None or brg is None:
            raise ParseError(f"{ctype.value} requires range and bearing")
        if rng < 0.0:
            raise ParseError(f"range {rng} must be >= 0")
        if not 0.0 <= brg <= 360.0:
            raise ParseError(f"bearing {brg} out of range 0..360")
        brg = 0.0 if brg == 360.0 else brg
        if ctype is CoordinateType.POLAR3D:
            elev_angle = _num(record, _ELEV_ANGLE_KEYS, "elevation angle")
            if elev_angle is None:
                elev_angle = _num(record, ("elevation",), "elevation angle")
            if elev_angle is None:
                raise ParseError("POLAR3D requires an elevation angle")
            if not -90.0 <= elev_angle <= 90.0:
                raise ParseError(f"elevation angle {elev_angle} out of range -90..90")

    return TargetRecord(
        target_id=target_id,
        source_id=source_id,
        timestamp=float(timestamp),
        receive_timestamp=float(receive_timestamp),
        coordinate_type=ctype,
        latitude=lat,
        longitude=lon,
        altitude_m=alt,
        range_m=rng,
        bearing_deg=brg,
        elevation_deg=elev_angle,
        quality=quality,
        valid=True,
        stale=False,
        raw_message=dict(original),
        elevation_height_m=elev_height,
        elevation_meaning=meaning,
    )


class TargetParser:
    """Packet -> records, enforcing size limits. Per-record errors are reported, not raised."""

    def __init__(
        self,
        *,
        message_format: str = "JSON",
        schema: str = "AUTO",
        elevation_meaning: str = "height_above_ellipsoid",
        default_source: str = "",
        max_packet_bytes: int = 65535,
    ) -> None:
        fmt = str(message_format or "JSON").strip().upper()
        if fmt not in ADAPTERS:
            raise ValueError(f"unsupported message format '{message_format}'")
        self._adapter = ADAPTERS[fmt]
        self._schema = schema
        self._elevation_meaning = elevation_meaning
        self._default_source = default_source
        self._max_packet_bytes = int(max_packet_bytes)

    def parse(self, data: bytes, receive_timestamp: float) -> Tuple[List[TargetRecord], List[str]]:
        """Return (records, errors). A packet-level error yields ([], [reason])."""
        if len(data) > self._max_packet_bytes:
            return [], [f"packet too large ({len(data)} > {self._max_packet_bytes} bytes)"]
        if not data:
            return [], ["empty packet"]
        try:
            raw_records = self._adapter.decode(data)
        except ParseError as exc:
            return [], [str(exc)]
        records: List[TargetRecord] = []
        errors: List[str] = []
        for raw in raw_records:
            try:
                records.append(
                    normalize_record(
                        raw,
                        schema=self._schema,
                        elevation_meaning=self._elevation_meaning,
                        default_source=self._default_source,
                        receive_timestamp=receive_timestamp,
                    )
                )
            except ParseError as exc:
                tid = raw.get("target_id", raw.get("id", "?")) if isinstance(raw, dict) else "?"
                errors.append(f"target {str(tid)[:64]}: {exc}")
        return records, errors
