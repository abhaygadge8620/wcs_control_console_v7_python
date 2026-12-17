"""
@file       coordinate.py
@brief      TD coordinate conversion: geodetic -> local ENU -> range/bearing/elevation -> pan/tilt.

@details
Local frame
    Origin  : the mount position (``td_reference.orig_*``). If the mount position is
              empty but the ship/platform reference position (``ref_*``) is set, the
              reference position is used as origin and the solution is labelled
              ``origin=REFERENCE`` so the operator sees the approximation. With both
              empty, geographic targets are unusable (never guessed).
    Axes    : North-East-Up (computed as ENU: x=East, y=North, z=Up) tangent to the
              WGS84 ellipsoid at the origin.
    bearing : atan2(East, North), 0 deg = true North, clockwise positive, 0..360.
    elevation angle : atan2(Up, horizontal), positive above the local horizontal.
    range   : slant (3D) distance; ``horizontal_m`` is the ground-plane distance.

Polar inputs
    ``polar_origin = MOUNT``      range/bearing/elevation are already relative to the mount.
    ``polar_origin = REFERENCE``  they are relative to the reference position (sensor);
                                  converted through ECEF to the mount frame (parallax).

Drive angles (2D mount)
    pan  = sign * wrap180(bearing - mount_heading_deg), sign = +1 when the drive's
           positive PAN direction is clockwise (``pan_clockwise_positive``).
           This matches the app's UI-degree convention (``_ui_deg_to_lcs_deg`` is an
           identity; ``zero_offset_deg`` only maps raw encoder feedback to UI degrees).
    tilt = elevation angle when known, otherwise ``default_tilt_deg`` flagged as
           "tilt assumed".
    Limits are checked, never clamped.

Only the WGS84 datum is supported.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from wcs_hmi.td.models import CoordinateType, GeoPosition, LocalSolution, TargetRecord

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


class ConversionError(ValueError):
    pass


def wrap180(angle_deg: float) -> float:
    """Wrap to [-180, 180)."""
    return ((float(angle_deg) + 180.0) % 360.0) - 180.0


def wrap360(angle_deg: float) -> float:
    value = float(angle_deg) % 360.0
    return 0.0 if value >= 360.0 else value


def geodetic_to_ecef(lat_deg: float, lon_deg: float, h_m: float) -> Tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + h_m) * math.cos(lat) * math.cos(lon)
    y = (n + h_m) * math.cos(lat) * math.sin(lon)
    z = (n * (1.0 - WGS84_E2) + h_m) * sin_lat
    return x, y, z


def ecef_to_enu(
    xyz: Tuple[float, float, float], origin: GeoPosition
) -> Tuple[float, float, float]:
    ox, oy, oz = geodetic_to_ecef(origin.latitude, origin.longitude, origin.altitude_m)
    dx, dy, dz = xyz[0] - ox, xyz[1] - oy, xyz[2] - oz
    lat = math.radians(origin.latitude)
    lon = math.radians(origin.longitude)
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    east = -so * dx + co * dy
    north = -sl * co * dx - sl * so * dy + cl * dz
    up = cl * co * dx + cl * so * dy + sl * dz
    return east, north, up


def enu_to_ecef(enu: Tuple[float, float, float], origin: GeoPosition) -> Tuple[float, float, float]:
    east, north, up = enu
    lat = math.radians(origin.latitude)
    lon = math.radians(origin.longitude)
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    dx = -so * east - sl * co * north + cl * co * up
    dy = co * east - sl * so * north + cl * so * up
    dz = cl * north + sl * up
    ox, oy, oz = geodetic_to_ecef(origin.latitude, origin.longitude, origin.altitude_m)
    return ox + dx, oy + dy, oz + dz


def enu_to_rbe(east: float, north: float, up: float) -> Tuple[float, float, float, float]:
    """Return (slant_range_m, bearing_deg, elevation_deg, horizontal_m)."""
    horizontal = math.hypot(east, north)
    slant = math.sqrt(horizontal * horizontal + up * up)
    bearing = wrap360(math.degrees(math.atan2(east, north)))
    elevation = math.degrees(math.atan2(up, horizontal)) if slant > 0.0 else 0.0
    return slant, bearing, elevation, horizontal


def polar_to_enu(range_m: float, bearing_deg: float, elevation_deg: float) -> Tuple[float, float, float]:
    b = math.radians(bearing_deg)
    e = math.radians(elevation_deg)
    horizontal = range_m * math.cos(e)
    return horizontal * math.sin(b), horizontal * math.cos(b), range_m * math.sin(e)


@dataclass(frozen=True)
class ConversionConfig:
    datum: str = "WGS84"
    reference: Optional[GeoPosition] = None  # ship/platform reference position
    mount: Optional[GeoPosition] = None  # original (mount) position
    mount_heading_deg: float = 0.0
    pan_clockwise_positive: bool = True
    default_tilt_deg: float = 0.0
    polar_origin: str = "MOUNT"

    @staticmethod
    def from_app_config(cfg) -> "ConversionConfig":
        ref = cfg.td_reference

        def _pos(lat, lon, alt) -> Optional[GeoPosition]:
            if lat is None or lon is None or alt is None:
                return None
            if not all(math.isfinite(float(v)) for v in (lat, lon, alt)):
                return None
            return GeoPosition(float(lat), float(lon), float(alt))

        return ConversionConfig(
            datum=str(ref.datum or "WGS84").upper(),
            reference=_pos(ref.ref_latitude, ref.ref_longitude, ref.ref_altitude_m),
            mount=_pos(ref.orig_latitude, ref.orig_longitude, ref.orig_altitude_m),
            mount_heading_deg=float(ref.mount_heading_deg),
            pan_clockwise_positive=bool(ref.pan_clockwise_positive),
            default_tilt_deg=float(cfg.target_designator.default_tilt_deg),
            polar_origin=str(cfg.td_receiver.polar_origin or "MOUNT").upper(),
        )


def bearing_to_pan(bearing_deg: float, cfg: ConversionConfig) -> float:
    sign = 1.0 if cfg.pan_clockwise_positive else -1.0
    pan = sign * wrap180(float(bearing_deg) - float(cfg.mount_heading_deg))
    return 0.0 if pan == 0.0 else pan  # normalise -0.0


def convert(record: TargetRecord, cfg: ConversionConfig) -> LocalSolution:
    """Convert one target to the mount frame and to pan/tilt. Raises ConversionError."""
    if cfg.datum != "WGS84":
        raise ConversionError(f"unsupported datum '{cfg.datum}'")
    notes = []
    ctype = record.coordinate_type

    if ctype.is_geographic:
        if cfg.mount is not None:
            origin, origin_label = cfg.mount, "MOUNT"
        elif cfg.reference is not None:
            origin, origin_label = cfg.reference, "REFERENCE"
            notes.append("mount position not set: reference position used as origin")
        else:
            raise ConversionError("no reference or mount position configured; geographic target cannot be converted")
        altitude = record.altitude_m
        if ctype is CoordinateType.GEO3D_ELEV and record.elevation_meaning == "height_above_reference":
            if cfg.reference is None:
                raise ConversionError("elevation is height_above_reference but no reference position is configured")
            altitude = float(cfg.reference.altitude_m) + float(record.elevation_height_m or 0.0)
        assert record.latitude is not None and record.longitude is not None
        if altitude is None:
            # 2D: only the horizontal geometry is meaningful. Evaluate at origin height so
            # bearing/horizontal distance are correct; elevation/slant range stay unknown.
            ecef = geodetic_to_ecef(record.latitude, record.longitude, origin.altitude_m)
            east, north, _up = ecef_to_enu(ecef, origin)
            _slant, bearing, _elev, horizontal = enu_to_rbe(east, north, 0.0)
            return LocalSolution(
                bearing_deg=bearing,
                elevation_deg=None,
                range_m=None,
                horizontal_m=horizontal,
                up_m=None,
                pan_deg=bearing_to_pan(bearing, cfg),
                tilt_deg=float(cfg.default_tilt_deg),
                tilt_assumed=True,
                origin_label=origin_label,
                notes=tuple(notes + ["no target height: tilt assumed"]),
            )
        ecef = geodetic_to_ecef(record.latitude, record.longitude, altitude)
        east, north, up = ecef_to_enu(ecef, origin)
        slant, bearing, elevation, horizontal = enu_to_rbe(east, north, up)
        return LocalSolution(
            bearing_deg=bearing,
            elevation_deg=elevation,
            range_m=slant,
            horizontal_m=horizontal,
            up_m=up,
            pan_deg=bearing_to_pan(bearing, cfg),
            tilt_deg=elevation,
            tilt_assumed=False,
            origin_label=origin_label,
            notes=tuple(notes),
        )

    # Polar input.
    assert record.range_m is not None and record.bearing_deg is not None
    has_elevation = record.elevation_deg is not None
    if cfg.polar_origin == "REFERENCE":
        if cfg.reference is None or cfg.mount is None:
            raise ConversionError("polar_origin=REFERENCE requires both reference and mount positions")
        elev_for_geometry = float(record.elevation_deg) if has_elevation else 0.0
        enu_ref = polar_to_enu(float(record.range_m), float(record.bearing_deg), elev_for_geometry)
        ecef = enu_to_ecef(enu_ref, cfg.reference)
        east, north, up = ecef_to_enu(ecef, cfg.mount)
        slant, bearing, elevation, horizontal = enu_to_rbe(east, north, up)
        if not has_elevation:
            return LocalSolution(
                bearing_deg=bearing,
                elevation_deg=None,
                range_m=None,
                horizontal_m=horizontal,
                up_m=None,
                pan_deg=bearing_to_pan(bearing, cfg),
                tilt_deg=float(cfg.default_tilt_deg),
                tilt_assumed=True,
                origin_label="MOUNT (from REFERENCE polar)",
                notes=("no elevation angle: tilt assumed",),
            )
        return LocalSolution(
            bearing_deg=bearing,
            elevation_deg=elevation,
            range_m=slant,
            horizontal_m=horizontal,
            up_m=up,
            pan_deg=bearing_to_pan(bearing, cfg),
            tilt_deg=elevation,
            tilt_assumed=False,
            origin_label="MOUNT (from REFERENCE polar)",
        )

    bearing = float(record.bearing_deg)
    if has_elevation:
        elevation = float(record.elevation_deg)
        east, north, up = polar_to_enu(float(record.range_m), bearing, elevation)
        return LocalSolution(
            bearing_deg=bearing,
            elevation_deg=elevation,
            range_m=float(record.range_m),
            horizontal_m=math.hypot(east, north),
            up_m=up,
            pan_deg=bearing_to_pan(bearing, cfg),
            tilt_deg=elevation,
            tilt_assumed=False,
            origin_label="MOUNT",
        )
    # POLAR2D: the reported range is taken as horizontal distance only for display.
    return LocalSolution(
        bearing_deg=bearing,
        elevation_deg=None,
        range_m=float(record.range_m),
        horizontal_m=None,
        up_m=None,
        pan_deg=bearing_to_pan(bearing, cfg),
        tilt_deg=float(cfg.default_tilt_deg),
        tilt_assumed=True,
        origin_label="MOUNT",
        notes=("no elevation angle: tilt assumed",),
    )


def check_drive_limits(
    pan_deg: float, tilt_deg: float, pan_limits: Tuple[float, float], tilt_limits: Tuple[float, float]
) -> str:
    """Return '' when inside limits, else an operator-readable reason. Never clamps."""
    reasons = []
    if not pan_limits[0] <= pan_deg <= pan_limits[1]:
        reasons.append(f"PAN {pan_deg:+.2f} outside [{pan_limits[0]:g}, {pan_limits[1]:g}]")
    if not tilt_limits[0] <= tilt_deg <= tilt_limits[1]:
        reasons.append(f"TILT {tilt_deg:+.2f} outside [{tilt_limits[0]:g}, {tilt_limits[1]:g}]")
    return ("out of drive limits: " + "; ".join(reasons)) if reasons else ""
