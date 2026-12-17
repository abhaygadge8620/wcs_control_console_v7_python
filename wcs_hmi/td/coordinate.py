"""
@file       coordinate.py
@brief      TD coordinate conversion for a MOVING ship:
            geodetic -> local ENU -> ship frame -> pan/tilt.

@details
Ship pose (``ShipPose``, resolved by ``resolve_pose`` at every conversion)
    heading   live IMU heading (``heading_source = IMU``) or ``static_heading_deg``.
    position  ENU origin = live IMU position (``position_source = IMU``) or the static
              mount position. With the IMU, the mount is offset from the origin by the
              lever arm (forward, starboard, up) given in the ship frame.
    A missing / stale / invalid IMU source makes heading- or position-dependent targets
    unconvertible ("no valid ship heading/position"); only ``fallback_to_static = true``
    allows the static values, and the result is then flagged ``STATIC FALLBACK``.

Lever arm (``lever_arm_enu``)
    forward/starboard are rotated into East/North with the live heading psi (clockwise
    from North); ``up`` is applied along the local vertical. Ship roll/pitch effects on
    the lever arm are ignored (small-angle approximation: at 5 deg roll a 1.255 m arm
    moves about 0.11 m horizontally, negligible against target ranges).

Local frame
    WGS84 geodetic -> ECEF -> ENU tangent at the ENU origin (x=East, y=North, z=Up).
    The target vector relative to the mount is (target ENU) - (lever-arm ENU).
    azimuth_true = atan2(east, north), 0 = true North, clockwise.
    elevation    = atan2(up, horizontal).

Drive angles
    heading only (default):
        pan  = pan_sign * wrap180(azimuth_true - heading - mount_yaw_offset_deg)
        tilt = elevation (``default_tilt_deg`` labelled "tilt assumed" for 2D input)
    attitude compensation (``use_attitude_compensation = true``):
        The line of sight is rotated from local level into the ship body frame with the
        aerospace Z-Y-X (yaw-pitch-roll) sequence
            v_body = Rx(roll)^T * Ry(pitch)^T * Rz(heading)^T * v_NED
        body x = bow, y = starboard, z = down. Assumed IMU Euler convention (NOT
        verifiable from this repository): roll positive = starboard side down,
        pitch positive = bow up, heading clockwise from North.
        pan  = pan_sign * wrap180(atan2(y, x) - mount_yaw_offset_deg)
        tilt = atan2(-z, hypot(x, y))
    Limits are checked, never clamped.

    PAN 0 is the ship's bow (plus ``mount_yaw_offset_deg``). The repository's UI-degree
    convention (``_ui_deg_to_lcs_deg`` is identity; ``zero_offset_deg`` only maps raw
    encoder feedback) is used as-is; the physical sign and zero of the real drive could
    not be verified from code and stay configurable (``pan_sign``, ``mount_yaw_offset_deg``).

Polar inputs (radar range / bearing / elevation)
    polar_bearing_reference TRUE_NORTH    bearing is true; heading required.
    polar_bearing_reference SHIP_RELATIVE bearing is from the bow; heading not used and
                                          taken as already in the deck plane (no
                                          attitude compensation applied).
    polar_origin MOUNT     measured from the mount.
    polar_origin IMU       measured from the IMU position; the lever arm is removed.
    polar_origin REFERENCE legacy fixed sensor position (static only; requires
                           ``position_source = STATIC``). A radar elsewhere on the ship
                           with its own lever arm is NOT supported.

Only the WGS84 datum is supported. The IMU altitude must use the same reference as
target altitudes (WGS84 ellipsoid assumed; not verifiable from the repository).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any, Optional, Tuple

from wcs_hmi.td.models import CoordinateType, GeoPosition, LocalSolution, TargetRecord

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

LABEL_IMU = "IMU"
LABEL_STATIC = "STATIC"
LABEL_FALLBACK = "STATIC FALLBACK"
NO_POSE = "no valid ship heading/position"


class ConversionError(ValueError):
    pass


class PoseUnavailableError(ConversionError):
    """Heading/position/attitude needed for this target is missing, stale or invalid."""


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


def ecef_to_geodetic(x: float, y: float, z: float) -> GeoPosition:
    """Iterative inverse (converges to < 1e-9 deg / 1 mm in a few steps near the surface)."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    h = 0.0
    for _ in range(8):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        h = p / math.cos(lat) - n if abs(math.cos(lat)) > 1e-12 else abs(z) - n * (1.0 - WGS84_E2)
        lat = math.atan2(z, p * (1.0 - WGS84_E2 * n / (n + h)))
    return GeoPosition(math.degrees(lat), math.degrees(lon), h)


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


def lever_arm_enu(forward_m: float, starboard_m: float, up_m: float, heading_deg: float) -> Tuple[float, float, float]:
    """Ship-frame lever arm -> local (east, north, up). Roll/pitch ignored (small angle)."""
    psi = math.radians(heading_deg)
    east = forward_m * math.sin(psi) + starboard_m * math.cos(psi)
    north = forward_m * math.cos(psi) - starboard_m * math.sin(psi)
    return east, north, float(up_m)


def enu_to_body(
    east: float, north: float, up: float, heading_deg: float, pitch_deg: float, roll_deg: float
) -> Tuple[float, float, float]:
    """Local ENU vector -> ship body (forward, starboard, UP). Z-Y-X order, see module doc."""
    psi, theta, phi = math.radians(heading_deg), math.radians(pitch_deg), math.radians(roll_deg)
    n, e, d = north, east, -up
    # Rz(psi)^T
    x1 = math.cos(psi) * n + math.sin(psi) * e
    y1 = -math.sin(psi) * n + math.cos(psi) * e
    z1 = d
    # Ry(theta)^T
    x2 = math.cos(theta) * x1 - math.sin(theta) * z1
    y2 = y1
    z2 = math.sin(theta) * x1 + math.cos(theta) * z1
    # Rx(phi)^T
    x3 = x2
    y3 = math.cos(phi) * y2 + math.sin(phi) * z2
    z3 = -math.sin(phi) * y2 + math.cos(phi) * z2
    return x3, y3, -z3


# --------------------------------------------------------------------------- pose
@dataclass(frozen=True)
class ShipPose:
    """Heading/position/attitude resolved for one conversion (live or static)."""

    heading_deg: Optional[float] = None
    heading_label: str = ""
    heading_error: str = ""
    roll_deg: Optional[float] = None
    pitch_deg: Optional[float] = None
    attitude_error: str = ""
    origin: Optional[GeoPosition] = None  # ENU origin: IMU position or static mount
    origin_label: str = "MOUNT"
    lever_fsu: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # origin -> mount, ship frame
    position_label: str = ""
    position_error: str = ""
    static_fallback_active: bool = False
    imu_fresh: bool = False
    imu_age_ms: Optional[int] = None
    imu_reason: str = ""  # why the IMU sample is not usable ('' when usable)
    notes: tuple = ()

    def lever_enu(self) -> Tuple[float, float, float]:
        f, s, u = self.lever_fsu
        if f == 0.0 and s == 0.0:
            return 0.0, 0.0, float(u)
        if self.heading_deg is None:
            raise PoseUnavailableError(f"{NO_POSE}: {self.heading_error or 'heading unavailable'} (lever arm)")
        return lever_arm_enu(f, s, u, self.heading_deg)

    def mount_position(self) -> Optional[GeoPosition]:
        if self.origin is None:
            return None
        if self.lever_fsu == (0.0, 0.0, 0.0):
            return self.origin
        try:
            enu = self.lever_enu()
        except PoseUnavailableError:
            return None
        return ecef_to_geodetic(*enu_to_ecef(enu, self.origin))


def _opt_pos(lat: Any, lon: Any, alt: Any) -> Optional[GeoPosition]:
    if lat is None or lon is None or alt is None:
        return None
    try:
        values = (float(lat), float(lon), float(alt))
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return GeoPosition(*values)


def _imu_unusable_reason(sample: Any, age_ms: Optional[int], max_age_ms: int) -> str:
    if sample is None:
        return "IMU NAV_PARA1 not received"
    if age_ms is None or age_ms > int(max_age_ms):
        return f"IMU stale (age {age_ms} ms > {int(max_age_ms)} ms)"
    return ""


def resolve_pose(ref: Any, sample: Any = None, age_ms: Optional[int] = None) -> ShipPose:
    """
    Resolve heading, attitude and ENU origin from ``[td_reference]`` settings and the
    latest IMU sample (``ImuNavSample`` or None) of age ``age_ms``.
    """
    fallback = bool(getattr(ref, "fallback_to_static", False))
    max_age = int(getattr(ref, "imu_max_age_ms", 500))
    stale_reason = _imu_unusable_reason(sample, age_ms, max_age)
    imu_fresh = not stale_reason
    used_fallback = False
    notes = []

    static_mount = _opt_pos(
        getattr(ref, "static_latitude", None), getattr(ref, "static_longitude", None),
        getattr(ref, "static_altitude_m", None),
    )
    reference = _opt_pos(ref.ref_latitude, ref.ref_longitude, ref.ref_altitude_m)

    # Heading.
    heading: Optional[float] = None
    heading_label = heading_error = ""
    if str(getattr(ref, "heading_source", "STATIC")).upper() == "STATIC":
        heading, heading_label = wrap360(float(ref.static_heading_deg)), LABEL_STATIC
    else:
        why = stale_reason or ("" if sample.heading_valid else f"IMU heading invalid ({sample.invalid_reason})")
        if not why:
            heading, heading_label = float(sample.heading_deg), LABEL_IMU
        elif fallback:
            heading, heading_label, used_fallback = wrap360(float(ref.static_heading_deg)), LABEL_FALLBACK, True
            notes.append(f"heading: {why}; static heading used")
        else:
            heading_error = f"{NO_POSE}: {why}"

    # Attitude (only consumed when use_attitude_compensation is on).
    roll = pitch = None
    attitude_error = ""
    if bool(getattr(ref, "use_attitude_compensation", False)):
        why = stale_reason or ("" if sample.attitude_valid else "IMU roll/pitch invalid")
        if not why:
            roll, pitch = float(sample.roll_deg), float(sample.pitch_deg)
        elif fallback:
            roll = pitch = 0.0
            used_fallback = True
            notes.append(f"attitude: {why}; roll/pitch NOT compensated")
        else:
            attitude_error = f"{NO_POSE}: attitude compensation needs IMU roll/pitch ({why})"

    # Position / ENU origin.
    origin: Optional[GeoPosition] = None
    origin_label = "MOUNT"
    lever = (0.0, 0.0, 0.0)
    position_label = position_error = ""

    def _static_origin(label: str) -> None:
        nonlocal origin, origin_label, position_label, position_error
        if static_mount is not None:
            origin, position_label = static_mount, label
        elif reference is not None:
            origin, origin_label, position_label = reference, "REFERENCE", label
            notes.append("mount position not set: reference position used as origin")
        else:
            position_error = "no reference or mount position configured; geographic target cannot be converted"

    if str(getattr(ref, "position_source", "STATIC")).upper() == "STATIC":
        _static_origin(LABEL_STATIC)
    else:
        why = stale_reason
        if not why and not sample.position_valid:
            why = sample.invalid_reason or "IMU position invalid"
        if not why:
            fix = sample.gps_fix_ok
            if fix is False:
                why = "GPS fix not OK"
            elif fix is None and bool(getattr(ref, "require_gps_fix", True)):
                why = "GPS fix state unknown (GPS_PARA status format not verified) and require_gps_fix=true"
        if not why:
            origin = GeoPosition(float(sample.lat_deg), float(sample.lon_deg), float(sample.alt_m))
            origin_label = "MOUNT (IMU + lever arm)"
            position_label = LABEL_IMU
            lever = (
                float(getattr(ref, "mount_offset_forward_m", 0.0)),
                float(getattr(ref, "mount_offset_starboard_m", 0.0)),
                float(getattr(ref, "mount_offset_up_m", 0.0)),
            )
        elif fallback:
            _static_origin(LABEL_FALLBACK)
            if origin is not None:
                used_fallback = True
                notes.append(f"position: {why}; static mount position used")
            else:
                position_error = f"{NO_POSE}: {why}; static fallback has no mount position"
        else:
            position_error = f"{NO_POSE}: {why}"

    imu_reason = stale_reason
    if not imu_reason and sample is not None and sample.invalid_reason:
        imu_reason = sample.invalid_reason
    return ShipPose(
        heading_deg=heading,
        heading_label=heading_label,
        heading_error=heading_error,
        roll_deg=roll,
        pitch_deg=pitch,
        attitude_error=attitude_error,
        origin=origin,
        origin_label=origin_label,
        lever_fsu=lever,
        position_label=position_label,
        position_error=position_error,
        static_fallback_active=used_fallback,
        imu_fresh=imu_fresh,
        imu_age_ms=age_ms,
        imu_reason=imu_reason,
        notes=tuple(notes),
    )


# ------------------------------------------------------------------ conversion
@dataclass(frozen=True)
class ConversionConfig:
    datum: str = "WGS84"
    reference: Optional[GeoPosition] = None  # ship/platform reference position
    mount: Optional[GeoPosition] = None  # static mount position (legacy direct use)
    mount_heading_deg: float = 0.0  # static heading (legacy direct use)
    pan_clockwise_positive: bool = True  # pan_sign > 0
    default_tilt_deg: float = 0.0
    polar_origin: str = "MOUNT"
    pose: Optional[ShipPose] = None  # None => static pose from mount/mount_heading_deg
    mount_yaw_offset_deg: float = 0.0
    use_attitude_compensation: bool = False
    polar_bearing_reference: str = "TRUE_NORTH"
    mount_offset_fsu: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # IMU -> mount lever arm (polar IMU)

    @staticmethod
    def from_app_config(cfg: Any, imu: Any = None) -> "ConversionConfig":
        """Build from the app config and (optionally) the live ``TdImuAdapter``."""
        ref = cfg.td_reference
        sample = imu.latest() if imu is not None else None
        age = imu.age_ms() if imu is not None else None
        return ConversionConfig(
            datum=str(ref.datum or "WGS84").upper(),
            reference=_opt_pos(ref.ref_latitude, ref.ref_longitude, ref.ref_altitude_m),
            mount=_opt_pos(ref.static_latitude, ref.static_longitude, ref.static_altitude_m),
            mount_heading_deg=float(ref.static_heading_deg),
            pan_clockwise_positive=int(ref.pan_sign) >= 0,
            default_tilt_deg=float(cfg.target_designator.default_tilt_deg),
            polar_origin=str(cfg.td_receiver.polar_origin or "MOUNT").upper(),
            pose=resolve_pose(ref, sample, age),
            mount_yaw_offset_deg=float(ref.mount_yaw_offset_deg),
            use_attitude_compensation=bool(ref.use_attitude_compensation),
            polar_bearing_reference=str(ref.polar_bearing_reference or "TRUE_NORTH").upper(),
            mount_offset_fsu=(
                float(ref.mount_offset_forward_m), float(ref.mount_offset_starboard_m), float(ref.mount_offset_up_m)
            ),
        )

    def effective_pose(self) -> ShipPose:
        if self.pose is not None:
            return self.pose
        origin, label, notes, err = self.mount, "MOUNT", (), ""
        if origin is None and self.reference is not None:
            origin, label = self.reference, "REFERENCE"
            notes = ("mount position not set: reference position used as origin",)
        if origin is None:
            err = "no reference or mount position configured; geographic target cannot be converted"
        return ShipPose(
            heading_deg=wrap360(self.mount_heading_deg), heading_label=LABEL_STATIC, origin=origin,
            origin_label=label, position_label=LABEL_STATIC, position_error=err, notes=notes,
        )


def bearing_to_pan(bearing_deg: float, cfg: ConversionConfig) -> float:
    """Legacy helper: pan for a true bearing with the STATIC heading (no attitude)."""
    sign = 1.0 if cfg.pan_clockwise_positive else -1.0
    pan = sign * wrap180(float(bearing_deg) - float(cfg.mount_heading_deg) - float(cfg.mount_yaw_offset_deg))
    return 0.0 if pan == 0.0 else pan  # normalise -0.0


def _pan(rel_bearing_deg: float, cfg: ConversionConfig) -> float:
    sign = 1.0 if cfg.pan_clockwise_positive else -1.0
    pan = sign * wrap180(float(rel_bearing_deg) - float(cfg.mount_yaw_offset_deg))
    return 0.0 if pan == 0.0 else pan


def _require_heading(pose: ShipPose) -> float:
    if pose.heading_deg is None:
        raise PoseUnavailableError(pose.heading_error or f"{NO_POSE}: heading unavailable")
    return float(pose.heading_deg)


def _require_origin(pose: ShipPose) -> GeoPosition:
    if pose.position_error or pose.origin is None:
        msg = pose.position_error or f"{NO_POSE}: position unavailable"
        raise (PoseUnavailableError if msg.startswith(NO_POSE) else ConversionError)(msg)
    return pose.origin


def _solve_true(
    east: float, north: float, up: Optional[float], cfg: ConversionConfig, pose: ShipPose,
    origin_label: str, notes: list, range_override: Optional[float] = None, uses_position: bool = False,
) -> LocalSolution:
    """Mount-relative ENU vector (up None for 2D) -> LocalSolution (heading required)."""
    heading = _require_heading(pose)
    has_up = up is not None
    up_v = float(up) if has_up else 0.0
    slant, bearing, elevation, horizontal = enu_to_rbe(east, north, up_v)
    compensated = False
    if cfg.use_attitude_compensation:
        if pose.attitude_error:
            raise PoseUnavailableError(pose.attitude_error)
        if pose.roll_deg is not None and pose.pitch_deg is not None:
            x, y, z = enu_to_body(east, north, up_v, heading, pose.pitch_deg, pose.roll_deg)
            rel = math.degrees(math.atan2(y, x))
            tilt_body = math.degrees(math.atan2(z, math.hypot(x, y)))
            compensated = True
    if not compensated:
        rel = bearing - heading
        tilt_body = elevation
    if not has_up:
        notes = notes + ["no target height: tilt assumed"]
    return LocalSolution(
        bearing_deg=bearing,
        elevation_deg=elevation if has_up else None,
        range_m=(slant if has_up else None) if range_override is None else range_override,
        horizontal_m=horizontal,
        up_m=up if has_up else None,
        pan_deg=_pan(rel, cfg),
        tilt_deg=tilt_body if has_up else float(cfg.default_tilt_deg),
        tilt_assumed=not has_up,
        origin_label=origin_label,
        notes=tuple(list(pose.notes) + notes),
        heading_deg=heading,
        heading_label=pose.heading_label,
        position_label=pose.position_label if uses_position else "",
        mount_position=pose.mount_position() if uses_position else None,
        static_fallback=pose.static_fallback_active,
        attitude_compensated=compensated,
    )


def convert(record: TargetRecord, cfg: ConversionConfig) -> LocalSolution:
    """Convert one target to the mount frame and to pan/tilt. Raises ConversionError."""
    if cfg.datum != "WGS84":
        raise ConversionError(f"unsupported datum '{cfg.datum}'")
    pose = cfg.effective_pose()
    ctype = record.coordinate_type

    if ctype.is_geographic:
        origin = _require_origin(pose)
        _require_heading(pose)
        altitude = record.altitude_m
        if ctype is CoordinateType.GEO3D_ELEV and record.elevation_meaning == "height_above_reference":
            if cfg.reference is None:
                raise ConversionError("elevation is height_above_reference but no reference position is configured")
            altitude = float(cfg.reference.altitude_m) + float(record.elevation_height_m or 0.0)
        assert record.latitude is not None and record.longitude is not None
        le, ln, lu = pose.lever_enu()
        if altitude is None:
            # 2D: only the horizontal geometry is meaningful; evaluate at origin height.
            ecef = geodetic_to_ecef(record.latitude, record.longitude, origin.altitude_m)
            east, north, _up = ecef_to_enu(ecef, origin)
            return _solve_true(east - le, north - ln, None, cfg, pose, pose.origin_label, [], uses_position=True)
        ecef = geodetic_to_ecef(record.latitude, record.longitude, altitude)
        east, north, up = ecef_to_enu(ecef, origin)
        return _solve_true(east - le, north - ln, up - lu, cfg, pose, pose.origin_label, [], uses_position=True)

    # Polar input.
    assert record.range_m is not None and record.bearing_deg is not None
    rng, brg = float(record.range_m), float(record.bearing_deg)
    has_elev = record.elevation_deg is not None
    elev = float(record.elevation_deg) if has_elev else 0.0
    ship_relative = cfg.polar_bearing_reference == "SHIP_RELATIVE"

    if cfg.polar_origin == "REFERENCE":
        if ship_relative:
            raise ConversionError("polar_origin=REFERENCE supports TRUE_NORTH bearings only")
        if cfg.reference is None or cfg.mount is None:
            raise ConversionError("polar_origin=REFERENCE requires both reference and mount positions")
        ecef = enu_to_ecef(polar_to_enu(rng, brg, elev), cfg.reference)
        east, north, up = ecef_to_enu(ecef, cfg.mount)
        return _solve_true(east, north, up if has_elev else None, cfg, pose, "MOUNT (from REFERENCE polar)",
                           [] if has_elev else ["no elevation angle: tilt assumed"])

    lever = cfg.mount_offset_fsu if cfg.polar_origin == "IMU" else (0.0, 0.0, 0.0)
    if ship_relative:
        horizontal = rng * math.cos(math.radians(elev)) if has_elev else rng
        up = rng * math.sin(math.radians(elev)) if has_elev else None
        if cfg.polar_origin == "IMU":
            fwd = horizontal * math.cos(math.radians(brg)) - lever[0]
            stbd = horizontal * math.sin(math.radians(brg)) - lever[1]
            up = None if up is None else up - lever[2]
            rel = math.degrees(math.atan2(stbd, fwd))
            horizontal = math.hypot(fwd, stbd)
            label = "MOUNT (from IMU polar)"
        else:
            rel, label = brg, "MOUNT"
        elevation = math.degrees(math.atan2(up, horizontal)) if up is not None else None
        notes = ("ship-relative bearing: heading not used",)
        if elevation is None:
            notes += ("no elevation angle: tilt assumed",)
        return LocalSolution(
            bearing_deg=wrap360(rel),
            elevation_deg=elevation,
            range_m=math.hypot(horizontal, up) if up is not None else rng,
            horizontal_m=horizontal if up is not None else None,
            up_m=up,
            pan_deg=_pan(rel, cfg),
            tilt_deg=elevation if elevation is not None else float(cfg.default_tilt_deg),
            tilt_assumed=elevation is None,
            origin_label=label,
            notes=notes,
        )

    # TRUE_NORTH polar: heading required.
    heading = _require_heading(pose)
    if cfg.polar_origin == "MOUNT" and not cfg.use_attitude_compensation:
        # Measured at the mount: use the reported values exactly (no float round trip).
        return LocalSolution(
            bearing_deg=brg,
            elevation_deg=elev if has_elev else None,
            range_m=rng,
            horizontal_m=rng * math.cos(math.radians(elev)) if has_elev else None,
            up_m=rng * math.sin(math.radians(elev)) if has_elev else None,
            pan_deg=_pan(brg - heading, cfg),
            tilt_deg=elev if has_elev else float(cfg.default_tilt_deg),
            tilt_assumed=not has_elev,
            origin_label="MOUNT",
            notes=tuple(pose.notes) + (() if has_elev else ("no elevation angle: tilt assumed",)),
            heading_deg=heading,
            heading_label=pose.heading_label,
            static_fallback=pose.static_fallback_active,
        )
    east, north, up3 = polar_to_enu(rng, brg, elev)
    label = "MOUNT"
    if cfg.polar_origin == "IMU":
        le, ln, lu = lever_arm_enu(lever[0], lever[1], lever[2], heading)
        east, north, up3 = east - le, north - ln, up3 - lu
        label = "MOUNT (from IMU polar)"
    sol = _solve_true(east, north, up3 if has_elev else None, cfg, pose, label, [])
    if not has_elev:
        sol = replace(sol, range_m=rng, notes=tuple(
            "no elevation angle: tilt assumed" if n == "no target height: tilt assumed" else n for n in sol.notes))
    return sol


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
