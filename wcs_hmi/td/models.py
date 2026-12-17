"""
@file       models.py
@brief      Data types shared by the Target Designator (TD) package.
@details    Pure-Python, Qt-free records so parsing, conversion and selection can be
            unit tested without a GUI or network.

            Quantity vocabulary used throughout the TD package (never mixed):
            - ``altitude_m``      geographic altitude, WGS84 ellipsoidal height (m)
            - ``up_m``            local height of the target above the mount origin,
                                  i.e. the "Up" component of the local ENU frame (m)
            - ``elevation_deg``   elevation ANGLE above the local horizontal (deg)
            - ``bearing_deg``     true bearing, 0 = true North, clockwise positive (deg)
            - ``range_m``         slant (3D) range from the origin (m)
            - ``horizontal_m``    horizontal (2D, ground-plane) distance (m)
"""

from __future__ import annotations

import enum
import logging
import time
from dataclasses import dataclass, field
from typing import Any, Dict, Optional


class TdMode(str, enum.Enum):
    AUTONOMOUS = "AUTONOMOUS"
    CENTRALISED = "CENTRALISED"


class TdState(str, enum.Enum):
    DISABLED = "DISABLED"
    MONITORING = "MONITORING"
    REVIEW_PENDING = "REVIEW_PENDING"
    ACCEPTED_MOVING = "ACCEPTED_MOVING"
    REJECTED = "REJECTED"
    ERROR = "ERROR"


# Legal state transitions (see manager.TdManager for the triggers).
TD_TRANSITIONS: Dict[TdState, frozenset] = {
    TdState.DISABLED: frozenset({TdState.MONITORING, TdState.ERROR}),
    TdState.MONITORING: frozenset({TdState.REVIEW_PENDING, TdState.DISABLED, TdState.ERROR}),
    TdState.REVIEW_PENDING: frozenset(
        {TdState.ACCEPTED_MOVING, TdState.REJECTED, TdState.MONITORING, TdState.DISABLED, TdState.ERROR}
    ),
    TdState.ACCEPTED_MOVING: frozenset({TdState.MONITORING, TdState.DISABLED, TdState.ERROR}),
    TdState.REJECTED: frozenset({TdState.MONITORING, TdState.DISABLED, TdState.ERROR}),
    TdState.ERROR: frozenset({TdState.MONITORING, TdState.DISABLED}),
}


class CoordinateType(str, enum.Enum):
    GEO3D = "GEO3D"            # latitude, longitude, altitude
    GEO3D_ELEV = "GEO3D_ELEV"  # latitude, longitude, elevation (height, meaning set by config)
    GEO2D = "GEO2D"            # latitude, longitude
    POLAR3D = "POLAR3D"        # range, bearing, elevation angle
    POLAR2D = "POLAR2D"        # range, bearing

    @property
    def is_geographic(self) -> bool:
        return self in (CoordinateType.GEO3D, CoordinateType.GEO3D_ELEV, CoordinateType.GEO2D)


@dataclass(frozen=True)
class TargetRecord:
    """Normalised, validated target report. Missing quantities stay ``None``."""

    target_id: str
    source_id: str
    timestamp: float  # source time, UNIX epoch seconds (UTC)
    receive_timestamp: float  # local receive time, UNIX epoch seconds
    coordinate_type: CoordinateType
    latitude: Optional[float] = None
    longitude: Optional[float] = None
    altitude_m: Optional[float] = None
    range_m: Optional[float] = None
    bearing_deg: Optional[float] = None
    elevation_deg: Optional[float] = None
    quality: Optional[float] = None
    valid: bool = True
    stale: bool = False
    raw_message: Dict[str, Any] = field(default_factory=dict, compare=False, repr=False)
    # GEO3D_ELEV only: the raw "elevation" height and how it was interpreted.
    elevation_height_m: Optional[float] = None
    elevation_meaning: Optional[str] = None

    def age_s(self, now: float) -> float:
        return float(now) - float(self.timestamp)


@dataclass(frozen=True)
class GeoPosition:
    latitude: float
    longitude: float
    altitude_m: float


@dataclass(frozen=True)
class LocalSolution:
    """Target expressed in the mount's local frame and as drive angles."""

    bearing_deg: float
    elevation_deg: Optional[float]  # None when unknown (2D input)
    range_m: Optional[float]  # slant range, None when unknown (2D input)
    horizontal_m: Optional[float]
    up_m: Optional[float]
    pan_deg: float
    tilt_deg: float
    tilt_assumed: bool
    origin_label: str
    notes: tuple = ()
    # Ship pose actually used (moving ship). Defaults keep older constructors valid.
    heading_deg: Optional[float] = None  # ship heading used, None when not needed
    heading_label: str = ""  # IMU | STATIC | STATIC FALLBACK | '' (not used)
    position_label: str = ""  # IMU | STATIC | STATIC FALLBACK | '' (not used)
    mount_position: Optional["GeoPosition"] = None  # mount position used (geodetic)
    static_fallback: bool = False
    attitude_compensated: bool = False


@dataclass(frozen=True)
class Candidate:
    record: TargetRecord
    solution: Optional[LocalSolution]
    usable: bool
    reason: str = ""  # why not usable (conversion failed / out of drive limits)
    in_limits: bool = False
    distance_value: Optional[float] = None
    distance_label: str = ""


@dataclass(frozen=True)
class DriveFeedback:
    """Read-only snapshot of actual drive pointing (UI/engineering degrees)."""

    pan_deg: Optional[float]
    tilt_deg: Optional[float]
    valid: bool = True


@dataclass(frozen=True)
class MoveRequest:
    """The one and only TD output to the drive: absolute pan+tilt position move."""

    session_id: int
    review_id: int
    target_id: str
    pan_deg: float
    tilt_deg: float
    pan_velocity: float
    pan_accel: float
    pan_decel: float
    tilt_velocity: float
    tilt_accel: float
    tilt_decel: float


@dataclass(frozen=True)
class ReviewInfo:
    """Everything the operator popup shows. Carries session/review ids for de-staling."""

    session_id: int
    review_id: int
    candidate: Candidate
    created_at: float
    accept_allowed: bool
    accept_block_reason: str = ""


@dataclass(frozen=True)
class TdStatus:
    feature_enabled: bool
    td_on: bool
    mode: str
    state: str
    receiver_connected: bool
    receiver_description: str
    active_review: bool
    drive_busy: bool
    panel_monitor_active: bool
    panel_conflict: str
    config_errors: tuple
    cached_targets: int
    last_message: str = ""
    imu_fresh: bool = False
    heading_source: str = ""
    position_source: str = ""
    static_fallback_active: bool = False
    pose_description: str = ""  # operator text: why heading/position is (not) usable


class RateLimitedLogger:
    """Emit at most one log line per key per interval; counts suppressed lines."""

    def __init__(self, logger: logging.Logger, interval_s: float = 5.0, clock=time.monotonic) -> None:
        self._logger = logger
        self._interval_s = float(interval_s)
        self._clock = clock
        self._last: Dict[str, float] = {}
        self._suppressed: Dict[str, int] = {}

    def log(self, level: int, key: str, msg: str, *args: Any) -> bool:
        now = self._clock()
        last = self._last.get(key)
        if last is not None and (now - last) < self._interval_s:
            self._suppressed[key] = self._suppressed.get(key, 0) + 1
            return False
        suppressed = self._suppressed.pop(key, 0)
        self._last[key] = now
        if len(self._last) > 512:
            # Bounded: forget the oldest keys.
            for old in sorted(self._last, key=self._last.get)[:256]:
                self._last.pop(old, None)
        if suppressed:
            msg = msg + " (+%d similar suppressed)"
            args = tuple(args) + (suppressed,)
        self._logger.log(level, msg, *args)
        return True
