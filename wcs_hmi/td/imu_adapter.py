"""
@file       imu_adapter.py
@brief      Read-only TD view of the IMU telemetry the application already receives.

@details
No socket is opened here. ``TdImuAdapter.on_telemetry(topic, payload)`` is attached as
a SECOND slot to the existing ``ImuMulticastReceiver.telemetry_received`` signal; the
receiver and the drive-state model are not modified.

Verified IMU facts (wcs_hmi/transport/imu_multicast.py, wcs_hmi/model/drive_state.py,
the IMU page in wcs_hmi/ui/main_window.py, tests/test_imu_telemetry.py):

- Topic ``<root>/NAV_PARA1`` (root ``IMU``) carries ``euler_deg = [roll, pitch, heading]``
  (the IMU page shows index 0/1/2 as Roll/Pitch/Heading) and
  ``wgs84 = {"lat", "lon", "alt"}``; the captured packet also has
  ``ins = "POS:INER|ATT:INER|HDG:INER|..."``.
- ``GPS_PARA`` carries ``status`` and ``dop`` (``pdop``/``hdop``/``gdop``); the
  repository only displays ``status`` as text and documents no encoding.

NOT verifiable from the repository (therefore configurable / reported):
- heading range (0..360 or +-180) and sign: the value is wrapped to [0, 360) after
  ``heading_sign`` and ``heading_offset_deg`` are applied;
- whether heading is true or magnetic (``heading_offset_deg`` absorbs declination);
- the altitude reference of ``wgs84.alt`` (assumed WGS84 ellipsoidal height);
- the meaning of ``GPS_PARA.status``: ``gps_fix_ok`` is therefore always ``None``
  (logged once) and ``require_gps_fix`` decides whether ``None`` blocks use.

Thread safety: the signal is emitted from the IMU worker thread and a plain callable
slot runs in that thread, so the latest sample is guarded by a lock. Receive times
use a monotonic millisecond clock, per topic, independent of
``model.imu.last_rx_time_ms`` (which every IMU topic updates).
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Mapping, Optional

log = logging.getLogger("wcs_hmi.td.imu")

NAV_TOPIC_LEAF = "NAV_PARA1"
GPS_TOPIC_LEAF = "GPS_PARA"
# |lat|,|lon| below this and |alt| below NO_FIX_ALT_M => "IMU position not valid".
NO_FIX_DEG = 1e-3
NO_FIX_ALT_M = 1.0


def _now_ms() -> int:
    return int(time.monotonic() * 1000.0)


def _num(value: Any) -> float:
    try:
        if isinstance(value, bool):
            return float("nan")
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


def wrap360(angle_deg: float) -> float:
    value = float(angle_deg) % 360.0
    return 0.0 if value >= 360.0 else value


@dataclass(frozen=True)
class ImuNavSample:
    heading_deg: float  # ship heading, 0 = North, clockwise positive, wrapped to [0, 360)
    roll_deg: float
    pitch_deg: float
    lat_deg: float
    lon_deg: float
    alt_m: float  # IMU altitude; assumed WGS84 ellipsoidal height (not verifiable in repo)
    rx_time_ms: int  # monotonic ms at receipt of this NAV_PARA1 sample
    gps_fix_ok: Optional[bool]  # None: GPS_PARA status format not verified
    raw_heading_deg: float = float("nan")  # euler_deg[2] before sign/offset
    heading_valid: bool = False
    attitude_valid: bool = False
    position_valid: bool = False
    invalid_reason: str = ""  # operator-readable, '' when everything is valid


class TdImuAdapter:
    """Keeps the latest NAV_PARA1 sample for TD. Never writes anything anywhere."""

    def __init__(
        self,
        *,
        heading_sign: int = 1,
        heading_offset_deg: float = 0.0,
        clock_ms: Callable[[], int] = _now_ms,
    ) -> None:
        self._lock = threading.Lock()
        self._clock_ms = clock_ms
        self._heading_sign = 1
        self._heading_offset = 0.0
        self._latest: Optional[ImuNavSample] = None
        self._raw_nav: Optional[Mapping[str, Any]] = None
        self._gps_fix_ok: Optional[bool] = None
        self._gps_status_logged = False
        self._invalid_logged: Optional[str] = None
        self.configure(heading_sign, heading_offset_deg)

    # ----------------------------------------------------------- settings
    def configure(self, heading_sign: int, heading_offset_deg: float) -> None:
        """Apply heading correction; re-derives the current sample (no new receipt)."""
        sign = -1 if int(heading_sign) < 0 else 1
        offset = float(heading_offset_deg) if math.isfinite(float(heading_offset_deg)) else 0.0
        with self._lock:
            self._heading_sign, self._heading_offset = sign, offset
            if self._raw_nav is not None and self._latest is not None:
                self._latest = self._build(self._raw_nav, self._latest.rx_time_ms)

    def configure_from(self, ref_section: Any) -> None:
        self.configure(int(getattr(ref_section, "heading_sign", 1)), float(getattr(ref_section, "heading_offset_deg", 0.0)))

    # ------------------------------------------------------------- input
    def on_telemetry(self, topic: str, payload: Any) -> None:
        """Slot for ImuMulticastReceiver.telemetry_received(topic, payload)."""
        try:
            leaf = str(topic).strip().split("/")[-1].upper()
            if not isinstance(payload, Mapping):
                return
            if leaf == GPS_TOPIC_LEAF:
                self._on_gps(payload)
            elif leaf == NAV_TOPIC_LEAF:
                rx_ms = int(self._clock_ms())
                with self._lock:
                    self._raw_nav = dict(payload)
                    self._latest = self._build(self._raw_nav, rx_ms)
                    sample = self._latest
                if sample.invalid_reason and sample.invalid_reason != self._invalid_logged:
                    log.warning("TD IMU NAV_PARA1 not fully usable: %s", sample.invalid_reason)
                self._invalid_logged = sample.invalid_reason
        except Exception:  # noqa: BLE001 - never break the IMU signal chain
            log.exception("TD IMU adapter failed to process topic %s", topic)

    def _on_gps(self, payload: Mapping[str, Any]) -> None:
        # The GPS_PARA 'status' encoding is not documented in this repository: do not
        # guess a fix state. Log the observed format once; gps_fix_ok stays None.
        if not self._gps_status_logged:
            self._gps_status_logged = True
            log.info(
                "TD IMU GPS_PARA status format not verified (status=%r dop=%r); gps_fix_ok=None, "
                "td_reference.require_gps_fix decides whether the IMU position may be used",
                payload.get("status"), payload.get("dop"),
            )

    def _build(self, nav: Mapping[str, Any], rx_ms: int) -> ImuNavSample:
        reasons = []
        euler = nav.get("euler_deg")
        if isinstance(euler, (list, tuple)) and len(euler) >= 3:
            roll, pitch, raw_heading = _num(euler[0]), _num(euler[1]), _num(euler[2])
        else:
            roll = pitch = raw_heading = float("nan")
            reasons.append("euler_deg missing")
        heading_valid = math.isfinite(raw_heading)
        heading = wrap360(self._heading_sign * raw_heading + self._heading_offset) if heading_valid else float("nan")
        if not heading_valid and "euler_deg missing" not in reasons:
            reasons.append("heading not finite")
        attitude_valid = math.isfinite(roll) and math.isfinite(pitch) and abs(roll) <= 90.0 and abs(pitch) <= 90.0
        if not attitude_valid and "euler_deg missing" not in reasons:
            reasons.append("roll/pitch invalid")

        wgs = nav.get("wgs84")
        if isinstance(wgs, Mapping):
            lat, lon, alt = _num(wgs.get("lat")), _num(wgs.get("lon")), _num(wgs.get("alt"))
        else:
            lat = lon = alt = float("nan")
        position_valid = True
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
            position_valid = False
            reasons.append("IMU position missing or not finite")
        elif not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            position_valid = False
            reasons.append(f"IMU position out of range (lat {lat:.6f}, lon {lon:.6f})")
        elif abs(lat) < NO_FIX_DEG and abs(lon) < NO_FIX_DEG and abs(alt) < NO_FIX_ALT_M:
            position_valid = False
            reasons.append("IMU position not valid (0, 0, ~0: no GPS fix?)")
        return ImuNavSample(
            heading_deg=heading,
            roll_deg=roll,
            pitch_deg=pitch,
            lat_deg=lat,
            lon_deg=lon,
            alt_m=alt,
            rx_time_ms=int(rx_ms),
            gps_fix_ok=self._gps_fix_ok,
            raw_heading_deg=raw_heading,
            heading_valid=heading_valid,
            attitude_valid=attitude_valid,
            position_valid=position_valid,
            invalid_reason="; ".join(reasons),
        )

    # ------------------------------------------------------------ output
    def latest(self) -> Optional[ImuNavSample]:
        with self._lock:
            return self._latest

    def age_ms(self) -> Optional[int]:
        sample = self.latest()
        if sample is None:
            return None
        return max(0, int(self._clock_ms()) - int(sample.rx_time_ms))

    def is_fresh(self, max_age_ms: int) -> bool:
        age = self.age_ms()
        return age is not None and age <= int(max_age_ms)


def describe_live(ref: Any, adapter: Optional["TdImuAdapter"]) -> dict:
    """Texts for the read-only LIVE labels in Settings -> Target Designator (GUI only)."""
    from wcs_hmi.td.coordinate import resolve_pose  # local import: coordinate is pure maths

    sample = adapter.latest() if adapter is not None else None
    age = adapter.age_ms() if adapter is not None else None
    pose = resolve_pose(ref, sample, age)
    texts = {}
    if sample is None:
        texts["imu_link"] = "NO DATA (NAV_PARA1 not received)"
    else:
        state = "LIVE" if pose.imu_fresh else "STALE"
        texts["imu_link"] = f"{state}  age {age} ms (max {int(ref.imu_max_age_ms)} ms)"
    if sample is not None and sample.heading_valid:
        texts["heading"] = (f"{sample.heading_deg:.2f} deg (raw {sample.raw_heading_deg:.2f}, "
                            f"roll {sample.roll_deg:+.2f}, pitch {sample.pitch_deg:+.2f})")
    else:
        texts["heading"] = "-"
    if pose.heading_label and pose.heading_label != "IMU":
        texts["heading"] = f"{pose.heading_deg:.2f} deg [{pose.heading_label}]   IMU: {texts['heading']}"
    if sample is not None and math.isfinite(sample.lat_deg) and math.isfinite(sample.lon_deg):
        valid = "" if sample.position_valid else "  [NOT VALID]"
        texts["imu_position"] = f"{sample.lat_deg:.7f} / {sample.lon_deg:.7f} / {sample.alt_m:.2f} m{valid}"
    else:
        texts["imu_position"] = "-"
    mount = pose.mount_position()
    texts["mount_position"] = (
        f"{mount.latitude:.7f} / {mount.longitude:.7f} / {mount.altitude_m:.2f} m [{pose.position_label}]"
        if mount is not None else "-"
    )
    fix = None if sample is None else sample.gps_fix_ok
    texts["gps_fix"] = {True: "OK", False: "NO FIX"}.get(fix, "UNKNOWN (GPS_PARA status format not verified)")
    errors = [e for e in (pose.heading_error, pose.position_error, pose.attitude_error) if e]
    status = f"heading {pose.heading_label or 'UNAVAILABLE'}, position {pose.position_label or 'UNAVAILABLE'}"
    if pose.static_fallback_active:
        status += "  STATIC FALLBACK ACTIVE"
    if errors:
        status += "\n" + "\n".join(dict.fromkeys(errors))
    if sample is not None and sample.invalid_reason:
        status += f"\nIMU: {sample.invalid_reason}"
    texts["pose"] = status
    return texts
