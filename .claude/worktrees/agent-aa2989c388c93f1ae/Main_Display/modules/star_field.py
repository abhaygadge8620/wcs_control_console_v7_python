# moon.py
# Follow the Moon accurately using astropy (topocentric AltAz).
# Call:
#   moon.overlay_moon(frame, gps_data, pan_deg, tilt_deg, FOV_H, FOV_V)
#   err = moon.get_moon_error(gps_data, pan_deg, tilt_deg)   -> {err_pan_deg, err_tilt_deg, az_deg, alt_deg}
#   tgt = moon.get_moon_targets(gps_data)                    -> {pan_target_deg, tilt_target_deg, az_deg, alt_deg}
#
# Servo convention (matches your rig):
# - pan_deg == 180 and tilt_deg == 180 when pointing straight ahead
# - pan increases to the RIGHT (clockwise), tilt increases DOWN
#
# pip install astropy numpy opencv-python

from __future__ import annotations
from dataclasses import dataclass
from typing import Dict, Any, Tuple, Optional
import time
import cv2
import numpy as np

import astropy.units as u
from astropy.time import Time
from astropy.coordinates import AltAz, EarthLocation
try:
    # Newer Astropy
    from astropy.coordinates import get_moon
except Exception:
    # Older Astropy: fall back to get_body('moon', ...)
    from astropy.coordinates import get_body as _get_body
    def get_moon(obstime, location=None):
        return _get_body('moon', obstime, location)

# Optional: avoid downloads & keep things deterministic
from astropy.coordinates import solar_system_ephemeris
from astropy.utils import iers
iers.conf.auto_download = False
solar_system_ephemeris.set('builtin')

# ------------------ Config ------------------

@dataclass
class Config:
    update_period_s: float = 1.0
    pan_zero_deg:   float = 180.0
    tilt_zero_deg:  float = 180.0
    yaw_bias_deg:   float = 0.0
    pitch_bias_deg: float = 0.0
    default_alt_m:  float = 0.0
    use_refraction: bool  = False
    pressure_hPa:   float = 1013.0
    temperature_C:  float = 15.0
    dot_radius_px:  int   = 5
    font_scale:     float = 0.6
    font_thickness: int   = 1

    # NEW:
    pan_dir:   int   = +1   # +1 if servo pan increases to the RIGHT, -1 if to the LEFT
    tilt_dir:  int   = +1   # +1 if servo tilt increases DOWN, -1 if UP
    camera_roll_deg: float = 0.0  # + rotates overlay clockwise
    image_flip_x: bool = False    # set True if your frame is horizontally mirrored
    image_flip_y: bool = False    # set True if vertically flipped

    

_cfg = Config()

def set_config(**kwargs):
    for k, v in kwargs.items():
        if hasattr(_cfg, k):
            setattr(_cfg, k, v)

# ------------------ Internal state ------------------

_last_compute_t: float = 0.0
_last_obstime: Optional[Time] = None
_last_loc_key: Optional[Tuple[float, float, float]] = None
_last_alt_deg: Optional[float] = None
_last_az_deg:  Optional[float]  = None

_last_heading_deg: float = 0.0  # cache last valid COG as heading stand-in

# ------------------ Helpers ------------------

def _wrap180(x_deg: float) -> float:
    return ((x_deg + 180.0) % 360.0) - 180.0

def _now_time() -> Time:
    return Time.now()

def _location(lat: float, lon: float, alt_m: float) -> EarthLocation:
    return EarthLocation.from_geodetic(lon*u.deg, lat*u.deg, height=alt_m*u.m)

def _boresight_az_alt(pan_deg, tilt_deg, heading_deg):
    pan_off =  _cfg.pan_dir  * (pan_deg  - _cfg.pan_zero_deg)   # +right
    alt_off = -_cfg.tilt_dir * (tilt_deg - _cfg.tilt_zero_deg)  # +up
    az  = (heading_deg + _cfg.yaw_bias_deg + pan_off) % 360.0
    alt = _cfg.pitch_bias_deg + alt_off
    return az, alt

def _project_intrinsics(v_w, e1, e2, e3, fx, fy, cx, cy, k=None):
    vx, vy, vz = float(np.dot(v_w,e1)), float(np.dot(v_w,e2)), float(np.dot(v_w,e3))
    if vz <= 1e-6: return None, None, False, 0.0, 0.0
    xn, yn = vx / vz, vy / vz                    # normalized pinhole
    if k is not None:                            # k=(k1,k2,p1,p2,k3)
        k1,k2,p1,p2,k3 = k
        r2 = xn*xn + yn*yn; r4 = r2*r2; r6 = r4*r2
        radial = 1 + k1*r2 + k2*r4 + k3*r6
        xnd = xn*radial + 2*p1*xn*yn + p2*(r2 + 2*xn*xn)
        ynd = yn*radial + p1*(r2 + 2*yn*yn) + 2*p2*xn*yn
    else:
        xnd, ynd = xn, yn
    xpix = int(round(cx + fx * xnd))
    ypix = int(round(cy - fy * ynd))             # image y down
    theta_x = np.rad2deg(np.arctan2(vx, vz))
    theta_y = np.rad2deg(np.arctan2(vy, vz))
    return xpix, ypix, True, theta_x, theta_y


def _refresh_if_needed(lat: float, lon: float, alt_m: float):
    """
    Cache Moon topocentric Alt/Az at this site, updating at most once/second.
    """
    global _last_compute_t, _last_obstime, _last_loc_key, _last_alt_deg, _last_az_deg
    tnow = time.time()
    loc_key = (round(lat, 5), round(lon, 5), round(alt_m, 0))

    if (
        _last_obstime is not None
        and _last_loc_key == loc_key
        and (tnow - _last_compute_t) < _cfg.update_period_s
        and _last_alt_deg is not None
        and _last_az_deg  is not None
    ):
        return  # still fresh

    obstime = _now_time()
    loc = _location(lat, lon, alt_m)

    if _cfg.use_refraction:
        altaz_frame = AltAz(
            obstime=obstime, location=loc,
            pressure=_cfg.pressure_hPa * u.hPa,
            temperature=_cfg.temperature_C * u.deg_C,
            relative_humidity=0.5, obswl=550*u.nm
        )
    else:
        # pressure=0 => no refraction (clean geometry, avoids horizon quirks)
        altaz_frame = AltAz(obstime=obstime, location=loc, pressure=0*u.hPa)

    moon_altaz = get_moon(obstime, location=loc).transform_to(altaz_frame)
    _last_alt_deg = float(moon_altaz.alt.to_value(u.deg))
    _last_az_deg  = float(moon_altaz.az.to_value(u.deg))

    _last_obstime = obstime
    _last_loc_key = loc_key
    _last_compute_t = tnow

def _heading_from_gps(gps_data: Dict[str, Any]) -> float:
    # Use COG as proxy for heading; reuse the last good value if missing
    global _last_heading_deg
    cog = gps_data.get("course_deg")
    if isinstance(cog, (int, float)):
        _last_heading_deg = float(cog) % 360.0
    return _last_heading_deg

# ------------------ Public API ------------------


def get_moon_targets(gps_data: Dict[str, Any]) -> Dict[str, float]:
    """
    Returns the absolute servo targets (deg) that would center the Moon immediately,
    independent of current pan/tilt.
    """
    lat = gps_data.get("lat")
    lon = gps_data.get("lon")
    if lat is None or lon is None:
        return {}

    alt_m = gps_data.get("alt_m", _cfg.default_alt_m)
    _refresh_if_needed(float(lat), float(lon), float(alt_m))
    if _last_alt_deg is None or _last_az_deg is None:
        return {}

    heading = _heading_from_gps(gps_data)

    # Derive exact servo setpoints to make boresight == Moon Alt/Az
    pan_target  = _cfg.pan_zero_deg  + _wrap180(_last_az_deg - heading - _cfg.yaw_bias_deg)
    tilt_target = _cfg.tilt_zero_deg + (_cfg.pitch_bias_deg - _last_alt_deg)

    # Normalize pan_target into [0, 360) if you like; many rigs only care about modulo
    pan_target = pan_target % 360.0
    # tilt_target often limited mechanically (e.g., 0..360 or 0..180). Do not clamp here;
    # let your safety layer apply rig-specific limits.

    return {
        "pan_target_deg":  float(pan_target),
        "tilt_target_deg": float(tilt_target),
        "az_deg":          float(_last_az_deg),
        "alt_deg":         float(_last_alt_deg),
    }

# --- add these helpers ---
import numpy as np

def _azalt_to_enu(az_deg: float, alt_deg: float) -> np.ndarray:
    """
    Convert azimuth (0=N, 90=E, clockwise) and altitude (deg) to ENU unit vector.
    """
    az  = np.deg2rad(az_deg)
    alt = np.deg2rad(alt_deg)
    c = np.cos(alt); s = np.sin(alt)
    # ENU = [E, N, U]
    return np.array([c*np.sin(az), c*np.cos(az), s], dtype=float)

def _camera_basis_from_boresight(az_cam: float, alt_cam: float, roll_deg: float):
    """
    Build camera basis vectors in ENU:
      e3 = forward (boresight)
      e2 = up (image up, before roll)
      e1 = right
    Then apply roll about e3 (roll_deg +CW when looking forward).
    """
    e3 = _azalt_to_enu(az_cam, alt_cam)                # forward
    up = np.array([0.0, 0.0, 1.0], dtype=float)        # world up
    # project world-up onto the tangent plane at e3 to get nominal camera-up
    e2 = up - np.dot(up, e3) * e3
    n = np.linalg.norm(e2)
    if n < 1e-9:
        # looking straight up/down: choose East as fallback up
        e2 = np.array([1.0, 0.0, 0.0], dtype=float) - np.dot([1.0,0.0,0.0], e3)*e3
        n = np.linalg.norm(e2)
    e2 /= n
    # right is + (up × forward)
    e1 = np.cross(e2, e3); e1 /= np.linalg.norm(e1)

    # apply roll about forward axis (CW positive as seen by camera)
    psi = np.deg2rad(roll_deg)
    c, s = np.cos(psi), np.sin(psi)
    # standard right-handed rotation about e3 (CCW positive),
    # to make CW positive we swap sign on s
    s = -s
    e1r =  c*e1 + s*e2
    e2r = -s*e1 + c*e2
    return e1r, e2r, e3

def _project_dir_to_px(v_w: np.ndarray, e1: np.ndarray, e2: np.ndarray, e3: np.ndarray,
                       w: int, h: int, FOV_H: float, FOV_V: float):
    """
    Perspective (pinhole) projection. Returns (x, y, inside, theta_x_deg, theta_y_deg)
    where theta_* are small-angle offsets on the tangent plane (right+, up+).
    """
    # camera coordinates
    vx = float(np.dot(v_w, e1))
    vy = float(np.dot(v_w, e2))
    vz = float(np.dot(v_w, e3))

    if vz <= 1e-6:   # behind camera
        return None, None, False, 0.0, 0.0

    # focal lengths from FOV
    fx = (w * 0.5) / np.tan(np.deg2rad(FOV_H) * 0.5)
    fy = (h * 0.5) / np.tan(np.deg2rad(FOV_V) * 0.5)

    # angles on the tangent plane (useful for control errors)
    theta_x = np.arctan2(vx, vz)     # right + (rad)
    theta_y = np.arctan2(vy, vz)     # up + (rad)

    # in-FOV gate (strictly by FOV)
    if abs(theta_x) > np.deg2rad(FOV_H*0.5) or abs(theta_y) > np.deg2rad(FOV_V*0.5):
        return None, None, False, np.rad2deg(theta_x), np.rad2deg(theta_y)

    cx, cy = w//2, h//2
    x = int(round(cx + fx * (vx / vz)))
    y = int(round(cy - fy * (vy / vz)))   # image y downwards

    return x, y, True, np.rad2deg(theta_x), np.rad2deg(theta_y)

def overlay_moon(frame, gps_data, pan_deg, tilt_deg, FOV_H, FOV_V,
                 *, heading_true_deg=None, pitch_true_deg=None, roll_deg=None,
                 intrinsics=None, distort=None, debug=True):

    """
    Robust overlay: pinhole projection with optional forward distortion.
    Pass intrinsics/distort only if your on-screen frame is RAW/distorted.
    If you already undistorted the frame upstream, pass intrinsics=None, distort=None
    (and make sure FOV_H/V match the undistorted image).
    """
    if frame is None or frame.size == 0:
        return frame
    lat = gps_data.get("lat"); lon = gps_data.get("lon")
    if lat is None or lon is None:
        return frame

    h, w = frame.shape[:2]
    alt_m = float(gps_data.get("alt_m", _cfg.default_alt_m))
    _refresh_if_needed(float(lat), float(lon), alt_m)
    if _last_alt_deg is None or _last_az_deg is None:
        return frame




    # Heading & boresight
    if heading_true_deg is not None and pitch_true_deg is not None:
        cam_az  = (heading_true_deg + _cfg.yaw_bias_deg) % 360.0
        cam_alt = _cfg.pitch_bias_deg + float(pitch_true_deg)
    else:
        heading = heading_true_deg if heading_true_deg is not None else _heading_from_gps(gps_data)
        cam_az, cam_alt = _boresight_az_alt(pan_deg, tilt_deg, heading)


    # World direction to Moon
    e1, e2, e3 = _camera_basis_from_boresight(cam_az, cam_alt,
                                              roll_deg if roll_deg is not None else _cfg.camera_roll_deg)
    v_moon = _azalt_to_enu(_last_az_deg, _last_alt_deg)

    # Project
    bad = None
    if intrinsics:
        fx, fy, cx, cy = intrinsics
        if not np.isfinite([fx, fy, cx, cy]).all() or fx <= 0 or fy <= 0:
            bad = "bad_intrinsics"
        else:
            x, y, inside, thx, thy = _project_intrinsics(v_moon, e1, e2, e3, fx, fy, cx, cy, k=distort)
    else:
        # FOV path (no distortion). Works only if the displayed frame is pinhole-like and FOVs are right.
        x, y, inside, thx, thy = _project_dir_to_px(v_moon, e1, e2, e3, w, h, FOV_H, FOV_V)

    if not bad:
        if x is None or y is None or not np.isfinite([x, y]).all():
            bad = "nan_xy"
        elif not inside or x < -2*w or x > 3*w or y < -2*h or y > 3*h:
            bad = "outside_fov"
        elif float(np.dot(v_moon, e3)) <= 1e-6:
            bad = "behind_cam"

    # Draw dot or a debug hint
    if not bad:
        cv2.circle(frame, (int(x), int(y)), _cfg.dot_radius_px + 2, (200, 200, 200), 2)
        cv2.circle(frame, (int(x), int(y)), _cfg.dot_radius_px, (255, 255, 255), -1)
        label = f"Moon  Az:{_last_az_deg:6.2f}°  Alt:{_last_alt_deg:5.2f}°"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, _cfg.font_scale, _cfg.font_thickness)
        lx = max(8, min(w - tw - 8, int(x) + 8))
        ly = max(th + 8, min(h - 8, int(y) - 8))
        cv2.putText(frame, label, (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, _cfg.font_scale, (255,255,255), _cfg.font_thickness, cv2.LINE_AA)
    elif debug:
        # Minimal HUD at top-left so you see exactly why it failed
        msg = f"[Moon NO DRAW] reason={bad} vz={np.dot(v_moon,e3):.3f} az={_last_az_deg:.2f} alt={_last_alt_deg:.2f}"
        cv2.putText(frame, msg, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,0), 1, cv2.LINE_AA)
        cam = f"cam_az={cam_az:.2f} cam_alt={cam_alt:.2f} yaw={heading:.2f}"
        cv2.putText(frame, cam, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,0), 1, cv2.LINE_AA)
        if intrinsics:
            fx, fy, cx, cy = intrinsics
            intr = f"fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} dist={'yes' if distort else 'no'}"
            cv2.putText(frame, intr, (8, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,0), 1, cv2.LINE_AA)

    return frame


def get_moon_error(gps_data, pan_deg, tilt_deg, heading_true_deg=None, roll_deg=None,
                   intrinsics=None, distort=None):
    lat = gps_data.get("lat"); lon = gps_data.get("lon")
    if lat is None or lon is None:
        return {}
    alt_m = gps_data.get("alt_m", _cfg.default_alt_m)
    _refresh_if_needed(float(lat), float(lon), float(alt_m))
    if _last_alt_deg is None or _last_az_deg is None:
        return {}

    heading = heading_true_deg if heading_true_deg is not None else _heading_from_gps(gps_data)
    cam_az, cam_alt = _boresight_az_alt(pan_deg, tilt_deg, heading)
    e1,e2,e3 = _camera_basis_from_boresight(cam_az, cam_alt,
                                            _cfg.camera_roll_deg if roll_deg is None else roll_deg)
    v_moon = _azalt_to_enu(_last_az_deg, _last_alt_deg)
    if intrinsics:
        _,_,_, tx, ty = _project_intrinsics(v_moon, e1,e2,e3, *intrinsics, k=distort)
    else:
        _,_,_, tx, ty = _project_dir_to_px(v_moon, e1,e2,e3, 100,100, 60,60)
    return {"err_pan_deg": tx, "err_tilt_deg": -ty, "az_deg": _last_az_deg, "alt_deg": _last_alt_deg}