from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple
import time

import cv2
import numpy as np

import astropy.units as u
from astropy.time import Time
from astropy.coordinates import AltAz, EarthLocation, SkyCoord
try:
    from astropy.coordinates import get_body, get_moon
except Exception:
    from astropy.coordinates import get_body

    def get_moon(obstime, location=None):
        return get_body("moon", obstime, location)

from astropy.coordinates import solar_system_ephemeris
from astropy.utils import iers

iers.conf.auto_download = False
solar_system_ephemeris.set("builtin")


@dataclass
class Config:
    update_period_s: float = 1.0
    pan_zero_deg: float = 0.0
    tilt_zero_deg: float = 0.0
    yaw_bias_deg: float = 0.0
    pitch_bias_deg: float = 0.0
    default_alt_m: float = 0.0
    use_refraction: bool = False
    pressure_hPa: float = 1013.0
    temperature_C: float = 15.0
    font_scale: float = 0.45
    font_thickness: int = 1
    pan_dir: int = +1
    tilt_dir: int = +1
    camera_roll_deg: float = 0.0
    image_flip_x: bool = False
    image_flip_y: bool = False
    star_max_mag: float = 3.2
    line_max_mag: float = 3.2
    draw_labels: bool = True


_cfg = Config()


def set_config(**kwargs):
    for k, v in kwargs.items():
        if hasattr(_cfg, k):
            setattr(_cfg, k, v)


def set_astropy_config(*, iers_auto_max_age_days: Optional[float] = None) -> None:
    iers.conf.auto_max_age = None if iers_auto_max_age_days is None else float(iers_auto_max_age_days)


PLANET_SPECS = (
    ("moon", "Moon", (255, 255, 255), 5),
    ("mercury", "Mercury", (155, 185, 255), 3),
    ("venus", "Venus", (140, 220, 255), 4),
    ("mars", "Mars", (90, 120, 255), 4),
    ("jupiter", "Jupiter", (175, 210, 255), 4),
    ("saturn", "Saturn", (120, 210, 240), 4),
    ("uranus", "Uranus", (220, 255, 180), 3),
    ("neptune", "Neptune", (255, 180, 120), 3),
)

STAR_CATALOG = {
    "Betelgeuse": ("05h55m10.3053s", "+07d24m25.4s", 0.42),
    "Rigel": ("05h14m32.2721s", "-08d12m05.9s", 0.13),
    "Bellatrix": ("05h25m07.8633s", "+06d20m59.0s", 1.64),
    "Saiph": ("05h47m45.3889s", "-09d40m10.6s", 2.07),
    "Alnitak": ("05h40m45.5275s", "-01d56m33.3s", 1.74),
    "Alnilam": ("05h36m12.8130s", "-01d12m06.9s", 1.69),
    "Mintaka": ("05h32m00.4000s", "-00d17m56.7s", 2.25),
    "Sirius": ("06h45m08.9170s", "-16d42m58.0s", -1.46),
    "Procyon": ("07h39m18.1195s", "+05d13m29.9s", 0.38),
    "Aldebaran": ("04h35m55.2390s", "+16d30m33.5s", 0.85),
    "Elnath": ("05h26m17.5130s", "+28d36m27.3s", 1.65),
    "Capella": ("05h16m41.3587s", "+45d59m52.8s", 0.08),
    "Pollux": ("07h45m18.9499s", "+28d01m34.3s", 1.14),
    "Castor": ("07h34m36.0000s", "+31d53m18.0s", 1.58),
    "Regulus": ("10h08m22.3110s", "+11d58m01.9s", 1.35),
    "Spica": ("13h25m11.5790s", "-11d09m40.8s", 0.98),
    "Gienah": ("12h15m48.4310s", "-17d32m30.9s", 2.59),
    "Kraz": ("12h34m23.2320s", "-23d23m48.3s", 2.65),
    "Algorab": ("12h29m51.8550s", "-16d30m55.2s", 2.94),
    "Minkar": ("12h10m07.5300s", "-22d37m11.0s", 3.02),
    "Arcturus": ("14h15m39.6720s", "+19d10m56.7s", -0.05),
    "Antares": ("16h29m24.4590s", "-26d25m55.2s", 1.06),
    "Shaula": ("17h33m36.5200s", "-37d06m13.8s", 1.62),
    "Sargas": ("17h37m19.1300s", "-42d59m52.2s", 1.86),
    "Vega": ("18h36m56.3360s", "+38d47m01.3s", 0.03),
    "Altair": ("19h50m47.0050s", "+08d52m05.9s", 0.77),
    "Deneb": ("20h41m25.9150s", "+45d16m49.2s", 1.25),
    "Schedar": ("00h40m30.4400s", "+56d32m14.4s", 2.24),
    "Caph": ("00h09m10.6860s", "+59d08m59.2s", 2.28),
    "Gamma Cas": ("00h56m42.5280s", "+60d43m00.3s", 2.15),
    "Ruchbah": ("01h25m48.9480s", "+60d14m07.0s", 2.68),
    "Dubhe": ("11h03m43.6710s", "+61d45m03.7s", 1.79),
    "Merak": ("11h01m50.4980s", "+56d22m56.7s", 2.37),
    "Phecda": ("11h53m49.8470s", "+53d41m41.1s", 2.43),
    "Megrez": ("12h15m25.5600s", "+57d01m57.4s", 3.31),
    "Alioth": ("12h54m01.7490s", "+55d57m35.4s", 1.76),
    "Mizar": ("13h23m55.5380s", "+54d55m31.3s", 2.23),
    "Alkaid": ("13h47m32.4370s", "+49d18m47.8s", 1.85),
}

CONSTELLATION_LINES = (
    ("Betelgeuse", "Bellatrix"),
    ("Bellatrix", "Mintaka"),
    ("Mintaka", "Alnilam"),
    ("Alnilam", "Alnitak"),
    ("Alnitak", "Saiph"),
    ("Saiph", "Rigel"),
    ("Rigel", "Mintaka"),
    ("Betelgeuse", "Alnilam"),
    ("Betelgeuse", "Saiph"),
    ("Aldebaran", "Elnath"),
    ("Aldebaran", "Capella"),
    ("Castor", "Pollux"),
    ("Regulus", "Pollux"),
    ("Spica", "Arcturus"),
    ("Gienah", "Algorab"),
    ("Algorab", "Kraz"),
    ("Kraz", "Minkar"),
    ("Minkar", "Gienah"),
    ("Spica", "Gienah"),
    ("Antares", "Shaula"),
    ("Antares", "Sargas"),
    ("Vega", "Deneb"),
    ("Deneb", "Altair"),
    ("Schedar", "Caph"),
    ("Schedar", "Gamma Cas"),
    ("Gamma Cas", "Ruchbah"),
    ("Dubhe", "Merak"),
    ("Merak", "Phecda"),
    ("Phecda", "Megrez"),
    ("Megrez", "Alioth"),
    ("Alioth", "Mizar"),
    ("Mizar", "Alkaid"),
)


_STAR_COORDS = {
    name: SkyCoord(ra=ra, dec=dec, frame="icrs")
    for name, (ra, dec, _mag) in STAR_CATALOG.items()
}

_last_compute_t: float = 0.0
_last_obstime: Optional[Time] = None
_last_loc_key: Optional[Tuple[float, float, float]] = None
_last_sky_snapshot: Optional[Dict[str, Any]] = None
_last_alt_deg: Optional[float] = None
_last_az_deg: Optional[float] = None
_last_heading_deg: float = 0.0


def _wrap180(x_deg: float) -> float:
    return ((x_deg + 180.0) % 360.0) - 180.0


def _now_time() -> Time:
    return Time.now()


def _location(lat: float, lon: float, alt_m: float) -> EarthLocation:
    return EarthLocation.from_geodetic(lon * u.deg, lat * u.deg, height=alt_m * u.m)


def _boresight_az_alt(pan_deg, tilt_deg, heading_deg):
    pan_off = _cfg.pan_dir * (pan_deg - _cfg.pan_zero_deg)
    alt_off = -_cfg.tilt_dir * (tilt_deg - _cfg.tilt_zero_deg)
    az = (heading_deg + _cfg.yaw_bias_deg + pan_off) % 360.0
    alt = _cfg.pitch_bias_deg + alt_off
    return az, alt


def _azalt_to_enu(az_deg: float, alt_deg: float) -> np.ndarray:
    az = np.deg2rad(az_deg)
    alt = np.deg2rad(alt_deg)
    c = np.cos(alt)
    s = np.sin(alt)
    return np.array([c * np.sin(az), c * np.cos(az), s], dtype=float)


def _camera_basis_from_boresight(az_cam: float, alt_cam: float, roll_deg: float):
    e3 = _azalt_to_enu(az_cam, alt_cam)
    up = np.array([0.0, 0.0, 1.0], dtype=float)
    e2 = up - np.dot(up, e3) * e3
    n = np.linalg.norm(e2)
    if n < 1e-9:
        e2 = np.array([1.0, 0.0, 0.0], dtype=float) - np.dot(np.array([1.0, 0.0, 0.0], dtype=float), e3) * e3
        n = np.linalg.norm(e2)
    e2 /= n
    e1 = np.cross(e2, e3)
    e1 /= np.linalg.norm(e1)

    psi = np.deg2rad(roll_deg)
    c = np.cos(psi)
    s = -np.sin(psi)
    e1r = c * e1 + s * e2
    e2r = -s * e1 + c * e2
    return e1r, e2r, e3


def _project_intrinsics(v_w, e1, e2, e3, fx, fy, cx, cy, k=None):
    vx, vy, vz = float(np.dot(v_w, e1)), float(np.dot(v_w, e2)), float(np.dot(v_w, e3))
    if vz <= 1e-6:
        return None, None, False, 0.0, 0.0
    xn, yn = vx / vz, vy / vz
    if k is not None:
        k1, k2, p1, p2, k3 = k
        r2 = xn * xn + yn * yn
        r4 = r2 * r2
        r6 = r4 * r2
        radial = 1 + k1 * r2 + k2 * r4 + k3 * r6
        xnd = xn * radial + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
        ynd = yn * radial + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
    else:
        xnd, ynd = xn, yn
    xpix = int(round(cx + fx * xnd))
    ypix = int(round(cy - fy * ynd))
    theta_x = np.rad2deg(np.arctan2(vx, vz))
    theta_y = np.rad2deg(np.arctan2(vy, vz))
    return xpix, ypix, True, theta_x, theta_y


def _project_dir_to_px(v_w: np.ndarray, e1: np.ndarray, e2: np.ndarray, e3: np.ndarray,
                       w: int, h: int, FOV_H: float, FOV_V: float):
    vx = float(np.dot(v_w, e1))
    vy = float(np.dot(v_w, e2))
    vz = float(np.dot(v_w, e3))
    if vz <= 1e-6:
        return None, None, False, 0.0, 0.0

    fx = (w * 0.5) / np.tan(np.deg2rad(FOV_H) * 0.5)
    fy = (h * 0.5) / np.tan(np.deg2rad(FOV_V) * 0.5)
    theta_x = np.arctan2(vx, vz)
    theta_y = np.arctan2(vy, vz)
    if abs(theta_x) > np.deg2rad(FOV_H * 0.5) or abs(theta_y) > np.deg2rad(FOV_V * 0.5):
        return None, None, False, np.rad2deg(theta_x), np.rad2deg(theta_y)

    cx, cy = w // 2, h // 2
    x = int(round(cx + fx * (vx / vz)))
    y = int(round(cy - fy * (vy / vz)))
    return x, y, True, np.rad2deg(theta_x), np.rad2deg(theta_y)


def _heading_from_gps(gps_data: Dict[str, Any]) -> float:
    global _last_heading_deg
    cog = gps_data.get("course_deg")
    if isinstance(cog, (int, float)):
        _last_heading_deg = float(cog) % 360.0
    return _last_heading_deg


def _build_altaz_frame(obstime: Time, loc: EarthLocation) -> AltAz:
    if _cfg.use_refraction:
        return AltAz(
            obstime=obstime,
            location=loc,
            pressure=_cfg.pressure_hPa * u.hPa,
            temperature=_cfg.temperature_C * u.deg_C,
            relative_humidity=0.5,
            obswl=550 * u.nm,
        )
    return AltAz(obstime=obstime, location=loc, pressure=0 * u.hPa)


def _refresh_if_needed(lat: float, lon: float, alt_m: float):
    global _last_compute_t, _last_obstime, _last_loc_key, _last_sky_snapshot, _last_alt_deg, _last_az_deg

    tnow = time.time()
    loc_key = (round(lat, 5), round(lon, 5), round(alt_m, 0))
    if (
        _last_obstime is not None
        and _last_loc_key == loc_key
        and (tnow - _last_compute_t) < _cfg.update_period_s
        and _last_sky_snapshot is not None
    ):
        return

    obstime = _now_time()
    loc = _location(lat, lon, alt_m)
    altaz_frame = _build_altaz_frame(obstime, loc)

    planets: List[Dict[str, Any]] = []
    for body_name, label, color, radius_px in PLANET_SPECS:
        body_coord = get_moon(obstime, location=loc) if body_name == "moon" else get_body(body_name, obstime, loc)
        body_altaz = body_coord.transform_to(altaz_frame)
        az_deg = float(body_altaz.az.to_value(u.deg))
        alt_deg = float(body_altaz.alt.to_value(u.deg))
        planets.append(
            {
                "id": body_name,
                "name": label,
                "az_deg": az_deg,
                "alt_deg": alt_deg,
                "color": color,
                "radius_px": radius_px,
                "vector": _azalt_to_enu(az_deg, alt_deg),
            }
        )
        if body_name == "moon":
            _last_az_deg = az_deg
            _last_alt_deg = alt_deg

    stars: Dict[str, Dict[str, Any]] = {}
    for name, coord in _STAR_COORDS.items():
        star_altaz = coord.transform_to(altaz_frame)
        az_deg = float(star_altaz.az.to_value(u.deg))
        alt_deg = float(star_altaz.alt.to_value(u.deg))
        mag = float(STAR_CATALOG[name][2])
        stars[name] = {
            "name": name,
            "az_deg": az_deg,
            "alt_deg": alt_deg,
            "mag": mag,
            "vector": _azalt_to_enu(az_deg, alt_deg),
        }

    _last_sky_snapshot = {
        "planets": planets,
        "stars": stars,
    }
    _last_obstime = obstime
    _last_loc_key = loc_key
    _last_compute_t = tnow


def _camera_solution(
    gps_data,
    pan_deg,
    tilt_deg,
    heading_true_deg=None,
    pitch_true_deg=None,
    roll_deg=None,
    mount_yaw_deg=0.0,
    mount_pitch_deg=0.0,
):
    heading = heading_true_deg if heading_true_deg is not None else _heading_from_gps(gps_data)
    cam_az, cam_alt = _boresight_az_alt(pan_deg, tilt_deg, heading + float(mount_yaw_deg))
    if pitch_true_deg is not None:
        cam_alt += float(pitch_true_deg)
    cam_alt += float(mount_pitch_deg)
    e1, e2, e3 = _camera_basis_from_boresight(cam_az, cam_alt, roll_deg if roll_deg is not None else _cfg.camera_roll_deg)
    return heading, cam_az, cam_alt, e1, e2, e3


def _project_target(v_w, e1, e2, e3, w, h, FOV_H, FOV_V, intrinsics=None, distort=None):
    if intrinsics:
        fx, fy, cx, cy = intrinsics
        if not np.isfinite([fx, fy, cx, cy]).all() or fx <= 0 or fy <= 0:
            return {"x": None, "y": None, "inside": False, "theta_x_deg": 0.0, "theta_y_deg": 0.0, "reason": "bad_intrinsics"}
        x, y, inside, thx, thy = _project_intrinsics(v_w, e1, e2, e3, fx, fy, cx, cy, k=distort)
    else:
        x, y, inside, thx, thy = _project_dir_to_px(v_w, e1, e2, e3, w, h, FOV_H, FOV_V)

    if x is None or y is None or not np.isfinite([x, y]).all():
        reason = "behind_cam"
        if float(np.dot(v_w, e3)) > 1e-6:
            reason = "outside_fov"
        return {"x": None, "y": None, "inside": False, "theta_x_deg": thx, "theta_y_deg": thy, "reason": reason}
    if not inside or x < -2 * w or x > 3 * w or y < -2 * h or y > 3 * h:
        return {"x": None, "y": None, "inside": False, "theta_x_deg": thx, "theta_y_deg": thy, "reason": "outside_fov"}
    return {"x": int(x), "y": int(y), "inside": True, "theta_x_deg": thx, "theta_y_deg": thy, "reason": ""}


def _draw_label(frame, text: str, x: int, y: int, color: Tuple[int, int, int]) -> None:
    cv2.putText(
        frame,
        text,
        (int(x), int(y)),
        cv2.FONT_HERSHEY_SIMPLEX,
        _cfg.font_scale,
        color,
        _cfg.font_thickness,
        cv2.LINE_AA,
    )


def _star_radius_for_mag(mag: float) -> int:
    if mag <= 0.5:
        return 3
    if mag <= 1.5:
        return 2
    return 1


def _sky_from_gps(gps_data: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    lat = gps_data.get("lat")
    lon = gps_data.get("lon")
    if lat is None or lon is None:
        return None
    alt_m = float(gps_data.get("alt_m", _cfg.default_alt_m))
    _refresh_if_needed(float(lat), float(lon), alt_m)
    return _last_sky_snapshot


def overlay_sky(frame, gps_data, pan_deg, tilt_deg, FOV_H, FOV_V,
                *, heading_true_deg=None, pitch_true_deg=None, roll_deg=None,
                intrinsics=None, distort=None, debug=False, mount_yaw_deg=0.0, mount_pitch_deg=0.0):
    if frame is None or frame.size == 0:
        return {"visible_planets": 0, "visible_stars": 0, "visible_lines": 0, "status": "no_frame"}

    sky = _sky_from_gps(gps_data)
    if sky is None:
        return {"visible_planets": 0, "visible_stars": 0, "visible_lines": 0, "status": "no_gps"}

    h, w = frame.shape[:2]
    _heading, _cam_az, _cam_alt, e1, e2, e3 = _camera_solution(
        gps_data,
        pan_deg,
        tilt_deg,
        heading_true_deg=heading_true_deg,
        pitch_true_deg=pitch_true_deg,
        roll_deg=roll_deg,
        mount_yaw_deg=mount_yaw_deg,
        mount_pitch_deg=mount_pitch_deg,
    )

    star_pixels: Dict[str, Tuple[int, int]] = {}
    visible_stars = 0
    visible_lines = 0
    visible_planets = 0

    for name, star in sky["stars"].items():
        if float(star["mag"]) > float(_cfg.star_max_mag):
            continue
        projection = _project_target(star["vector"], e1, e2, e3, w, h, FOV_H, FOV_V, intrinsics=intrinsics, distort=distort)
        if projection["inside"]:
            star_pixels[name] = (int(projection["x"]), int(projection["y"]))
            visible_stars += 1

    for star_a, star_b in CONSTELLATION_LINES:
        if star_a not in star_pixels or star_b not in star_pixels:
            continue
        mag_a = float(sky["stars"][star_a]["mag"])
        mag_b = float(sky["stars"][star_b]["mag"])
        if max(mag_a, mag_b) > float(_cfg.line_max_mag):
            continue
        cv2.line(frame, star_pixels[star_a], star_pixels[star_b], (95, 70, 45), 1, cv2.LINE_AA)
        visible_lines += 1

    for name, star in sky["stars"].items():
        point = star_pixels.get(name)
        if point is None:
            continue
        radius = _star_radius_for_mag(float(star["mag"]))
        cv2.circle(frame, point, radius + 1, (90, 90, 90), 1, cv2.LINE_AA)
        cv2.circle(frame, point, radius, (235, 235, 235), -1, cv2.LINE_AA)
        if _cfg.draw_labels and float(star["mag"]) <= 1.2:
            _draw_label(frame, name, point[0] + 6, point[1] - 6, (200, 200, 200))

    for planet in sky["planets"]:
        projection = _project_target(planet["vector"], e1, e2, e3, w, h, FOV_H, FOV_V, intrinsics=intrinsics, distort=distort)
        if not projection["inside"]:
            continue
        visible_planets += 1
        x = int(projection["x"])
        y = int(projection["y"])
        radius_px = int(planet["radius_px"])
        color = tuple(int(c) for c in planet["color"])
        cv2.circle(frame, (x, y), radius_px + 2, color, 1, cv2.LINE_AA)
        cv2.circle(frame, (x, y), radius_px, color, -1, cv2.LINE_AA)
        if _cfg.draw_labels:
            _draw_label(frame, str(planet["name"]), x + 8, y - 8, color)

    status = "ok"
    if visible_planets == 0 and visible_stars == 0:
        status = "empty_fov"
    elif debug:
        status = "debug"
    return {
        "visible_planets": visible_planets,
        "visible_stars": visible_stars,
        "visible_lines": visible_lines,
        "status": status,
    }


def overlay_moon(frame, gps_data, pan_deg, tilt_deg, FOV_H, FOV_V,
                 *, heading_true_deg=None, pitch_true_deg=None, roll_deg=None,
                 intrinsics=None, distort=None, debug=True, mount_yaw_deg=0.0, mount_pitch_deg=0.0):
    sky = _sky_from_gps(gps_data)
    if sky is None:
        return frame

    moon_target = None
    for planet in sky["planets"]:
        if planet["id"] == "moon":
            moon_target = planet
            break
    if moon_target is None or frame is None or frame.size == 0:
        return frame

    h, w = frame.shape[:2]
    heading, cam_az, cam_alt, e1, e2, e3 = _camera_solution(
        gps_data,
        pan_deg,
        tilt_deg,
        heading_true_deg=heading_true_deg,
        pitch_true_deg=pitch_true_deg,
        roll_deg=roll_deg,
        mount_yaw_deg=mount_yaw_deg,
        mount_pitch_deg=mount_pitch_deg,
    )
    projection = _project_target(moon_target["vector"], e1, e2, e3, w, h, FOV_H, FOV_V, intrinsics=intrinsics, distort=distort)
    if projection["inside"]:
        x = int(projection["x"])
        y = int(projection["y"])
        cv2.circle(frame, (x, y), 7, (200, 200, 200), 2)
        cv2.circle(frame, (x, y), 5, (255, 255, 255), -1)
        label = f"Moon Az:{moon_target['az_deg']:6.2f} Alt:{moon_target['alt_deg']:5.2f}"
        _draw_label(frame, label, max(8, x + 8), max(20, y - 8), (255, 255, 255))
    elif debug:
        msg = f"[Moon NO DRAW] reason={projection['reason']} az={moon_target['az_deg']:.2f} alt={moon_target['alt_deg']:.2f}"
        _draw_label(frame, msg, 8, 20, (255, 255, 0))
        cam = f"cam_az={cam_az:.2f} cam_alt={cam_alt:.2f} yaw={heading:.2f}"
        _draw_label(frame, cam, 8, 40, (255, 255, 0))
    return frame


def get_moon_targets(gps_data: Dict[str, Any]) -> Dict[str, float]:
    lat = gps_data.get("lat")
    lon = gps_data.get("lon")
    if lat is None or lon is None:
        return {}

    alt_m = gps_data.get("alt_m", _cfg.default_alt_m)
    _refresh_if_needed(float(lat), float(lon), float(alt_m))
    if _last_alt_deg is None or _last_az_deg is None:
        return {}

    heading = _heading_from_gps(gps_data)
    pan_target = _cfg.pan_zero_deg + _wrap180(_last_az_deg - heading - _cfg.yaw_bias_deg)
    tilt_target = _cfg.tilt_zero_deg + (_cfg.pitch_bias_deg - _last_alt_deg)
    return {
        "pan_target_deg": float(pan_target % 360.0),
        "tilt_target_deg": float(tilt_target),
        "az_deg": float(_last_az_deg),
        "alt_deg": float(_last_alt_deg),
    }


def get_moon_error(gps_data, pan_deg, tilt_deg, heading_true_deg=None, roll_deg=None,
                   intrinsics=None, distort=None, FOV_H=60.0, FOV_V=60.0, mount_yaw_deg=0.0, mount_pitch_deg=0.0):
    sky = _sky_from_gps(gps_data)
    if sky is None:
        return {}

    moon_target = None
    for planet in sky["planets"]:
        if planet["id"] == "moon":
            moon_target = planet
            break
    if moon_target is None:
        return {}

    _heading, _cam_az, _cam_alt, e1, e2, e3 = _camera_solution(
        gps_data,
        pan_deg,
        tilt_deg,
        heading_true_deg=heading_true_deg,
        pitch_true_deg=None,
        roll_deg=roll_deg,
        mount_yaw_deg=mount_yaw_deg,
        mount_pitch_deg=mount_pitch_deg,
    )
    projection = _project_target(moon_target["vector"], e1, e2, e3, 100, 100, float(FOV_H), float(FOV_V), intrinsics=intrinsics, distort=distort)
    return {
        "err_pan_deg": float(projection["theta_x_deg"]),
        "err_tilt_deg": float(-projection["theta_y_deg"]),
        "az_deg": float(moon_target["az_deg"]),
        "alt_deg": float(moon_target["alt_deg"]),
    }
