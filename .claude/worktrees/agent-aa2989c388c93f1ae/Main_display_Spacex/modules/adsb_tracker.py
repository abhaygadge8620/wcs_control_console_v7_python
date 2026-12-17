from __future__ import annotations

import ast
import math
import socket
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np


_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def _geodetic_to_ecef(lat_deg: float, lon_deg: float, h_m: float) -> tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    x = (n + h_m) * cos_lat * math.cos(lon)
    y = (n + h_m) * cos_lat * math.sin(lon)
    z = (n * (1.0 - _WGS84_E2) + h_m) * sin_lat
    return x, y, z


def _ecef_to_enu(dx: float, dy: float, dz: float, lat0_deg: float, lon0_deg: float) -> tuple[float, float, float]:
    lat0 = math.radians(lat0_deg)
    lon0 = math.radians(lon0_deg)
    sin_lat = math.sin(lat0)
    cos_lat = math.cos(lat0)
    sin_lon = math.sin(lon0)
    cos_lon = math.cos(lon0)
    east = -sin_lon * dx + cos_lon * dy
    north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
    up = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz
    return east, north, up


def _az_el_from_enu(east: float, north: float, up: float) -> tuple[float, float, float]:
    azimuth_deg = (math.degrees(math.atan2(east, north)) + 360.0) % 360.0
    elevation_deg = math.degrees(math.atan2(up, math.hypot(east, north)))
    range_m = math.sqrt(east * east + north * north + up * up)
    return azimuth_deg, elevation_deg, range_m


def _haversine_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    earth_radius_km = 6371.0088
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = (
        math.sin(dlat / 2.0) ** 2
        + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon / 2.0) ** 2
    )
    return earth_radius_km * (2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a)))


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_lambda = math.radians(lon2 - lon1)
    y = math.sin(delta_lambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(delta_lambda)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _horizontal_velocity_from_track(gs_kt: float, track_deg: float) -> tuple[float, float]:
    speed_mps = float(gs_kt) * 0.514444
    track_rad = math.radians(float(track_deg) % 360.0)
    east_mps = speed_mps * math.sin(track_rad)
    north_mps = speed_mps * math.cos(track_rad)
    return east_mps, north_mps


def _baro_to_geo_height_m(
    alt_baro_ft: float,
    qnh_hpa: float,
    bias_ft: float,
    geoid_sep_m: float,
    clamp_ft: tuple[float, float],
) -> float:
    pressure_alt_ft = max(float(clamp_ft[0]), min(float(clamp_ft[1]), float(alt_baro_ft)))
    true_alt_ft = pressure_alt_ft + (float(qnh_hpa) - 1013.25) * 27.0 + float(bias_ft)
    return (true_alt_ft * 0.3048) + float(geoid_sep_m)


def _alt_color_bgr(alt_ft: Optional[float]) -> tuple[int, int, int]:
    altitude = 0.0 if alt_ft is None else max(0.0, min(40000.0, float(alt_ft)))
    blend = altitude / 40000.0
    return (int(round(255 * (1.0 - blend))), 0, int(round(255 * blend)))


def _safe_float(value: str) -> Optional[float]:
    try:
        if value is None or value == "":
            return None
        return float(value)
    except Exception:
        return None


def _coerce_parts(payload) -> list[str]:
    if isinstance(payload, (list, tuple)):
        return [str(item) if item is not None else "" for item in payload]
    if isinstance(payload, bytes):
        payload = payload.decode(errors="ignore").strip()
    elif isinstance(payload, str):
        payload = payload.strip()
    else:
        return []
    if not payload:
        return []
    if payload[0] == "[" and payload[-1] == "]":
        try:
            values = ast.literal_eval(payload)
            if isinstance(values, (list, tuple)):
                return [str(item) if item is not None else "" for item in values]
        except Exception:
            pass
    return [part.strip() for part in payload.split(",")]


class ADSBTrackerModule:
    _MAX_PREDICTION_SEC = 1.2
    _VELOCITY_SMOOTHING_ALPHA = 0.22
    _POSITION_SMOOTHING_ALPHA = 0.30

    def __init__(
        self,
        *,
        udp_host: str = "0.0.0.0",
        udp_port: int = 30003,
        max_track_age_sec: float = 15.0,
        max_radius_km: float = 20.0,
    ) -> None:
        self.udp_host = str(udp_host)
        self.udp_port = int(udp_port)
        self.max_track_age_sec = max(1.0, float(max_track_age_sec))
        self.max_radius_km = max(0.1, float(max_radius_km))
        self.geometry_mode = "ecef"
        self._alt_shim = {
            "enabled": True,
            "qnh_hpa": 1013.25,
            "baro_bias_ft": 0.0,
            "geoid_sep_m": 0.0,
            "clamp_ft": (-2000.0, 60000.0),
        }
        self._ppi_cfg = {
            "enabled": True,
            "north_up": True,
            "center": None,
            "radius_km": None,
            "pixels_per_km": None,
            "diameter_px": None,
            "opacity": 0.75,
            "ring_count": 3,
            "show_labels": True,
        }
        self._display_cfg = {
            "smoothing_sec": 0.35,
            "prediction_hold_sec": 1.0,
            "drop_after_sec": 2.0,
        }
        self._own_lat: Optional[float] = None
        self._own_lon: Optional[float] = None
        self._own_alt_m: Optional[float] = None
        self._own_course_deg: Optional[float] = None
        self._ac: Dict[str, Dict] = {}
        self._hex_by_slot: List[Optional[str]] = [None] * 10
        self._slot_by_hex: Dict[str, int] = {}
        self._lock = threading.RLock()
        self._running = False
        self._sock: Optional[socket.socket] = None
        self._rx_thread: Optional[threading.Thread] = None
        self._last_rx_time: Optional[float] = None
        self._rx_count = 0
        self._rx_rate_ema = 0.0
        self._ema_alpha = 0.2
        self._overlay_callback: Optional[Callable[[np.ndarray], np.ndarray]] = None

    def set_geometry_mode(self, mode: str) -> None:
        self.geometry_mode = "ecef" if str(mode or "").strip().lower().startswith("e") else "spherical"

    def configure_altitude_shim(
        self,
        *,
        enabled: Optional[bool] = None,
        qnh_hpa: Optional[float] = None,
        baro_bias_ft: Optional[float] = None,
        geoid_sep_m: Optional[float] = None,
        clamp_ft: Optional[tuple[float, float]] = None,
    ) -> None:
        with self._lock:
            if enabled is not None:
                self._alt_shim["enabled"] = bool(enabled)
            if qnh_hpa is not None:
                self._alt_shim["qnh_hpa"] = float(qnh_hpa)
            if baro_bias_ft is not None:
                self._alt_shim["baro_bias_ft"] = float(baro_bias_ft)
            if geoid_sep_m is not None:
                self._alt_shim["geoid_sep_m"] = float(geoid_sep_m)
            if clamp_ft is not None:
                low, high = float(clamp_ft[0]), float(clamp_ft[1])
                self._alt_shim["clamp_ft"] = (min(low, high), max(low, high))

    def configure_ppi(
        self,
        *,
        enabled: Optional[bool] = None,
        north_up: Optional[bool] = None,
        center: Optional[Tuple[int, int]] = None,
        radius_km: Optional[float] = None,
        pixels_per_km: Optional[float] = None,
        diameter_px: Optional[int] = None,
        opacity: Optional[float] = None,
        ring_count: Optional[int] = None,
        show_labels: Optional[bool] = None,
    ) -> None:
        with self._lock:
            if enabled is not None:
                self._ppi_cfg["enabled"] = bool(enabled)
            if north_up is not None:
                self._ppi_cfg["north_up"] = bool(north_up)
            if center is not None:
                self._ppi_cfg["center"] = (int(center[0]), int(center[1]))
            if radius_km is not None:
                self._ppi_cfg["radius_km"] = max(0.1, float(radius_km))
            if pixels_per_km is not None:
                self._ppi_cfg["pixels_per_km"] = float(pixels_per_km) if float(pixels_per_km) > 0.0 else None
            if diameter_px is not None:
                self._ppi_cfg["diameter_px"] = int(diameter_px) if int(diameter_px) > 0 else None
            if opacity is not None:
                self._ppi_cfg["opacity"] = max(0.0, min(1.0, float(opacity)))
            if ring_count is not None:
                self._ppi_cfg["ring_count"] = max(0, int(ring_count))
            if show_labels is not None:
                self._ppi_cfg["show_labels"] = bool(show_labels)

    def configure_display_smoothing(
        self,
        *,
        smoothing_sec: Optional[float] = None,
        prediction_hold_sec: Optional[float] = None,
        drop_after_sec: Optional[float] = None,
    ) -> None:
        with self._lock:
            if smoothing_sec is not None:
                self._display_cfg["smoothing_sec"] = max(0.0, float(smoothing_sec))
            if prediction_hold_sec is not None:
                self._display_cfg["prediction_hold_sec"] = max(0.0, float(prediction_hold_sec))
            if drop_after_sec is not None:
                self._display_cfg["drop_after_sec"] = max(0.0, float(drop_after_sec))

    def set_own_gps(
        self,
        *,
        lat: Optional[float],
        lon: Optional[float],
        alt_m: Optional[float] = None,
        course_deg: Optional[float] = None,
    ) -> None:
        with self._lock:
            self._own_lat = None if lat is None else float(lat)
            self._own_lon = None if lon is None else float(lon)
            self._own_alt_m = None if alt_m is None else float(alt_m)
            self._own_course_deg = None if course_deg is None else float(course_deg)

    def set_overlay_callback(self, func: Optional[Callable[[np.ndarray], np.ndarray]]) -> None:
        self._overlay_callback = func

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, name="adsb-udp-thread", daemon=True)
        self._rx_thread.start()

    def stop(self) -> None:
        self._running = False
        try:
            if self._sock is not None:
                self._sock.close()
        except Exception:
            pass
        self._sock = None
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        self._rx_thread = None

    def get_snapshot(self) -> Dict:
        with self._lock:
            now = time.time()
            connection = {
                "connected": bool(self._sock is not None),
                "udp_host": self.udp_host,
                "udp_port": self.udp_port,
                "last_rx_age_sec": None if self._last_rx_time is None else max(0.0, now - self._last_rx_time),
                "rx_rate_hz_ema": float(self._rx_rate_ema),
            }
            ownship = {
                "lat": self._own_lat,
                "lon": self._own_lon,
                "alt_m": self._own_alt_m,
                "course_deg": self._own_course_deg,
            }
            aircraft: List[Dict] = []
            for hex_id, row in self._ac.items():
                if not row or not row.get("_in_range", False):
                    continue
                snapshot_row = self._predict_row_locked(row, now)
                snapshot_row = self._interpolate_display_row_locked(row, snapshot_row, now)
                if snapshot_row is None:
                    continue
                snapshot_row["hex"] = hex_id
                snapshot_row["list_no"] = self._slot_by_hex.get(hex_id)
                aircraft.append(snapshot_row)
            aircraft.sort(
                key=lambda row: (
                    float("inf") if row.get("range_km") is None else float(row.get("range_km")),
                    str(row.get("hex") or ""),
                )
            )
            return {
                "timestamp": now,
                "connection": connection,
                "ownship": ownship,
                "aircraft": aircraft,
            }

    def render_ppi_overlay(
        self,
        frame: np.ndarray,
        *,
        north_up: Optional[bool] = None,
        radius_km: Optional[float] = None,
        center: Optional[Tuple[int, int]] = None,
        pixels_per_km: Optional[float] = None,
        diameter_px: Optional[int] = None,
    ) -> np.ndarray:
        if frame is None or frame.size == 0:
            return frame
        snap = self.get_snapshot()
        if not self._ppi_cfg["enabled"]:
            return frame

        cfg = self._ppi_cfg
        height, width = frame.shape[:2]
        resolved_north_up = cfg["north_up"] if north_up is None else bool(north_up)
        resolved_radius_km = (
            cfg["radius_km"]
            if (radius_km is None and cfg["radius_km"] is not None)
            else (self.max_radius_km if radius_km is None else max(0.1, float(radius_km)))
        )
        resolved_center = cfg["center"] if (center is None and cfg["center"] is not None) else center
        center_x, center_y = resolved_center if resolved_center else (width // 2, height // 2)

        if diameter_px is None:
            diameter_px = cfg["diameter_px"]
        if diameter_px is not None and int(diameter_px) > 0:
            radius_px = max(4, int(round(int(diameter_px) / 2.0)))
            px_per_km = radius_px / resolved_radius_km
        else:
            resolved_pixels_per_km = (
                float(pixels_per_km)
                if pixels_per_km is not None and float(pixels_per_km) > 0.0
                else cfg["pixels_per_km"]
            )
            if resolved_pixels_per_km is None:
                radius_px = max(4, int(0.60 * min(width, height) / 2.0))
                px_per_km = radius_px / resolved_radius_km
            else:
                px_per_km = float(resolved_pixels_per_km)
                radius_px = max(4, int(round(px_per_km * resolved_radius_km)))

        base = frame.copy()
        overlay = base.copy()
        cv2.circle(overlay, (center_x, center_y), radius_px, (80, 80, 80), 1, cv2.LINE_AA)
        ring_count = max(0, int(cfg["ring_count"]))
        for ring_index in range(1, ring_count + 1):
            ring_radius = int(round(radius_px * (ring_index / (ring_count + 1))))
            cv2.circle(overlay, (center_x, center_y), ring_radius, (50, 50, 50), 1, cv2.LINE_AA)
        cv2.line(overlay, (center_x, center_y - radius_px), (center_x, center_y - radius_px + 12), (90, 90, 90), 2, cv2.LINE_AA)
        cv2.putText(overlay, "N", (center_x - 6, center_y - radius_px - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (120, 120, 120), 1, cv2.LINE_AA)
        cv2.line(overlay, (center_x - radius_px, center_y), (center_x + radius_px, center_y), (60, 60, 60), 1, cv2.LINE_AA)
        cv2.line(overlay, (center_x, center_y - radius_px), (center_x, center_y + radius_px), (60, 60, 60), 1, cv2.LINE_AA)

        own_course = snap["ownship"]["course_deg"]
        rotation_offset = 0.0 if resolved_north_up else (0.0 if own_course is None else float(own_course))

        for row in snap["aircraft"]:
            range_km = row.get("range_km")
            bearing_deg = row.get("bearing_deg")
            if range_km is None or bearing_deg is None or float(range_km) > float(resolved_radius_km):
                continue
            theta = math.radians((float(bearing_deg) - rotation_offset) % 360.0)
            target_radius_px = float(range_km) * px_per_km
            point_x = int(round(center_x + target_radius_px * math.sin(theta)))
            point_y = int(round(center_y - target_radius_px * math.cos(theta)))
            cv2.circle(overlay, (point_x, point_y), 6, _alt_color_bgr(row.get("alt_ft")), thickness=-1, lineType=cv2.LINE_AA)
            if cfg["show_labels"]:
                squawk = str(row.get("squawk") or "").strip()
                if squawk:
                    cv2.putText(overlay, squawk, (point_x + 9, point_y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 2, cv2.LINE_AA)
                    cv2.putText(overlay, squawk, (point_x + 9, point_y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1, cv2.LINE_AA)

        info = (
            f"ADSB {'NORTH-UP' if resolved_north_up else 'COURSE-UP'} "
            f"R={resolved_radius_km:.1f}km "
            f"TGT={len(snap['aircraft'])} "
            f"RX={'YES' if snap['connection']['connected'] else 'NO'} "
            f"{snap['connection']['rx_rate_hz_ema']:.2f}Hz"
        )
        cv2.putText(overlay, info, (10, height - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)

        alpha = max(0.0, min(1.0, float(cfg["opacity"])))
        if alpha < 1.0:
            cv2.addWeighted(overlay, alpha, base, 1.0 - alpha, 0, dst=overlay)
        if self._overlay_callback is not None:
            overlay = self._overlay_callback(overlay)
        frame[:] = overlay
        return frame

    def _update_slot_assignments_locked(self) -> None:
        candidates = []
        for hex_id, row in self._ac.items():
            if row.get("_in_range") and row.get("range_km") is not None:
                candidates.append((float(row["range_km"]), hex_id))
        candidates.sort(key=lambda item: item[0])
        keepers = {hex_id for _range_km, hex_id in candidates[:10]}

        for slot, hex_id in enumerate(list(self._hex_by_slot)):
            if hex_id is not None and hex_id not in keepers:
                self._hex_by_slot[slot] = None
                self._slot_by_hex.pop(hex_id, None)

        for _range_km, hex_id in candidates[:10]:
            if hex_id in self._slot_by_hex:
                continue
            for slot in range(10):
                if self._hex_by_slot[slot] is None:
                    self._hex_by_slot[slot] = hex_id
                    self._slot_by_hex[hex_id] = slot
                    break

    def _predict_row_locked(self, row: Dict, now: float) -> Dict:
        predicted = dict(row)
        east_m = row.get("east_smooth_m", row.get("east_m"))
        north_m = row.get("north_smooth_m", row.get("north_m"))
        up_m = row.get("up_smooth_m", row.get("up_m"))
        geometry_time = row.get("geometry_time")
        if east_m is None or north_m is None or up_m is None or geometry_time is None:
            return predicted

        prediction_hold_sec = max(0.0, float(self._display_cfg.get("prediction_hold_sec", self._MAX_PREDICTION_SEC)))
        dt = max(0.0, min(float(now) - float(geometry_time), self._MAX_PREDICTION_SEC, prediction_hold_sec))
        east_pred = float(east_m) + float(row.get("vel_east_mps", 0.0) or 0.0) * dt
        north_pred = float(north_m) + float(row.get("vel_north_mps", 0.0) or 0.0) * dt
        up_pred = float(up_m) + float(row.get("vel_up_mps", 0.0) or 0.0) * dt
        azimuth_deg, elevation_deg, range_m = _az_el_from_enu(east_pred, north_pred, up_pred)
        predicted["east_m"] = east_pred
        predicted["north_m"] = north_pred
        predicted["up_m"] = up_pred
        predicted["range_km"] = range_m / 1000.0
        predicted["bearing_deg"] = azimuth_deg
        predicted["pan_deg"] = azimuth_deg
        predicted["tilt_deg"] = elevation_deg if predicted.get("alt_ft") is not None else 0.0
        predicted["prediction_age_sec"] = dt
        predicted["_in_range"] = float(predicted.get("range_km", self.max_radius_km + 1.0)) <= self.max_radius_km
        return predicted

    def _interpolate_display_row_locked(self, row: Dict, predicted: Dict, now: float) -> Optional[Dict]:
        target_east = predicted.get("east_m")
        target_north = predicted.get("north_m")
        target_up = predicted.get("up_m")
        last_update = row.get("last_update")
        if target_east is None or target_north is None or target_up is None or last_update is None:
            return predicted

        age_since_update = max(0.0, float(now) - float(last_update))
        drop_after_sec = max(0.0, float(self._display_cfg.get("drop_after_sec", 0.0)))
        if drop_after_sec > 0.0 and age_since_update > drop_after_sec:
            return None

        prev_display_east = row.get("display_east_m")
        prev_display_north = row.get("display_north_m")
        prev_display_up = row.get("display_up_m")
        prev_display_time = row.get("display_time")
        if (
            prev_display_east is None
            or prev_display_north is None
            or prev_display_up is None
            or prev_display_time is None
        ):
            display_east = float(target_east)
            display_north = float(target_north)
            display_up = float(target_up)
        else:
            frame_dt = max(0.0, min(float(now) - float(prev_display_time), 1.0))
            smoothing_sec = max(0.0, float(self._display_cfg.get("smoothing_sec", 0.0)))
            if smoothing_sec <= 1e-6:
                blend = 1.0
            else:
                blend = 1.0 - math.exp(-frame_dt / smoothing_sec)
            display_east = float(prev_display_east) + (float(target_east) - float(prev_display_east)) * blend
            display_north = float(prev_display_north) + (float(target_north) - float(prev_display_north)) * blend
            display_up = float(prev_display_up) + (float(target_up) - float(prev_display_up)) * blend

        row["display_east_m"] = display_east
        row["display_north_m"] = display_north
        row["display_up_m"] = display_up
        row["display_time"] = float(now)

        azimuth_deg, elevation_deg, range_m = _az_el_from_enu(display_east, display_north, display_up)
        display_row = dict(predicted)
        display_row["east_m"] = display_east
        display_row["north_m"] = display_north
        display_row["up_m"] = display_up
        display_row["range_km"] = range_m / 1000.0
        display_row["bearing_deg"] = azimuth_deg
        display_row["pan_deg"] = azimuth_deg
        display_row["tilt_deg"] = elevation_deg if display_row.get("alt_ft") is not None else 0.0
        display_row["last_update_age_sec"] = age_since_update
        display_row["stale"] = age_since_update > max(
            0.0,
            float(self._display_cfg.get("prediction_hold_sec", 0.0)),
        )
        display_row["_in_range"] = float(display_row.get("range_km", self.max_radius_km + 1.0)) <= self.max_radius_km
        return display_row

    def _update_motion_state_locked(self, row: Dict, now: float, east_m: float, north_m: float, up_m: float) -> None:
        prev_smooth_east = row.get("east_smooth_m")
        prev_smooth_north = row.get("north_smooth_m")
        prev_smooth_up = row.get("up_smooth_m")
        if prev_smooth_east is not None and prev_smooth_north is not None and prev_smooth_up is not None:
            pos_alpha = self._POSITION_SMOOTHING_ALPHA
            east_m = (pos_alpha * float(east_m)) + ((1.0 - pos_alpha) * float(prev_smooth_east))
            north_m = (pos_alpha * float(north_m)) + ((1.0 - pos_alpha) * float(prev_smooth_north))
            up_m = (pos_alpha * float(up_m)) + ((1.0 - pos_alpha) * float(prev_smooth_up))

        derived_velocity = None
        prev_time = row.get("geometry_time")
        prev_east = row.get("east_smooth_m", row.get("east_m"))
        prev_north = row.get("north_smooth_m", row.get("north_m"))
        prev_up = row.get("up_smooth_m", row.get("up_m"))
        if prev_time is not None and prev_east is not None and prev_north is not None and prev_up is not None:
            dt = float(now) - float(prev_time)
            if 0.05 <= dt <= 60.0:
                derived_velocity = (
                    (float(east_m) - float(prev_east)) / dt,
                    (float(north_m) - float(prev_north)) / dt,
                    (float(up_m) - float(prev_up)) / dt,
                )

        track_velocity = None
        if row.get("gs_kt") is not None and row.get("track_deg") is not None:
            vel_east, vel_north = _horizontal_velocity_from_track(float(row["gs_kt"]), float(row["track_deg"]))
            vel_up = float(row.get("vrate_fpm", 0.0) or 0.0) * 0.00508
            track_velocity = (vel_east, vel_north, vel_up)

        if derived_velocity is not None and track_velocity is not None:
            vel_east = (0.65 * derived_velocity[0]) + (0.35 * track_velocity[0])
            vel_north = (0.65 * derived_velocity[1]) + (0.35 * track_velocity[1])
            vel_up = (0.65 * derived_velocity[2]) + (0.35 * track_velocity[2])
        elif derived_velocity is not None:
            vel_east, vel_north, vel_up = derived_velocity
        elif track_velocity is not None:
            vel_east, vel_north, vel_up = track_velocity
        else:
            vel_east = float(row.get("vel_east_mps", 0.0) or 0.0)
            vel_north = float(row.get("vel_north_mps", 0.0) or 0.0)
            vel_up = float(row.get("vel_up_mps", 0.0) or 0.0)

        prev_vel_east = row.get("vel_east_mps")
        prev_vel_north = row.get("vel_north_mps")
        prev_vel_up = row.get("vel_up_mps")
        if prev_vel_east is not None and prev_vel_north is not None and prev_vel_up is not None:
            vel_alpha = self._VELOCITY_SMOOTHING_ALPHA
            vel_east = (vel_alpha * float(vel_east)) + ((1.0 - vel_alpha) * float(prev_vel_east))
            vel_north = (vel_alpha * float(vel_north)) + ((1.0 - vel_alpha) * float(prev_vel_north))
            vel_up = (vel_alpha * float(vel_up)) + ((1.0 - vel_alpha) * float(prev_vel_up))

        row["east_m"] = float(east_m)
        row["north_m"] = float(north_m)
        row["up_m"] = float(up_m)
        row["east_smooth_m"] = float(east_m)
        row["north_smooth_m"] = float(north_m)
        row["up_smooth_m"] = float(up_m)
        row["geometry_time"] = float(now)
        row["vel_east_mps"] = float(vel_east)
        row["vel_north_mps"] = float(vel_north)
        row["vel_up_mps"] = float(vel_up)

    def _purge_stale(self) -> None:
        now = time.time()
        with self._lock:
            to_delete = [
                hex_id
                for hex_id, row in self._ac.items()
                if (now - float(row.get("last_update", 0.0))) > self.max_track_age_sec
            ]
            for hex_id in to_delete:
                slot = self._slot_by_hex.pop(hex_id, None)
                if slot is not None:
                    self._hex_by_slot[slot] = None
                del self._ac[hex_id]
            self._update_slot_assignments_locked()

    def _rx_loop(self) -> None:
        last_rate_t = time.time()
        last_count = 0
        while self._running:
            now = time.time()
            if now - last_rate_t >= 1.0:
                interval = max(1e-6, now - last_rate_t)
                inst_rate = max(0, self._rx_count - last_count) / interval
                self._rx_rate_ema = (1.0 - self._ema_alpha) * self._rx_rate_ema + self._ema_alpha * inst_rate
                last_rate_t = now
                last_count = self._rx_count

            if self._sock is None:
                try:
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    sock.bind((self.udp_host, self.udp_port))
                    sock.settimeout(0.5)
                    self._sock = sock
                except Exception:
                    time.sleep(0.5)
                    self._purge_stale()
                    continue

            try:
                data, _addr = self._sock.recvfrom(65535)
                line = data.decode(errors="ignore").strip()
                if not line:
                    continue
                self._rx_count += 1
                self._last_rx_time = time.time()
                self._ingest_basesation_line(line)
                self._purge_stale()
            except socket.timeout:
                self._purge_stale()
            except Exception:
                try:
                    if self._sock is not None:
                        self._sock.close()
                except Exception:
                    pass
                self._sock = None
                self._purge_stale()

    def _ingest_basesation_line(self, payload) -> None:
        parts = _coerce_parts(payload)
        if not parts or len(parts) < 5 or parts[0] != "MSG":
            return

        hex_id = (parts[4] or "").upper()
        if not hex_id:
            return

        callsign = parts[10] if len(parts) > 10 and parts[10] else None
        alt_ft = _safe_float(parts[11]) if len(parts) > 11 else None
        gs_kt = _safe_float(parts[12]) if len(parts) > 12 else None
        track_deg = _safe_float(parts[13]) if len(parts) > 13 else None
        lat = _safe_float(parts[14]) if len(parts) > 14 else None
        lon = _safe_float(parts[15]) if len(parts) > 15 else None
        vrate_fpm = _safe_float(parts[16]) if len(parts) > 16 else None
        squawk = parts[17] if len(parts) > 17 and parts[17] else None
        is_ground = parts[21] if len(parts) > 21 and parts[21] else None
        subtype = parts[1] if len(parts) > 1 else ""

        now = time.time()
        with self._lock:
            row = self._ac.get(hex_id, {})
            row["hex"] = hex_id
            if callsign:
                row["callsign"] = callsign
            if alt_ft is not None:
                row["alt_ft"] = alt_ft
            if gs_kt is not None:
                row["gs_kt"] = gs_kt
            if track_deg is not None:
                row["track_deg"] = track_deg
            if lat is not None:
                row["lat"] = lat
            if lon is not None:
                row["lon"] = lon
            if vrate_fpm is not None:
                row["vrate_fpm"] = vrate_fpm
            if squawk:
                row["squawk"] = squawk
            if is_ground in {"0", "1"}:
                row["on_ground"] = (is_ground == "1")
            row["last_update"] = now

            own_lat = self._own_lat
            own_lon = self._own_lon
            own_alt_m = 0.0 if self._own_alt_m is None else float(self._own_alt_m)
            geoid_sep_m = float(self._alt_shim["geoid_sep_m"])
            has_position = row.get("lat") is not None and row.get("lon") is not None
            if has_position and own_lat is not None and own_lon is not None:
                if row.get("alt_ft") is not None:
                    if self._alt_shim["enabled"]:
                        target_h_m = _baro_to_geo_height_m(
                            float(row["alt_ft"]),
                            float(self._alt_shim["qnh_hpa"]),
                            float(self._alt_shim["baro_bias_ft"]),
                            geoid_sep_m,
                            self._alt_shim["clamp_ft"],
                        )
                    else:
                        target_h_m = float(row["alt_ft"]) * 0.3048
                else:
                    target_h_m = own_alt_m + geoid_sep_m
                own_h_m = own_alt_m + geoid_sep_m
                if self.geometry_mode == "ecef":
                    own_x, own_y, own_z = _geodetic_to_ecef(float(own_lat), float(own_lon), own_h_m)
                    tgt_x, tgt_y, tgt_z = _geodetic_to_ecef(float(row["lat"]), float(row["lon"]), target_h_m)
                    east, north, up = _ecef_to_enu(tgt_x - own_x, tgt_y - own_y, tgt_z - own_z, float(own_lat), float(own_lon))
                    azimuth_deg, elevation_deg, range_m = _az_el_from_enu(east, north, up)
                    self._update_motion_state_locked(row, now, east, north, up)
                    row["range_km"] = range_m / 1000.0
                    row["bearing_deg"] = azimuth_deg
                    row["pan_deg"] = azimuth_deg
                    row["tilt_deg"] = elevation_deg if row.get("alt_ft") is not None else 0.0
                else:
                    range_km = _haversine_km(float(own_lat), float(own_lon), float(row["lat"]), float(row["lon"]))
                    bearing_deg = _bearing_deg(float(own_lat), float(own_lon), float(row["lat"]), float(row["lon"]))
                    dz = target_h_m - own_h_m
                    horiz_m = max(1.0, range_km * 1000.0)
                    bearing_rad = math.radians(float(bearing_deg))
                    east = horiz_m * math.sin(bearing_rad)
                    north = horiz_m * math.cos(bearing_rad)
                    self._update_motion_state_locked(row, now, east, north, dz)
                    row["range_km"] = range_km
                    row["bearing_deg"] = bearing_deg
                    row["pan_deg"] = bearing_deg
                    row["tilt_deg"] = math.degrees(math.atan2(dz, horiz_m)) if row.get("alt_ft") is not None else 0.0
                row["_in_range"] = float(row.get("range_km", self.max_radius_km + 1.0)) <= self.max_radius_km
            elif not has_position:
                row["_in_range"] = False
            row["_last_subtype"] = subtype
            self._ac[hex_id] = row
            self._update_slot_assignments_locked()
