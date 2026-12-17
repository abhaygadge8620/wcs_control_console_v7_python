from __future__ import annotations

import argparse
from copy import deepcopy
from dataclasses import dataclass
import json
import math
import numpy as np
from pathlib import Path
import random
import socket
import statistics
import struct
import sys
import time
from typing import Any, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.telemetry.structs import TelemetryStructs

from tools.live_static_autotuner import (
    INVALID_TRACKER_STATUSES,
    INVALID_WCS_TRACKER_MODES,
    RawTrackerListener,
    SharedState,
    WcsPanelHook,
    WcsStatusListener,
    _axis_actual_deg,
    _beep,
    _confirm,
    _make_backup_path,
    _now_ms,
    _ready_diagnostics,
    _wait_for_tracker_ready,
)


@dataclass(frozen=True)
class TuneSpec:
    path: str
    low: float
    high: float
    sigma_frac: float


@dataclass(frozen=True)
class ProfilePreset:
    section_name: str
    status_profile_name: str
    role_summary: str
    scoring_focus: str
    tune_specs: tuple[TuneSpec, ...]
    score_mode: str = "dynamic_track"
    home_before_trial: bool = False


@dataclass
class TrialSample:
    t_rel_sec: float
    pan_error_deg: float
    tilt_error_deg: float
    pan_velocity_deg_s: float
    tilt_velocity_deg_s: float
    tracker_mode: str
    tracker_profile: str


@dataclass
class TrialScore:
    total: float
    pan_rmse_deg: float
    tilt_rmse_deg: float
    pan_p95_deg: float
    tilt_p95_deg: float
    pan_mean_abs_deg: float
    tilt_mean_abs_deg: float
    mean_mount_speed_deg_s: float
    sign_flips: int
    sample_count: int
    profile_mismatch_count: int
    gate_time_sec: float
    loss: bool = False


class UiBindingController:
    def __init__(self, cfg: AppConfig) -> None:
        self._cfg = cfg
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        ttl = struct.pack("b", 1)
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, ttl)
        try:
            self._sock.setsockopt(
                socket.IPPROTO_IP,
                socket.IP_MULTICAST_LOOP,
                1 if bool(self._cfg.joystick.multicast_loopback) else 0,
            )
        except OSError:
            pass
        iface_ip = str(self._cfg.joystick.multicast_iface).strip()
        if iface_ip:
            try:
                self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface_ip))
            except OSError:
                pass
        self._heartbeat = 0.0

    def close(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass

    def pulse_tracker_slew_toggle(self, hold_sec: float) -> None:
        self._publish_button(button_idx=6, value=1)
        time.sleep(max(0.02, float(hold_sec)))
        self._publish_button(button_idx=6, value=0)

    def _publish_button(self, *, button_idx: int, value: int) -> None:
        self._heartbeat += 1.0
        payload = {
            "connected": True,
            "heartbeat": self._heartbeat,
            "axes": {"x": 0.0, "y": 0.0},
            "thumbwheels": {"thumb_a": 0.0, "thumb_b": 0.0, "thumb_c": 0.0},
            "buttons": {f"button_{int(button_idx)}": int(value)},
            "hats": {},
        }
        self._sock.sendto(
            json.dumps(payload, separators=(",", ":")).encode("utf-8"),
            (str(self._cfg.joystick.multicast_group_addr), int(self._cfg.joystick.multicast_port)),
        )


class BoundedCmaEs:
    def __init__(
        self,
        *,
        center: list[float],
        sigma: list[float],
        lower: list[float],
        upper: list[float],
        seed: int,
        population_size: int,
    ) -> None:
        self.dim = len(center)
        self.lower = np.asarray(lower, dtype=float)
        self.upper = np.asarray(upper, dtype=float)
        self.mean = np.asarray(center, dtype=float)
        self.sigma = float(max(np.mean(sigma), 1e-6))
        self.population_size = int(max(4, population_size))
        self.mu = self.population_size // 2
        raw_weights = np.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1))
        self.weights = raw_weights / np.sum(raw_weights)
        self.mueff = float(np.sum(self.weights) ** 2 / np.sum(self.weights**2))
        self.cc = float((4 + self.mueff / self.dim) / (self.dim + 4 + 2 * self.mueff / self.dim))
        self.cs = float((self.mueff + 2) / (self.dim + self.mueff + 5))
        self.c1 = float(2 / (((self.dim + 1.3) ** 2) + self.mueff))
        self.cmu = float(
            min(
                1 - self.c1,
                2
                * ((self.mueff - 2 + (1 / self.mueff)) / (((self.dim + 2) ** 2) + self.mueff)),
            )
        )
        self.damps = float(1 + (2 * max(0.0, math.sqrt((self.mueff - 1) / (self.dim + 1)) - 1)) + self.cs)
        self.pc = np.zeros(self.dim, dtype=float)
        self.ps = np.zeros(self.dim, dtype=float)
        self.C = np.eye(self.dim, dtype=float)
        self.B = np.eye(self.dim, dtype=float)
        self.D = np.ones(self.dim, dtype=float)
        self.invsqrtC = np.eye(self.dim, dtype=float)
        self.chi_n = float(np.sqrt(self.dim) * (1 - (1 / (4 * self.dim)) + (1 / (21 * (self.dim**2)))))
        self.rng = np.random.default_rng(int(seed))
        self.generation = 0

    def ask(self) -> list[list[float]]:
        self._update_eigensystem()
        self._last_z: list[np.ndarray] = []
        self._last_y: list[np.ndarray] = []
        candidates: list[list[float]] = []
        for _ in range(self.population_size):
            z = self.rng.standard_normal(self.dim)
            y = self.B @ (self.D * z)
            x = np.clip(self.mean + (self.sigma * y), self.lower, self.upper)
            # Recompute the normalized step after clipping so adaptation sees the actual move.
            y_clipped = (x - self.mean) / max(self.sigma, 1e-12)
            self._last_z.append(z)
            self._last_y.append(y_clipped)
            candidates.append(x.tolist())
        return candidates

    def tell(self, candidates: list[list[float]], scores: list[float]) -> None:
        ranked = sorted(zip(scores, candidates, self._last_y), key=lambda item: float(item[0]))
        old_mean = self.mean.copy()
        top_y = np.asarray([item[2] for item in ranked[: self.mu]], dtype=float)
        weighted_y = np.sum(self.weights[:, None] * top_y, axis=0)
        self.mean = np.clip(old_mean + (self.sigma * weighted_y), self.lower, self.upper)

        invsqrt_y = self.invsqrtC @ weighted_y
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * invsqrt_y
        ps_norm = float(np.linalg.norm(self.ps))
        denom = math.sqrt(max(1e-12, 1 - ((1 - self.cs) ** (2 * (self.generation + 1)))))
        hsig = 1.0 if (ps_norm / denom) < (1.4 + (2 / (self.dim + 1))) * self.chi_n else 0.0
        self.pc = (1 - self.cc) * self.pc + hsig * math.sqrt(self.cc * (2 - self.cc) * self.mueff) * weighted_y

        rank_mu = np.zeros((self.dim, self.dim), dtype=float)
        for weight, step in zip(self.weights, top_y):
            rank_mu += float(weight) * np.outer(step, step)
        delta_hsig = (1 - hsig) * self.cc * (2 - self.cc)
        self.C = (
            (1 - self.c1 - self.cmu + delta_hsig) * self.C
            + self.c1 * np.outer(self.pc, self.pc)
            + self.cmu * rank_mu
        )
        self.sigma *= math.exp((self.cs / self.damps) * ((ps_norm / self.chi_n) - 1))
        self.sigma = float(max(self.sigma, 1e-6))
        self.generation += 1

    def _update_eigensystem(self) -> None:
        self.C = (self.C + self.C.T) / 2.0
        eigvals, eigvecs = np.linalg.eigh(self.C)
        eigvals = np.maximum(eigvals, 1e-12)
        self.D = np.sqrt(eigvals)
        self.B = eigvecs
        self.invsqrtC = self.B @ np.diag(1.0 / self.D) @ self.B.T


PROFILE_PRESETS: dict[str, ProfilePreset] = {
    "static_acquire": ProfilePreset(
        section_name="tracking_profile_static_acquire",
        status_profile_name="STATIC ACQUIRE",
        role_summary="Large-error ingress profile. It should pull the mount from home onto a stationary target quickly, "
        "with coordinated pan/tilt motion and limited overshoot.",
        scoring_focus="Time to enter the near-target gate, low overshoot, low hook/tilt kick, and stable convergence.",
        tune_specs=(
            TuneSpec("kp_pan", 0.10, 1.50, 0.10),
            TuneSpec("kd_pan", 0.10, 2.00, 0.10),
            TuneSpec("kp_tilt", 0.10, 1.50, 0.10),
            TuneSpec("kd_tilt", 0.10, 2.00, 0.10),
            TuneSpec("ff_rate_scale_pan", 0.00, 0.10, 0.08),
            TuneSpec("ff_rate_scale_tilt", 0.00, 0.10, 0.08),
            TuneSpec("max_pan_rate_deg_s", 2.0, 12.0, 0.10),
            TuneSpec("max_pan_accel_deg_s2", 5.0, 30.0, 0.10),
            TuneSpec("max_pan_jerk_deg_s3", 10.0, 40.0, 0.12),
            TuneSpec("max_tilt_rate_deg_s", 1.0, 8.0, 0.10),
            TuneSpec("max_tilt_accel_deg_s2", 3.0, 18.0, 0.10),
            TuneSpec("max_tilt_jerk_deg_s3", 8.0, 25.0, 0.12),
            TuneSpec("max_vector_rate_deg_s", 2.0, 12.0, 0.10),
            TuneSpec("max_vector_accel_deg_s2", 5.0, 30.0, 0.10),
            TuneSpec("max_vector_jerk_deg_s3", 10.0, 40.0, 0.12),
        ),
        score_mode="static_acquire",
        home_before_trial=True,
    ),
    "static_settle": ProfilePreset(
        section_name="tracking_profile_static_settle",
        status_profile_name="STATIC SETTLE",
        role_summary="Near-target damping profile. It should take over after acquire and remove hunting before hold.",
        scoring_focus="Low steady error, minimal sign flips, low chatter, and low residual mount speed.",
        tune_specs=(
            TuneSpec("kp_pan", 0.10, 1.20, 0.10),
            TuneSpec("kd_pan", 0.10, 1.60, 0.10),
            TuneSpec("kp_tilt", 0.10, 1.20, 0.10),
            TuneSpec("kd_tilt", 0.10, 1.20, 0.10),
            TuneSpec("alpha_pan", 0.15, 0.60, 0.10),
            TuneSpec("beta_pan", 0.02, 0.16, 0.10),
            TuneSpec("gamma_pan", 0.001, 0.020, 0.12),
            TuneSpec("alpha_tilt", 0.15, 0.60, 0.10),
            TuneSpec("beta_tilt", 0.02, 0.16, 0.10),
            TuneSpec("gamma_tilt", 0.001, 0.020, 0.12),
            TuneSpec("max_pan_rate_deg_s", 0.5, 6.0, 0.10),
            TuneSpec("max_pan_accel_deg_s2", 2.0, 20.0, 0.10),
            TuneSpec("max_tilt_rate_deg_s", 0.5, 4.0, 0.10),
            TuneSpec("max_tilt_accel_deg_s2", 2.0, 15.0, 0.10),
            TuneSpec("measurement_jump_reject_deg", 1.0, 6.0, 0.10),
        ),
        score_mode="static_settle",
        home_before_trial=True,
    ),
    "static_hold": ProfilePreset(
        section_name="tracking_profile_static_hold",
        status_profile_name="STATIC HOLD",
        role_summary="Zero-motion locked hold profile. It should suppress chatter, avoid false releases, and sit still once "
        "the target is centered.",
        scoring_focus="Minimal mount speed, minimal error jitter, very low sign flips, and no lock loss.",
        tune_specs=(
            TuneSpec("alpha_pan", 0.20, 0.90, 0.10),
            TuneSpec("beta_pan", 0.04, 0.40, 0.10),
            TuneSpec("gamma_pan", 0.001, 0.120, 0.12),
            TuneSpec("alpha_tilt", 0.20, 0.90, 0.10),
            TuneSpec("beta_tilt", 0.04, 0.40, 0.10),
            TuneSpec("gamma_tilt", 0.001, 0.120, 0.12),
            TuneSpec("measurement_jump_reject_deg", 2.0, 10.0, 0.10),
            TuneSpec("max_following_error_deg", 1.5, 3.5, 0.10),
        ),
        score_mode="static_hold",
        home_before_trial=True,
    ),
    "dynamic_0_7": ProfilePreset(
        section_name="tracking_profile_dynamic_0_7",
        status_profile_name="DYNAMIC 0 7",
        role_summary="Low-speed moving-target tracking profile for smooth motion in the 0-7 deg/s band.",
        scoring_focus="Low steady lag, low reversal upset, low divergence risk, and staying in the intended scheduled profile.",
        tune_specs=(
            TuneSpec("ff_rate_scale_pan", 0.75, 1.00, 0.06),
            TuneSpec("closing_ff_rate_scale", 0.20, 0.90, 0.10),
            TuneSpec("reversal_ff_rate_scale", 0.05, 0.70, 0.10),
            TuneSpec("max_pan_rate_deg_s", 8.0, 16.0, 0.10),
            TuneSpec("max_pan_accel_deg_s2", 12.0, 40.0, 0.10),
            TuneSpec("max_pan_jerk_deg_s3", 15.0, 60.0, 0.12),
            TuneSpec("max_following_error_deg", 2.2, 5.0, 0.10),
        ),
    ),
}


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


def _nested_attr_get(obj: object, path: str) -> Any:
    cur = obj
    for part in path.split("."):
        cur = getattr(cur, part)
    return cur


def _nested_attr_set(obj: object, path: str, value: Any) -> None:
    parts = path.split(".")
    cur = obj
    for part in parts[:-1]:
        cur = getattr(cur, part)
    setattr(cur, parts[-1], value)


def _axis_velocity_deg_s(status: dict[str, Any], axis: str) -> float:
    try:
        return float((((status.get("axes") or {}).get(axis.lower()) or {}).get("velocity_deg_s")) or 0.0)
    except Exception:
        return 0.0


def _tracker_enabled(status: dict[str, Any]) -> bool:
    try:
        return bool(((status.get("control") or {}).get("tracker_enabled")))
    except Exception:
        return False


def _tracker_locked(tracker: dict[str, Any]) -> bool:
    valid = tracker.get("tracker_valid", True) is not False
    status = str(tracker.get("tracker_status") or "").upper().strip()
    return valid and status not in INVALID_TRACKER_STATUSES


def _wait_until_tracker_locked(state: SharedState, timeout_sec: float, status_label: str) -> None:
    while True:
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            tracker, tracker_rx, _status, _status_rx = state.snapshot()
            now = time.monotonic()
            tracker_fresh = tracker is not None and (now - tracker_rx) <= 1.5
            if tracker_fresh and _tracker_locked(tracker or {}):
                return
            time.sleep(0.1)
        print(f"{status_label}: waiting for tracker lock ...")
        print(_ready_diagnostics(state))
        time.sleep(0.5)


def _wait_until_tracker_unlocked(state: SharedState, timeout_sec: float, status_label: str) -> None:
    while True:
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            tracker, tracker_rx, _status, _status_rx = state.snapshot()
            now = time.monotonic()
            tracker_fresh = tracker is not None and (now - tracker_rx) <= 1.5
            if tracker_fresh and not _tracker_locked(tracker or {}):
                return
            time.sleep(0.1)
        print(f"{status_label}: waiting for tracker unlock ...")
        print(_ready_diagnostics(state))
        time.sleep(0.5)


def _sign_flips(values: list[float], deadband: float = 0.02) -> int:
    flips = 0
    last_sign = 0
    for value in values:
        if value > deadband:
            sign = 1
        elif value < -deadband:
            sign = -1
        else:
            sign = 0
        if last_sign != 0 and sign != 0 and sign != last_sign:
            flips += 1
        if sign != 0:
            last_sign = sign
    return flips


def _p95(values: list[float]) -> float:
    if not values:
        return 0.0
    ordered = sorted(float(v) for v in values)
    idx = int(round(0.95 * (len(ordered) - 1)))
    return float(ordered[idx])


def _score_samples(samples: list[TrialSample], loss: bool, profile_mismatch_count: int) -> TrialScore:
    return _score_samples_for_mode("dynamic_track", samples, loss, profile_mismatch_count)


def _score_samples_for_mode(
    score_mode: str,
    samples: list[TrialSample],
    loss: bool,
    profile_mismatch_count: int,
) -> TrialScore:
    pan_errors = [float(s.pan_error_deg) for s in samples]
    tilt_errors = [float(s.tilt_error_deg) for s in samples]
    pan_abs = [abs(v) for v in pan_errors]
    tilt_abs = [abs(v) for v in tilt_errors]
    vector_abs = [math.hypot(float(s.pan_error_deg), float(s.tilt_error_deg)) for s in samples]
    pan_rmse = math.sqrt(sum(v * v for v in pan_errors) / max(1, len(pan_errors)))
    tilt_rmse = math.sqrt(sum(v * v for v in tilt_errors) / max(1, len(tilt_errors)))
    speed_mean = statistics.fmean(abs(s.pan_velocity_deg_s) + abs(s.tilt_velocity_deg_s) for s in samples) if samples else 0.0
    flips = _sign_flips(pan_errors) + _sign_flips(tilt_errors)
    insufficient_samples = len(samples) < 30
    gate_time_sec = -1.0
    if vector_abs:
        for sample, v in zip(samples, vector_abs):
            if v <= 0.5:
                gate_time_sec = float(sample.t_rel_sec)
                break
    if score_mode == "static_acquire":
        gate_penalty = 12.0 if gate_time_sec < 0.0 else (2.5 * gate_time_sec)
        total = (
            gate_penalty
            + (2.2 * statistics.fmean(vector_abs) if vector_abs else 0.0)
            + (2.0 * _p95(vector_abs))
            + (0.55 * flips)
            + (0.15 * speed_mean)
            + (4.0 * float(profile_mismatch_count))
            + (500.0 if loss else 0.0)
            + (150.0 if insufficient_samples else 0.0)
        )
    elif score_mode == "static_settle":
        total = (
            (3.0 * pan_rmse)
            + (3.0 * tilt_rmse)
            + (2.2 * statistics.fmean(pan_abs) if pan_abs else 0.0)
            + (2.2 * statistics.fmean(tilt_abs) if tilt_abs else 0.0)
            + (1.4 * _p95(pan_abs))
            + (1.4 * _p95(tilt_abs))
            + (0.75 * speed_mean)
            + (0.80 * flips)
            + (4.0 * float(profile_mismatch_count))
            + (500.0 if loss else 0.0)
            + (200.0 if insufficient_samples else 0.0)
        )
    elif score_mode == "static_hold":
        total = (
            (2.5 * pan_rmse)
            + (2.5 * tilt_rmse)
            + (1.5 * statistics.fmean(vector_abs) if vector_abs else 0.0)
            + (0.80 * speed_mean)
            + (1.20 * flips)
            + (4.0 * float(profile_mismatch_count))
            + (500.0 if loss else 0.0)
            + (200.0 if insufficient_samples else 0.0)
        )
    else:
        total = (
            (3.5 * pan_rmse)
            + (2.0 * tilt_rmse)
            + (2.0 * statistics.fmean(pan_abs) if pan_abs else 0.0)
            + (1.25 * statistics.fmean(tilt_abs) if tilt_abs else 0.0)
            + (1.5 * _p95(pan_abs))
            + (1.0 * _p95(tilt_abs))
            + (0.20 * speed_mean)
            + (0.30 * flips)
            + (5.0 * float(profile_mismatch_count))
            + (500.0 if loss else 0.0)
            + (250.0 if insufficient_samples else 0.0)
        )
    return TrialScore(
        total=float(total),
        pan_rmse_deg=float(pan_rmse),
        tilt_rmse_deg=float(tilt_rmse),
        pan_p95_deg=float(_p95(pan_abs)),
        tilt_p95_deg=float(_p95(tilt_abs)),
        pan_mean_abs_deg=float(statistics.fmean(pan_abs) if pan_abs else 0.0),
        tilt_mean_abs_deg=float(statistics.fmean(tilt_abs) if tilt_abs else 0.0),
        mean_mount_speed_deg_s=float(speed_mean),
        sign_flips=int(flips),
        sample_count=len(samples),
        profile_mismatch_count=int(profile_mismatch_count),
        gate_time_sec=float(gate_time_sec),
        loss=bool(loss),
    )


def _profile_status_name(value: str) -> str:
    return str(value or "").strip().upper().replace("_", " ")


def _wait_until_tracker_ready(state: SharedState, timeout_sec: float, status_label: str) -> None:
    while True:
        if _wait_for_tracker_ready(state, timeout_sec=float(timeout_sec)):
            return
        _beep()
        print(f"{status_label}: no usable track available.")
        print(_ready_diagnostics(state))
        if not _confirm("Wait and retry tracker availability?"):
            raise RuntimeError(f"{status_label}: tracker was not available.")
        time.sleep(0.5)


def _wait_until_profile_active(
    state: SharedState,
    timeout_sec: float,
    status_label: str,
    target_profile_name: str,
) -> None:
    normalized = _profile_status_name(target_profile_name)
    while True:
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            tracker, tracker_rx, status, status_rx = state.snapshot()
            now = time.monotonic()
            tracker_fresh = tracker is not None and (now - tracker_rx) <= 1.5
            status_fresh = status is not None and (now - status_rx) <= 1.5
            if not tracker_fresh or not status_fresh:
                time.sleep(0.1)
                continue
            tracker_valid = tracker.get("tracker_valid", True) is not False
            tracker_status = str(tracker.get("tracker_status") or "").upper().strip()
            tracker_mode = str((((status or {}).get("control") or {}).get("tracker_mode")) or "").upper().strip()
            tracker_profile = _profile_status_name((((status or {}).get("control") or {}).get("tracker_profile")) or "")
            if (not tracker_valid) or tracker_status in INVALID_TRACKER_STATUSES or tracker_mode in INVALID_WCS_TRACKER_MODES:
                time.sleep(0.1)
                continue
            if tracker_profile == normalized:
                return
            time.sleep(0.1)
        print(f"{status_label}: waiting for active profile {normalized} ...")
        print(_ready_diagnostics(state))
        time.sleep(0.5)


def _wait_until_tracker_disabled(state: SharedState, timeout_sec: float, status_label: str) -> None:
    while True:
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = state.snapshot()
            now = time.monotonic()
            status_fresh = status is not None and (now - status_rx) <= 1.5
            if not status_fresh:
                time.sleep(0.1)
                continue
            tracker_mode = str((((status or {}).get("control") or {}).get("tracker_mode")) or "").upper().strip()
            if (not _tracker_enabled(status or {})) or tracker_mode == "OFF":
                return
            time.sleep(0.1)
        print(f"{status_label}: waiting for simulator to turn tracker slew OFF before home...")
        print(_ready_diagnostics(state))
        time.sleep(0.5)


def _wait_until_tracker_enabled(state: SharedState, timeout_sec: float, status_label: str) -> None:
    while True:
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = state.snapshot()
            now = time.monotonic()
            status_fresh = status is not None and (now - status_rx) <= 1.5
            if not status_fresh:
                time.sleep(0.1)
                continue
            tracker_mode = str((((status or {}).get("control") or {}).get("tracker_mode")) or "").upper().strip()
            if _tracker_enabled(status or {}) and tracker_mode != "OFF":
                return
            time.sleep(0.1)
        print(f"{status_label}: waiting for simulator/UI to turn tracker slew ON ...")
        print(_ready_diagnostics(state))
        time.sleep(0.5)


class LiveProfileAutoTuner:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.config_path = Path(args.config).resolve()
        self.results_path = (
            Path(args.results).resolve()
            if args.results
            else (self.config_path.parent / f"live_{args.profile}_autotune_results.json")
        )
        self.cfg = AppConfig.load(str(self.config_path))
        self.base_cfg = deepcopy(self.cfg)
        self.state = SharedState()
        self.preset = PROFILE_PRESETS[str(args.profile).strip().lower()]
        self.tracker_listener = RawTrackerListener(self.cfg, self.state)
        self.status_listener = WcsStatusListener(
            self.cfg,
            TelemetryStructs.load_from_file(str(REPO_ROOT / "multicast_telemetry_structs.json")),
            self.state,
        )
        self.panel_hook = WcsPanelHook(self.cfg)
        self.ui_binding = UiBindingController(self.cfg)
        self.rng = random.Random(int(args.seed))
        self.best_score: Optional[TrialScore] = None
        self.best_candidate: Optional[dict[str, float]] = None
        self.results: list[dict[str, Any]] = []
        self.param_names = [spec.path for spec in self.preset.tune_specs]

    def run(self) -> int:
        backup_path = _make_backup_path(self.config_path)
        backup_path.write_text(self.config_path.read_text(encoding="utf-8"), encoding="utf-8")
        print(f"Backup saved to {backup_path}")
        self.tracker_listener.start()
        self.status_listener.start()
        self.panel_hook.start()
        try:
            baseline = AppConfig.load(str(self.config_path))
            self._prepare_profile_config(baseline)
            self._write_config(baseline)
            self._print_profile_context()
            print(f"Waiting for tracker readiness for {self.args.profile} baseline...")
            _wait_until_tracker_ready(self.state, float(self.args.ready_timeout), "baseline")
            baseline_candidate = self._candidate_from_cfg(baseline)
            baseline_score = self._run_trial(0, baseline, baseline_candidate, label="baseline")
            if baseline_score is None:
                return 3
            self.best_score = baseline_score
            self.best_candidate = dict(baseline_candidate)
            print(self._format_score("baseline", baseline_score))
            optimizer = self._build_optimizer(self.best_candidate or baseline_candidate)
            trial_index = 1
            while trial_index <= int(self.args.iterations):
                vectors = optimizer.ask()
                generation_scores: list[float] = []
                generation_vectors: list[list[float]] = []
                for member_index, vector in enumerate(vectors, start=1):
                    if trial_index > int(self.args.iterations):
                        break
                    candidate = self._vector_to_candidate(vector)
                    candidate_cfg = AppConfig.load(str(self.config_path))
                    self._apply_candidate(candidate_cfg, candidate)
                    score = self._run_trial(
                        trial_index,
                        candidate_cfg,
                        candidate,
                        label=f"trial-{trial_index}/gen-{optimizer.generation + 1}.{member_index}",
                    )
                    if score is None:
                        return 4
                    generation_scores.append(score.total)
                    generation_vectors.append(vector)
                    improved = self.best_score is None or score.total < self.best_score.total
                    print(self._format_score(f"trial-{trial_index}", score))
                    if improved:
                        self.best_score = score
                        self.best_candidate = dict(candidate)
                        print("New best candidate accepted.")
                    else:
                        print("Candidate rejected.")
                    trial_index += 1
                if generation_scores:
                    optimizer.tell(generation_vectors, generation_scores)
            if self.best_candidate is not None:
                final_cfg = AppConfig.load(str(self.config_path))
                self._apply_candidate(final_cfg, self.best_candidate)
                self._write_config(final_cfg)
                print(f"Best {self.args.profile} candidate written back to config.ini")
            self._persist_results()
            return 0
        finally:
            self.tracker_listener.stop()
            self.status_listener.stop()
            self.panel_hook.close()
            self.ui_binding.close()

    def _prepare_profile_config(self, cfg: AppConfig) -> None:
        cfg.tracking_scheduler.enabled = True
        if hasattr(cfg.tracking_scheduler, "high_speed_enabled") and self.args.profile != "dynamic_15_40":
            cfg.tracking_scheduler.high_speed_enabled = False

    def _print_profile_context(self) -> None:
        print(f"Profile: {self.args.profile} ({self.preset.status_profile_name})")
        print(f"Role: {self.preset.role_summary}")
        print(f"Scoring: {self.preset.scoring_focus}")

    def _write_config(self, cfg: AppConfig) -> None:
        cfg.save(str(self.config_path))
        self.cfg = AppConfig.load(str(self.config_path))
        self.panel_hook.reload_config(self.cfg)
        self.ui_binding.close()
        self.ui_binding = UiBindingController(self.cfg)

    def _profile_section(self, cfg: AppConfig) -> object:
        return getattr(cfg, self.preset.section_name)

    def _candidate_from_cfg(self, cfg: AppConfig) -> dict[str, float]:
        section = self._profile_section(cfg)
        return {spec.path: float(_nested_attr_get(section, spec.path)) for spec in self.preset.tune_specs}

    def _candidate_to_vector(self, candidate: dict[str, float]) -> list[float]:
        return [float(candidate[name]) for name in self.param_names]

    def _vector_to_candidate(self, vector: list[float]) -> dict[str, float]:
        candidate = {name: float(value) for name, value in zip(self.param_names, vector)}
        if "max_pan_accel_deg_s2" in candidate and "max_pan_rate_deg_s" in candidate and candidate["max_pan_accel_deg_s2"] < candidate["max_pan_rate_deg_s"]:
            candidate["max_pan_accel_deg_s2"] = candidate["max_pan_rate_deg_s"]
        return candidate

    def _apply_candidate(self, cfg: AppConfig, candidate: dict[str, float]) -> None:
        self._prepare_profile_config(cfg)
        section = self._profile_section(cfg)
        for path, value in candidate.items():
            _nested_attr_set(section, path, float(value))

    def _build_optimizer(self, center: dict[str, float]) -> BoundedCmaEs:
        lower = [float(spec.low) for spec in self.preset.tune_specs]
        upper = [float(spec.high) for spec in self.preset.tune_specs]
        sigma = [
            max(1e-6, (float(spec.high) - float(spec.low)) * float(spec.sigma_frac))
            for spec in self.preset.tune_specs
        ]
        return BoundedCmaEs(
            center=self._candidate_to_vector(center),
            sigma=sigma,
            lower=lower,
            upper=upper,
            seed=int(self.args.seed),
            population_size=int(self.args.population_size),
        )

    def _run_trial(
        self,
        trial_index: int,
        cfg: AppConfig,
        candidate: dict[str, float],
        *,
        label: str,
    ) -> Optional[TrialScore]:
        print(f"\nApplying {label} candidate.")
        self._write_config(cfg)
        if bool(self.args.auto_slew_control):
            self._set_tracker_slew(enabled=False, status_label=label)
            time.sleep(max(0.0, float(self.args.post_slew_off_delay_sec)))
        if self.preset.home_before_trial:
            self._home_with_retries(status_label=label)
        if bool(self.args.auto_slew_control):
            self._set_tracker_slew(enabled=True, status_label=label)
        print(f"{label}: waiting for active tracking and {self.preset.status_profile_name} motion...")
        _wait_until_tracker_ready(self.state, float(self.args.ready_timeout), label)
        _wait_until_profile_active(self.state, float(self.args.ready_timeout), label, self.preset.status_profile_name)
        start = time.monotonic()
        deadline = start + float(self.args.trial_duration_sec)
        samples: list[TrialSample] = []
        loss = False
        profile_mismatch_count = 0
        while time.monotonic() < deadline:
            tracker, tracker_rx, status, status_rx = self.state.snapshot()
            now = time.monotonic()
            tracker_fresh = tracker is not None and (now - tracker_rx) <= 1.5
            status_fresh = status is not None and (now - status_rx) <= 1.5
            if tracker_fresh:
                tracker_valid = tracker.get("tracker_valid", True) is not False
                tracker_status = str(tracker.get("tracker_status") or "").upper().strip()
                tracker_mode = (
                    str((((status or {}).get("control") or {}).get("tracker_mode")) or "").upper().strip()
                    if status_fresh
                    else "UNKNOWN"
                )
                if (not tracker_valid) or tracker_status in INVALID_TRACKER_STATUSES or (
                    status_fresh and tracker_mode in INVALID_WCS_TRACKER_MODES
                ):
                    loss = True
                    break
                pan_error_raw = tracker.get("tracker_pan_offset_deg")
                tilt_error_raw = tracker.get("tracker_tilt_offset_deg")
                if pan_error_raw is None or tilt_error_raw is None:
                    time.sleep(max(0.01, float(self.args.sample_period_sec)))
                    continue
                tracker_profile = (
                    _profile_status_name((((status or {}).get("control") or {}).get("tracker_profile")) or "")
                    if status_fresh
                    else ""
                )
                if tracker_profile != self.preset.status_profile_name:
                    profile_mismatch_count += 1
                    time.sleep(max(0.01, float(self.args.sample_period_sec)))
                    continue
                samples.append(
                    TrialSample(
                        t_rel_sec=float(now - start),
                        pan_error_deg=float(pan_error_raw),
                        tilt_error_deg=float(tilt_error_raw),
                        pan_velocity_deg_s=_axis_velocity_deg_s(status or {}, "PAN"),
                        tilt_velocity_deg_s=_axis_velocity_deg_s(status or {}, "TILT"),
                        tracker_mode=tracker_mode,
                        tracker_profile=tracker_profile,
                    )
                )
            time.sleep(max(0.01, float(self.args.sample_period_sec)))
        if loss:
            _beep()
            print(f"{label}: target lost, trial aborted.")
            if not _confirm("Reacquire target and continue autotuning?"):
                return None
        score = _score_samples_for_mode(self.preset.score_mode, samples, loss=loss, profile_mismatch_count=profile_mismatch_count)
        self.results.append(
            {
                "trial_index": int(trial_index),
                "label": label,
                "loss": bool(loss),
                "score": score.__dict__,
                "candidate": dict(candidate),
                "timestamp_ms": _now_ms(),
                "profile": self.args.profile,
                "role_summary": self.preset.role_summary,
            }
        )
        return score

    def home_mount_zero_zero(self) -> None:
        target_pan = float(self.args.home_target_pan_deg)
        target_tilt = float(self.args.home_target_tilt_deg)
        last_pan_actual: Optional[float] = None
        last_tilt_actual: Optional[float] = None
        if bool(self.args.require_slew_off_before_home):
            _wait_until_tracker_disabled(self.state, float(self.args.ready_timeout), "home")
        if self._effective_home_command_source() == "panel":
            print(f"Homing mount via panel PARK toward {target_pan:.3f},{target_tilt:.3f} ...")
            try:
                self.panel_hook.pulse_park()
            except Exception as exc:
                raise RuntimeError(f"Failed to issue PARK through WCS panel transport: {exc}") from exc
        else:
            print(
                f"Waiting for simulator-driven home near {target_pan:.3f},{target_tilt:.3f} "
                f"(tolerance {float(self.args.home_tolerance_deg):.3f} deg) ..."
            )
        deadline = time.monotonic() + max(5.0, float(self.args.home_timeout))
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
            if status is None or (time.monotonic() - status_rx) > 1.5:
                time.sleep(0.1)
                continue
            pan_actual = _axis_actual_deg(status, "PAN")
            tilt_actual = _axis_actual_deg(status, "TILT")
            last_pan_actual = pan_actual
            last_tilt_actual = tilt_actual
            pan_moving = bool((((status.get("axes") or {}).get("pan")) or {}).get("moving", False))
            tilt_moving = bool((((status.get("axes") or {}).get("tilt")) or {}).get("moving", False))
            if (
                pan_actual is not None
                and tilt_actual is not None
                and abs(float(pan_actual) - target_pan) <= float(self.args.home_tolerance_deg)
                and abs(float(tilt_actual) - target_tilt) <= float(self.args.home_tolerance_deg)
                and not pan_moving
                and not tilt_moving
            ):
                print("Mount homed.")
                return
            time.sleep(0.1)
        raise RuntimeError(
            "Home wait timed out on WCS status feedback. "
            f"Last actual pan={last_pan_actual!r} tilt={last_tilt_actual!r}; "
            f"target pan={target_pan:.3f} tilt={target_tilt:.3f}; "
            f"tolerance={float(self.args.home_tolerance_deg):.3f}. "
            "Increase --home-tolerance-deg or set --home-target-pan-deg/--home-target-tilt-deg for the development mount offset."
        )

    def _home_with_retries(self, *, status_label: str) -> None:
        attempts = max(1, int(self.args.home_retry_count))
        last_error: Optional[Exception] = None
        for attempt in range(1, attempts + 1):
            try:
                if attempt > 1:
                    print(f"{status_label}: retrying home ({attempt}/{attempts}) ...")
                    time.sleep(max(0.0, float(self.args.home_retry_delay_sec)))
                self.home_mount_zero_zero()
                return
            except RuntimeError as exc:
                last_error = exc
                if attempt >= attempts:
                    raise
                print(f"{status_label}: home attempt failed: {exc}")
        if last_error is not None:
            raise last_error

    def _set_tracker_slew(self, *, enabled: bool, status_label: str) -> None:
        desired = bool(enabled)
        _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
        status_fresh = status is not None and (time.monotonic() - status_rx) <= 1.5
        current = _tracker_enabled(status or {}) if status_fresh else None
        if current is desired:
            return
        print(f"{status_label}: toggling tracker slew {'ON' if desired else 'OFF'} via UI binding ...")
        self.ui_binding.pulse_tracker_slew_toggle(hold_sec=float(self.args.slew_toggle_pulse_sec))
        deadline = time.monotonic() + max(0.1, float(self.args.ready_timeout))
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
            status_fresh = status is not None and (time.monotonic() - status_rx) <= 1.5
            if status_fresh and _tracker_enabled(status or {}) is desired:
                return
            time.sleep(0.1)
        raise RuntimeError(f"{status_label}: tracker slew did not toggle to {'ON' if desired else 'OFF'} in time.")

    def _effective_home_command_source(self) -> str:
        mode = str(self.args.home_command_source).strip().lower()
        if mode in {"panel", "external"}:
            return mode
        return "panel" if self.preset.home_before_trial else "external"

    def _persist_results(self) -> None:
        self.results_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "config_path": str(self.config_path),
            "profile": self.args.profile,
            "search_method": "cma_es",
            "role_summary": self.preset.role_summary,
            "scoring_focus": self.preset.scoring_focus,
            "best_score": None if self.best_score is None else self.best_score.__dict__,
            "best_candidate": self.best_candidate,
            "results": self.results,
        }
        self.results_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"Results saved to {self.results_path}")

    @staticmethod
    def _format_score(label: str, score: TrialScore) -> str:
        return (
            f"{label}: total={score.total:.4f} pan_rmse={score.pan_rmse_deg:.4f} "
            f"tilt_rmse={score.tilt_rmse_deg:.4f} pan_p95={score.pan_p95_deg:.4f} "
            f"tilt_p95={score.tilt_p95_deg:.4f} mean_speed={score.mean_mount_speed_deg_s:.4f} "
            f"sign_flips={score.sign_flips} samples={score.sample_count} "
            f"profile_mismatch={score.profile_mismatch_count} gate_time={score.gate_time_sec:.3f} loss={score.loss}"
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="External live profile autotuner for WCS scheduled tracking profiles. Scores only samples "
        "collected while the requested scheduled profile is actually active."
    )
    parser.add_argument("--config", default="config.ini", help="Path to config.ini")
    parser.add_argument("--profile", choices=sorted(PROFILE_PRESETS.keys()), default="dynamic_0_7")
    parser.add_argument("--iterations", type=int, default=20, help="Number of Monte Carlo live trials after baseline")
    parser.add_argument("--population-size", type=int, default=6, help="CMA-ES population size per generation")
    parser.add_argument("--trial-duration-sec", type=float, default=12.0, help="Timed data capture window per trial")
    parser.add_argument("--sample-period-sec", type=float, default=0.05, help="Sampling period while scoring a trial")
    parser.add_argument("--ready-timeout", type=float, default=10.0, help="Max seconds to wait for tracker/status readiness")
    parser.add_argument("--home-timeout", type=float, default=20.0, help="Max seconds to wait for home completion")
    parser.add_argument("--home-tolerance-deg", type=float, default=0.50, help="Home success tolerance")
    parser.add_argument("--home-target-pan-deg", type=float, default=0.0, help="Expected pan home angle for development mount")
    parser.add_argument("--home-target-tilt-deg", type=float, default=0.0, help="Expected tilt home angle for development mount")
    parser.add_argument(
        "--home-command-source",
        choices=("auto", "external", "panel"),
        default="auto",
        help="Which existing UI binding to use for home. `auto` uses panel PARK for static profiles.",
    )
    parser.add_argument(
        "--require-slew-off-before-home",
        action="store_true",
        help="Wait for tracker slew OFF before declaring/monitoring the home phase.",
    )
    parser.add_argument(
        "--auto-slew-control",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Automatically toggle tracker slew OFF before home and ON before tracking using the existing UI binding.",
    )
    parser.add_argument(
        "--post-slew-off-delay-sec",
        type=float,
        default=1.0,
        help="Delay after slew OFF before issuing the home command.",
    )
    parser.add_argument(
        "--slew-toggle-pulse-sec",
        type=float,
        default=0.10,
        help="Pulse width for the existing tracker slew toggle UI binding.",
    )
    parser.add_argument(
        "--home-retry-count",
        type=int,
        default=3,
        help="How many times to retry the home command before failing the trial.",
    )
    parser.add_argument(
        "--home-retry-delay-sec",
        type=float,
        default=1.0,
        help="Delay before retrying a failed home command.",
    )
    parser.add_argument(
        "--require-tracker-lock-before-trial",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Optionally wait for tracker valid lock before scoring a trial.",
    )
    parser.add_argument(
        "--require-tracker-unlock-before-home",
        action="store_true",
        help="Optionally wait for tracker unlock/loss before declaring the home phase.",
    )
    parser.add_argument("--results", default="", help="Optional JSON results path")
    parser.add_argument("--seed", type=int, default=11, help="Random seed for reproducible candidate sampling")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    tuner = LiveProfileAutoTuner(args)
    return tuner.run()


if __name__ == "__main__":
    raise SystemExit(main())
