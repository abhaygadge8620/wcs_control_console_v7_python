from __future__ import annotations

"""
Safe staged live autotuner for WCS scheduled tracking profiles.

Design goals
------------
1. Minimal operator input: choose a scenario; the tool uses existing UI bindings for tracker slew ON/OFF and PARK/HOME.
2. Scenario-driven tuning: every profile/scenario has its own gate, axis rule, abort policy, score and parameter set.
3. Safe live operation: hard aborts, config rollback, baseline comparison, repeat validation and bounded search.
4. Multiple algorithms: sweep, coordinate descent, random, bounded CMA-ES and optional Optuna TPE.

Place this file in the repository `tools/` directory and run from the WCS control-console root.
Example:
    python tools/live_profile_autotuner_compliant.py --config config.ini --scenario dynamic_0_7_pan_2dps --algorithm coordinate
"""

import argparse
from copy import deepcopy
from dataclasses import asdict, dataclass, field
import itertools
import json
import math
import random
import socket
import statistics
import struct
import sys
import time
from pathlib import Path
from typing import Any, Callable, Iterable, Optional

import numpy as np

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


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class TuneSpec:
    """One tunable config value.

    path is a dotted path rooted at AppConfig, e.g.
      tracking_profile_dynamic_0_7.kp_pan
      tracking_trajectory.command_period_sec
    """

    path: str
    low: float
    high: float
    sigma_frac: float = 0.08
    sweep_values: tuple[float, ...] = ()


@dataclass(frozen=True)
class FrozenSpec:
    path: str
    value: float | bool | str


@dataclass(frozen=True)
class GateSpec:
    min_vector_error_deg: float = 0.0
    max_vector_error_deg: float = 999.0
    max_abs_pan_error_deg: float = 999.0
    max_abs_tilt_error_deg: float = 999.0
    min_vector_rate_deg_s: float = 0.0
    max_vector_rate_deg_s: float = 999.0
    require_profile_active: bool = True
    require_tracker_enabled: bool = True
    require_pan_participates: Optional[bool] = None
    require_tilt_participates: Optional[bool] = None
    require_pan_scale_min: Optional[float] = None
    require_tilt_scale_max: Optional[float] = None
    require_static_target: bool = False
    require_start_near_center: bool = False


@dataclass(frozen=True)
class AbortSpec:
    max_abs_pan_error_deg: float = 10.0
    max_abs_tilt_error_deg: float = 5.0
    max_vector_error_deg: float = 12.0
    saturation_max_duration_sec: float = 0.50
    cap_hit_max_fraction: float = 0.70
    max_sign_flips_per_trial: int = 8
    abort_on_wrong_axis_participation: bool = False
    abort_on_profile_mismatch: bool = False
    abort_on_stale_inputs: bool = True
    abort_on_loss: bool = True


@dataclass(frozen=True)
class Scenario:
    name: str
    profile_key: str
    section_name: str
    status_profile_name: str
    role_summary: str
    score_mode: str
    axis_mode: str  # pan_only, tilt_only, combined, hold, static
    gate: GateSpec
    abort: AbortSpec
    tune_specs: tuple[TuneSpec, ...]
    freeze_specs: tuple[FrozenSpec, ...] = ()
    home_before_trial: bool = False
    trial_duration_sec: float = 12.0
    sample_period_sec: float = 0.05
    expected_rate_min_deg_s: float = 0.0
    expected_rate_max_deg_s: float = 999.0
    repeat_best: int = 2
    description: str = ""


@dataclass
class TrialSample:
    t_rel_sec: float
    raw_pan_error_deg: float
    raw_tilt_error_deg: float
    vector_error_deg: float
    vector_rate_deg_s: float
    vector_accel_deg_s2: float

    actual_pan_deg: float
    actual_tilt_deg: float
    actual_pan_rate_deg_s: float
    actual_tilt_rate_deg_s: float

    command_pan_deg: float
    command_tilt_deg: float
    command_pan_velocity_deg_s: float
    command_tilt_velocity_deg_s: float

    following_error_pan_deg: float
    following_error_tilt_deg: float

    saturation: bool
    saturation_flags: str

    tracking_mode: str
    active_profile: str

    pan_participates: bool
    tilt_participates: bool
    pan_scale: float
    tilt_scale: float

    stale_tracker_input: bool
    stale_mount_feedback: bool
    tracker_valid: bool


@dataclass
class TrialScore:
    total: float
    pan_rmse_deg: float
    tilt_rmse_deg: float
    pan_p95_deg: float
    tilt_p95_deg: float
    pan_mean_abs_deg: float
    tilt_mean_abs_deg: float
    vector_mean_abs_deg: float
    vector_p95_deg: float
    mean_mount_speed_deg_s: float
    sign_flips: int
    saturation_count: int
    cap_hit_count: int
    profile_mismatch_count: int
    abort_reason: str
    sample_count: int
    gate_time_sec: float
    loss: bool = False


class TrialDiscardedError(RuntimeError):
    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = str(reason)


# ---------------------------------------------------------------------------
# Utility helpers
# ---------------------------------------------------------------------------


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


def _as_float(value: Any, default: float = 0.0) -> float:
    try:
        if value is None:
            return float(default)
        return float(value)
    except Exception:
        return float(default)


def _as_bool(value: Any, default: bool = False) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return default
    if isinstance(value, (int, float)):
        return bool(value)
    return str(value).strip().lower() in {"1", "true", "yes", "y", "on"}


def _profile_status_name(value: str) -> str:
    return str(value or "").strip().upper().replace("_", " ")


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


def _deep_get(mapping: dict[str, Any], dotted: str, default: Any = None) -> Any:
    cur: Any = mapping
    for part in dotted.split("."):
        if not isinstance(cur, dict):
            return default
        if part not in cur:
            return default
        cur = cur.get(part)
    return cur


def _first_present(mapping: dict[str, Any], paths: Iterable[str], default: Any = None) -> Any:
    for path in paths:
        value = _deep_get(mapping, path, None)
        if value is not None:
            return value
    return default


def _axis_velocity_deg_s(status: dict[str, Any], axis: str) -> float:
    a = axis.lower()
    return _as_float(
        _first_present(
            status,
            [
                f"axes.{a}.velocity_deg_s",
                f"axes.{a}.rate_deg_s",
                f"axes.{a}.speed_deg_s",
                f"axes.{a}.speed_feedback_deg_s",
                f"feedback_state.{a}.speed_feedback_deg_s",
                f"drive_state.feedback_state.{a}.speed_feedback_deg_s",
            ],
            0.0,
        )
    )


def _axis_command_deg(status: dict[str, Any], axis: str) -> float:
    a = axis.lower()
    return _as_float(
        _first_present(
            status,
            [
                f"tracking.{a}.command_position_deg",
                f"tracking.{a}.command_deg",
                f"control.{a}_cmd_deg",
                f"axes.{a}.target_deg",
                f"drive_state.{a}.target_deg",
            ],
            0.0,
        )
    )


def _axis_command_velocity_deg_s(status: dict[str, Any], axis: str) -> float:
    a = axis.lower()
    return _as_float(
        _first_present(
            status,
            [
                f"tracking.{a}.command_velocity_deg_s",
                f"tracking.{a}.commanded_velocity_deg_s",
                f"drive_state.{a}.velocity",
                f"axes.{a}.command_velocity_deg_s",
            ],
            0.0,
        )
    )


def _axis_following_error_deg(status: dict[str, Any], axis: str) -> float:
    a = axis.lower()
    return _as_float(
        _first_present(
            status,
            [
                f"tracking.{a}.following_error_deg",
                f"axes.{a}.following_error_deg",
            ],
            0.0,
        )
    )


def _tracker_enabled(status: dict[str, Any]) -> bool:
    return _as_bool(_first_present(status, ["control.tracker_enabled", "tracker_enabled"], False))


def _tracker_mode(status: dict[str, Any]) -> str:
    return str(_first_present(status, ["control.tracker_mode", "tracking.tracking_mode"], "")).upper().strip()


def _tracker_slew_state_matches(status: dict[str, Any], desired_enabled: bool) -> bool:
    enabled = _tracker_enabled(status)
    mode = _tracker_mode(status)
    if desired_enabled:
        return bool(enabled and mode in {"WAITING", "HOLDING", "TRACKING", "BLOCKED"})
    return bool((not enabled) and mode == "OFF")


def _tracker_locked(tracker: dict[str, Any]) -> bool:
    valid = tracker.get("tracker_valid", True) is not False
    status = str(tracker.get("tracker_status") or "").upper().strip()
    return bool(valid and status not in INVALID_TRACKER_STATUSES)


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


def _rms(values: list[float]) -> float:
    if not values:
        return 0.0
    return math.sqrt(sum(float(v) * float(v) for v in values) / len(values))


def _mean_or(values: list[float], default: float = 0.0) -> float:
    if not values:
        return float(default)
    return float(statistics.fmean(values))


# ---------------------------------------------------------------------------
# UI binding: existing slew on/off toggle and panel PARK/HOME are reused.
# ---------------------------------------------------------------------------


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


# ---------------------------------------------------------------------------
# Optimisers
# ---------------------------------------------------------------------------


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
        self.cmu = float(min(1 - self.c1, 2 * ((self.mueff - 2 + (1 / self.mueff)) / (((self.dim + 2) ** 2) + self.mueff))))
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
        self._last_y: list[np.ndarray] = []
        candidates: list[list[float]] = []
        for _ in range(self.population_size):
            z = self.rng.standard_normal(self.dim)
            y = self.B @ (self.D * z)
            x = np.clip(self.mean + (self.sigma * y), self.lower, self.upper)
            y_clipped = (x - self.mean) / max(self.sigma, 1e-12)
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
        self.C = ((1 - self.c1 - self.cmu + delta_hsig) * self.C) + self.c1 * np.outer(self.pc, self.pc) + self.cmu * rank_mu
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


# ---------------------------------------------------------------------------
# Scenario catalogue
# ---------------------------------------------------------------------------


COMMON_DYNAMIC_FREEZE = (
    FrozenSpec("tracking_trajectory.command_period_sec", 0.12),
    FrozenSpec("tracking_scheduler.enabled", True),
    FrozenSpec("tracking_scheduler.high_speed_enabled", False),
    FrozenSpec("tracking_profile_dynamic_0_7.closing_ff_rate_scale", 0.0),
    FrozenSpec("tracking_profile_dynamic_0_7.reversal_ff_rate_scale", 0.0),
)

PROFILE_ORDER = {
    "static_hold": 0,
    "static_settle": 1,
    "static_acquire": 2,
    "reversal_curved": 3,
    "dynamic_0_7": 4,
    "dynamic_7_15": 5,
    "dynamic_15_40": 6,
}

SCENARIOS: dict[str, Scenario] = {
    "static_hold_centered": Scenario(
        name="static_hold_centered",
        profile_key="static_hold",
        section_name="tracking_profile_static_hold",
        status_profile_name="STATIC HOLD",
        role_summary="Centred static hold. Suppress chatter and creep.",
        score_mode="static_hold",
        axis_mode="hold",
        gate=GateSpec(max_vector_error_deg=0.10, require_profile_active=True),
        abort=AbortSpec(max_abs_pan_error_deg=2.0, max_abs_tilt_error_deg=2.0, abort_on_profile_mismatch=False),
        tune_specs=(
            TuneSpec("tracking_profile_static_hold.alpha_pan", 0.20, 0.90),
            TuneSpec("tracking_profile_static_hold.beta_pan", 0.04, 0.40),
            TuneSpec("tracking_profile_static_hold.gamma_pan", 0.001, 0.120),
            TuneSpec("tracking_profile_static_hold.alpha_tilt", 0.20, 0.90),
            TuneSpec("tracking_profile_static_hold.beta_tilt", 0.04, 0.40),
            TuneSpec("tracking_profile_static_hold.gamma_tilt", 0.001, 0.120),
            TuneSpec("tracking_profile_static_hold.measurement_jump_reject_deg", 2.0, 10.0),
        ),
        home_before_trial=False,
        trial_duration_sec=8.0,
        description="Target should already be centred and static.",
    ),
    "static_settle_pan_pos": Scenario(
        name="static_settle_pan_pos",
        profile_key="static_settle",
        section_name="tracking_profile_static_settle",
        status_profile_name="STATIC SETTLE",
        role_summary="Small positive PAN static settle.",
        score_mode="static_settle",
        axis_mode="pan_only",
        gate=GateSpec(min_vector_error_deg=0.20, max_vector_error_deg=1.50, max_abs_tilt_error_deg=0.25, require_pan_participates=True, require_tilt_participates=False),
        abort=AbortSpec(max_abs_pan_error_deg=3.0, max_abs_tilt_error_deg=1.5, abort_on_wrong_axis_participation=True),
        tune_specs=(
            TuneSpec("tracking_profile_static_settle.kp_pan", 0.20, 0.90),
            TuneSpec("tracking_profile_static_settle.kd_pan", 0.50, 1.50),
            TuneSpec("tracking_profile_static_settle.max_pan_rate_deg_s", 1.0, 5.0),
            TuneSpec("tracking_profile_static_settle.max_pan_accel_deg_s2", 4.0, 18.0),
        ),
        trial_duration_sec=8.0,
    ),
    "static_settle_tilt_pos": Scenario(
        name="static_settle_tilt_pos",
        profile_key="static_settle",
        section_name="tracking_profile_static_settle",
        status_profile_name="STATIC SETTLE",
        role_summary="Small TILT static settle.",
        score_mode="static_settle",
        axis_mode="tilt_only",
        gate=GateSpec(min_vector_error_deg=0.20, max_vector_error_deg=1.50, max_abs_pan_error_deg=0.25, require_pan_participates=False, require_tilt_participates=True),
        abort=AbortSpec(max_abs_pan_error_deg=1.5, max_abs_tilt_error_deg=3.0, abort_on_wrong_axis_participation=True),
        tune_specs=(
            TuneSpec("tracking_profile_static_settle.kp_tilt", 0.20, 0.90),
            TuneSpec("tracking_profile_static_settle.kd_tilt", 0.50, 1.50),
            TuneSpec("tracking_profile_static_settle.max_tilt_rate_deg_s", 1.0, 4.0),
            TuneSpec("tracking_profile_static_settle.max_tilt_accel_deg_s2", 4.0, 15.0),
        ),
        trial_duration_sec=8.0,
    ),
    "static_acquire_pan_pos": Scenario(
        name="static_acquire_pan_pos",
        profile_key="static_acquire",
        section_name="tracking_profile_static_acquire",
        status_profile_name="STATIC ACQUIRE",
        role_summary="Medium PAN static acquire from 3-4 deg.",
        score_mode="static_acquire",
        axis_mode="pan_only",
        gate=GateSpec(min_vector_error_deg=3.0, max_vector_error_deg=4.5, max_abs_tilt_error_deg=0.35, require_pan_participates=True, require_tilt_participates=False),
        abort=AbortSpec(max_abs_pan_error_deg=7.0, max_abs_tilt_error_deg=2.0, abort_on_wrong_axis_participation=True),
        tune_specs=(
            TuneSpec("tracking_profile_static_acquire.kp_pan", 0.25, 0.65),
            TuneSpec("tracking_profile_static_acquire.kd_pan", 1.00, 1.80),
            TuneSpec("tracking_profile_static_acquire.max_pan_rate_deg_s", 3.0, 6.0),
            TuneSpec("tracking_profile_static_acquire.max_pan_accel_deg_s2", 8.0, 20.0),
            TuneSpec("tracking_profile_static_acquire.max_pan_jerk_deg_s3", 10.0, 30.0),
        ),
        trial_duration_sec=10.0,
    ),
    "static_acquire_tilt_pos": Scenario(
        name="static_acquire_tilt_pos",
        profile_key="static_acquire",
        section_name="tracking_profile_static_acquire",
        status_profile_name="STATIC ACQUIRE",
        role_summary="Medium TILT static acquire from 3-4 deg.",
        score_mode="static_acquire",
        axis_mode="tilt_only",
        gate=GateSpec(min_vector_error_deg=3.0, max_vector_error_deg=4.5, max_abs_pan_error_deg=0.35, require_pan_participates=False, require_tilt_participates=True),
        abort=AbortSpec(max_abs_pan_error_deg=2.0, max_abs_tilt_error_deg=7.0, abort_on_wrong_axis_participation=True),
        tune_specs=(
            TuneSpec("tracking_profile_static_acquire.kp_tilt", 0.30, 0.70),
            TuneSpec("tracking_profile_static_acquire.kd_tilt", 1.00, 1.80),
            TuneSpec("tracking_profile_static_acquire.max_tilt_rate_deg_s", 2.0, 5.0),
            TuneSpec("tracking_profile_static_acquire.max_tilt_accel_deg_s2", 6.0, 14.0),
            TuneSpec("tracking_profile_static_acquire.max_tilt_jerk_deg_s3", 8.0, 20.0),
        ),
        trial_duration_sec=10.0,
    ),
    "static_acquire_diagonal": Scenario(
        name="static_acquire_diagonal",
        profile_key="static_acquire",
        section_name="tracking_profile_static_acquire",
        status_profile_name="STATIC ACQUIRE",
        role_summary="Combined diagonal static acquire.",
        score_mode="static_acquire_combined",
        axis_mode="combined",
        gate=GateSpec(min_vector_error_deg=4.0, max_vector_error_deg=6.0, require_pan_participates=True, require_tilt_participates=True),
        abort=AbortSpec(max_abs_pan_error_deg=7.0, max_abs_tilt_error_deg=7.0),
        tune_specs=(
            TuneSpec("tracking_profile_static_acquire.max_vector_rate_deg_s", 3.0, 6.0),
            TuneSpec("tracking_profile_static_acquire.max_vector_accel_deg_s2", 8.0, 20.0),
            TuneSpec("tracking_profile_static_acquire.max_vector_jerk_deg_s3", 10.0, 30.0),
        ),
        trial_duration_sec=12.0,
    ),
    "dynamic_0_7_pan_1dps": Scenario(
        name="dynamic_0_7_pan_1dps",
        profile_key="dynamic_0_7",
        section_name="tracking_profile_dynamic_0_7",
        status_profile_name="DYNAMIC 0 7",
        role_summary="PAN-only 1 deg/s dynamic tracking.",
        score_mode="dynamic_pan",
        axis_mode="pan_only",
        gate=GateSpec(max_abs_pan_error_deg=1.0, max_abs_tilt_error_deg=0.25, min_vector_rate_deg_s=0.5, max_vector_rate_deg_s=1.8, require_pan_participates=True, require_tilt_participates=False, require_pan_scale_min=0.95, require_tilt_scale_max=0.05, require_start_near_center=True),
        abort=AbortSpec(max_abs_pan_error_deg=8.0, max_abs_tilt_error_deg=3.0, abort_on_wrong_axis_participation=True),
        freeze_specs=COMMON_DYNAMIC_FREEZE,
        tune_specs=(
            TuneSpec("tracking_profile_dynamic_0_7.kp_pan", 0.45, 0.75),
            TuneSpec("tracking_profile_dynamic_0_7.kd_pan", 1.20, 1.80),
            TuneSpec("tracking_profile_dynamic_0_7.ff_rate_scale_pan", 0.20, 0.45),
            TuneSpec("tracking_profile_dynamic_0_7.max_pan_rate_deg_s", 5.0, 8.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_pan_accel_deg_s2", 14.0, 24.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_pan_jerk_deg_s3", 18.0, 35.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_following_error_deg", 0.8, 1.5),
        ),
        trial_duration_sec=10.0,
        expected_rate_min_deg_s=0.5,
        expected_rate_max_deg_s=1.8,
    ),
    "dynamic_0_7_pan_2dps": Scenario(
        name="dynamic_0_7_pan_2dps",
        profile_key="dynamic_0_7",
        section_name="tracking_profile_dynamic_0_7",
        status_profile_name="DYNAMIC 0 7",
        role_summary="PAN-only 2 deg/s dynamic tracking.",
        score_mode="dynamic_pan",
        axis_mode="pan_only",
        gate=GateSpec(max_abs_pan_error_deg=1.0, max_abs_tilt_error_deg=0.25, min_vector_rate_deg_s=1.4, max_vector_rate_deg_s=3.0, require_pan_participates=True, require_tilt_participates=False, require_pan_scale_min=0.95, require_tilt_scale_max=0.05, require_start_near_center=True),
        abort=AbortSpec(max_abs_pan_error_deg=10.0, max_abs_tilt_error_deg=3.0, abort_on_wrong_axis_participation=True),
        freeze_specs=COMMON_DYNAMIC_FREEZE,
        tune_specs=(
            TuneSpec("tracking_profile_dynamic_0_7.kp_pan", 0.50, 0.80),
            TuneSpec("tracking_profile_dynamic_0_7.kd_pan", 1.20, 1.80),
            TuneSpec("tracking_profile_dynamic_0_7.ff_rate_scale_pan", 0.20, 0.50),
            TuneSpec("tracking_profile_dynamic_0_7.max_pan_rate_deg_s", 6.0, 10.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_pan_accel_deg_s2", 18.0, 32.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_pan_jerk_deg_s3", 25.0, 50.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_following_error_deg", 1.0, 2.2),
        ),
        trial_duration_sec=10.0,
        expected_rate_min_deg_s=1.4,
        expected_rate_max_deg_s=3.0,
    ),
    "dynamic_0_7_weak_tilt_2dps": Scenario(
        name="dynamic_0_7_weak_tilt_2dps",
        profile_key="dynamic_0_7",
        section_name="tracking_profile_dynamic_0_7",
        status_profile_name="DYNAMIC 0 7",
        role_summary="Reintroduce weak TILT while PAN tracks 2 deg/s.",
        score_mode="dynamic_combined",
        axis_mode="combined",
        gate=GateSpec(max_abs_pan_error_deg=1.5, max_abs_tilt_error_deg=0.8, min_vector_rate_deg_s=1.4, max_vector_rate_deg_s=3.0, require_pan_participates=True, require_start_near_center=True),
        abort=AbortSpec(max_abs_pan_error_deg=10.0, max_abs_tilt_error_deg=5.0),
        freeze_specs=COMMON_DYNAMIC_FREEZE,
        tune_specs=(
            TuneSpec("tracking_profile_dynamic_0_7.kp_tilt", 0.00, 0.20),
            TuneSpec("tracking_profile_dynamic_0_7.kd_tilt", 0.80, 1.50),
            TuneSpec("tracking_profile_dynamic_0_7.max_tilt_rate_deg_s", 0.0, 1.5),
            TuneSpec("tracking_profile_dynamic_0_7.max_tilt_accel_deg_s2", 0.0, 4.0),
            TuneSpec("tracking_profile_dynamic_0_7.max_tilt_jerk_deg_s3", 0.0, 8.0),
        ),
        trial_duration_sec=10.0,
    ),
    "reversal_curved_slow": Scenario(
        name="reversal_curved_slow",
        profile_key="reversal_curved",
        section_name="tracking_profile_reversal_curved",
        status_profile_name="REVERSAL CURVED",
        role_summary="Slow figure-8 / reversal recovery profile.",
        score_mode="reversal",
        axis_mode="combined",
        gate=GateSpec(max_abs_pan_error_deg=2.0, max_abs_tilt_error_deg=2.0, min_vector_rate_deg_s=0.75, max_vector_rate_deg_s=8.0, require_profile_active=True),
        abort=AbortSpec(max_abs_pan_error_deg=10.0, max_abs_tilt_error_deg=6.0),
        freeze_specs=(FrozenSpec("tracking_scheduler.enabled", True), FrozenSpec("tracking_scheduler.high_speed_enabled", False)),
        tune_specs=(
            TuneSpec("tracking_profile_reversal_curved.kd_pan", 0.08, 0.25),
            TuneSpec("tracking_profile_reversal_curved.kd_tilt", 0.08, 0.25),
            TuneSpec("tracking_profile_reversal_curved.closing_ff_rate_scale", 0.10, 0.50),
            TuneSpec("tracking_profile_reversal_curved.reversal_ff_rate_scale", 0.00, 0.35),
            TuneSpec("tracking_profile_reversal_curved.max_pan_accel_deg_s2", 18.0, 35.0),
            TuneSpec("tracking_profile_reversal_curved.max_pan_jerk_deg_s3", 25.0, 60.0),
        ),
        trial_duration_sec=14.0,
    ),
}


# ---------------------------------------------------------------------------
# Scoring
# ---------------------------------------------------------------------------


def _score_samples_for_scenario(scenario: Scenario, samples: list[TrialSample], loss: bool, profile_mismatch_count: int, abort_reason: str, max_following_error_deg: float) -> TrialScore:
    pan = [s.raw_pan_error_deg for s in samples]
    tilt = [s.raw_tilt_error_deg for s in samples]
    pan_abs = [abs(v) for v in pan]
    tilt_abs = [abs(v) for v in tilt]
    vector_abs = [s.vector_error_deg for s in samples]
    speed_sum = [abs(s.actual_pan_rate_deg_s) + abs(s.actual_tilt_rate_deg_s) for s in samples]
    sign_flips = _sign_flips(pan) + _sign_flips(tilt)
    saturation_count = sum(1 for s in samples if s.saturation)
    cap_hit_count = sum(1 for s in samples if abs(s.following_error_pan_deg) >= 0.95 * max(0.01, max_following_error_deg))
    insufficient = len(samples) < 30
    gate_time = -1.0
    for s in samples:
        if s.vector_error_deg <= 0.5:
            gate_time = s.t_rel_sec
            break
    pan_rmse = _rms(pan)
    tilt_rmse = _rms(tilt)
    vector_mean = _mean_or(vector_abs, 0.0)
    vector_p95 = _p95(vector_abs)
    mean_speed = _mean_or(speed_sum, 0.0)

    if samples:
        n = len(pan_abs)
        split = max(1, n // 2)
        first_half = _mean_or(pan_abs[:split], 0.0)
        second_half = _mean_or(pan_abs[split:], first_half)
        lag_growth = max(0.0, second_half - first_half)
    else:
        lag_growth = 99.0

    base_penalty = 500.0 if loss else 0.0
    base_penalty += 800.0 if abort_reason else 0.0
    base_penalty += 200.0 if insufficient else 0.0
    base_penalty += 5.0 * profile_mismatch_count

    if scenario.score_mode == "static_hold":
        total = (
            base_penalty
            + 5.0 * vector_mean
            + 4.0 * vector_p95
            + 10.0 * mean_speed
            + 2.0 * sign_flips
            + 20.0 * saturation_count
        )
    elif scenario.score_mode == "static_settle":
        failed_hold_penalty = 25.0 if gate_time < 0 else 0.0
        total = (
            base_penalty
            + 4.0 * (gate_time if gate_time >= 0 else scenario.trial_duration_sec)
            + 4.0 * vector_mean
            + 3.0 * vector_p95
            + 2.0 * sign_flips
            + 1.0 * mean_speed
            + failed_hold_penalty
        )
    elif scenario.score_mode in {"static_acquire", "static_acquire_combined"}:
        gate_penalty = 20.0 if gate_time < 0 else 3.0 * gate_time
        wrong_axis_penalty = 0.0
        if scenario.axis_mode == "pan_only":
            wrong_axis_penalty = 6.0 * _mean_or(tilt_abs, 0.0)
        elif scenario.axis_mode == "tilt_only":
            wrong_axis_penalty = 6.0 * _mean_or(pan_abs, 0.0)
        total = (
            base_penalty
            + gate_penalty
            + 2.0 * vector_mean
            + 2.0 * vector_p95
            + 2.0 * sign_flips
            + 0.3 * mean_speed
            + wrong_axis_penalty
            + 20.0 * saturation_count
        )
    elif scenario.score_mode == "dynamic_pan":
        orbit_proxy = 0
        if samples:
            simultaneous = 0
            for i in range(1, len(samples)):
                if (samples[i - 1].raw_pan_error_deg * samples[i].raw_pan_error_deg < 0) and (samples[i - 1].raw_tilt_error_deg * samples[i].raw_tilt_error_deg < 0):
                    simultaneous += 1
            orbit_proxy = simultaneous
        total = (
            base_penalty
            + 3.0 * _mean_or(pan_abs, 99.0)
            + 2.0 * _p95(pan_abs)
            + 8.0 * lag_growth
            + 0.8 * _sign_flips(pan)
            + 10.0 * cap_hit_count
            + 40.0 * saturation_count
            + 25.0 * orbit_proxy
        )
    elif scenario.score_mode == "dynamic_combined":
        simultaneous_flips = 0
        for i in range(1, len(samples)):
            if (samples[i - 1].raw_pan_error_deg * samples[i].raw_pan_error_deg < 0) and (samples[i - 1].raw_tilt_error_deg * samples[i].raw_tilt_error_deg < 0):
                simultaneous_flips += 1
        total = (
            base_penalty
            + 2.5 * vector_mean
            + 2.0 * vector_p95
            + 8.0 * lag_growth
            + 2.0 * sign_flips
            + 20.0 * simultaneous_flips
            + 10.0 * cap_hit_count
            + 40.0 * saturation_count
        )
    else:  # reversal
        post_reversal_flips = sign_flips
        total = (
            base_penalty
            + 3.0 * vector_mean
            + 2.5 * vector_p95
            + 3.5 * post_reversal_flips
            + 8.0 * lag_growth
            + 10.0 * cap_hit_count
            + 40.0 * saturation_count
        )

    return TrialScore(
        total=float(total),
        pan_rmse_deg=float(pan_rmse),
        tilt_rmse_deg=float(tilt_rmse),
        pan_p95_deg=float(_p95(pan_abs)),
        tilt_p95_deg=float(_p95(tilt_abs)),
        pan_mean_abs_deg=_mean_or(pan_abs, 0.0),
        tilt_mean_abs_deg=_mean_or(tilt_abs, 0.0),
        vector_mean_abs_deg=float(vector_mean),
        vector_p95_deg=float(vector_p95),
        mean_mount_speed_deg_s=float(mean_speed),
        sign_flips=int(sign_flips),
        saturation_count=int(saturation_count),
        cap_hit_count=int(cap_hit_count),
        profile_mismatch_count=int(profile_mismatch_count),
        abort_reason=str(abort_reason),
        sample_count=len(samples),
        gate_time_sec=float(gate_time),
        loss=bool(loss),
    )


# ---------------------------------------------------------------------------
# Main autotuner
# ---------------------------------------------------------------------------


class SafeLiveProfileAutoTuner:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.scenario = SCENARIOS[str(args.scenario)]
        self.config_path = Path(args.config).resolve()
        self.results_path = Path(args.results).resolve() if args.results else self.config_path.parent / f"safe_autotune_{self.scenario.name}_{int(time.time())}.json"
        self.cfg = AppConfig.load(str(self.config_path))
        self.safe_baseline_cfg = deepcopy(self.cfg)
        self.state = SharedState()
        self.tracker_listener = RawTrackerListener(self.cfg, self.state)
        self.status_listener = WcsStatusListener(self.cfg, TelemetryStructs.load_from_file(str(REPO_ROOT / "multicast_telemetry_structs.json")), self.state)
        self.panel_hook = WcsPanelHook(self.cfg)
        self.ui_binding = UiBindingController(self.cfg)
        self.rng = random.Random(int(args.seed))
        self.results: list[dict[str, Any]] = []
        self.best_candidate: Optional[dict[str, float]] = None
        self.best_score: Optional[TrialScore] = None
        self.best_repeat_validation_passed: Optional[bool] = None

    @staticmethod
    def _command_gap() -> None:
        time.sleep(1.0)

    def run(self) -> int:
        backup_path = _make_backup_path(self.config_path)
        backup_path.write_text(self.config_path.read_text(encoding="utf-8"), encoding="utf-8")
        print(f"Backup saved to {backup_path}")
        print(f"Scenario: {self.scenario.name}")
        print(f"Role: {self.scenario.role_summary}")
        print(f"Algorithm: {self.args.algorithm}")
        print(f"Home each trial: {'yes' if self._home_each_trial_enabled() else 'no'}")
        print(f"Require near-centre start: {'yes' if self.scenario.gate.require_start_near_center else 'no'}")
        print(f"Operator setup: {self.scenario.description or 'Prepare the specified target motion/position.'}")

        self.tracker_listener.start()
        self.status_listener.start()
        self.panel_hook.start()
        try:
            baseline_cfg = AppConfig.load(str(self.config_path))
            self._apply_freeze(baseline_cfg)
            self._write_config(baseline_cfg)
            self.safe_baseline_cfg = deepcopy(baseline_cfg)

            baseline_candidate = self._candidate_from_cfg(baseline_cfg)
            print("Waiting for tracker/status readiness...")
            self._wait_ready("baseline")
            baseline_discarded = False
            baseline_discard_reason = ""
            try:
                baseline_score = self._run_trial(0, baseline_cfg, baseline_candidate, label="baseline")
            except TrialDiscardedError as exc:
                baseline_score = self._discarded_trial_score(0, baseline_candidate, label="baseline", reason=exc.reason)
                baseline_discarded = True
                baseline_discard_reason = exc.reason
                print(f"baseline: candidate discarded. {exc.reason}")
                self._restore_last_accepted_candidate()
            if self.results:
                self.results[-1]["discarded"] = bool(baseline_discarded)
                self.results[-1]["discard_reason"] = baseline_discard_reason or None
                self.results[-1]["rejected_for_repeat_validation"] = False
                self.results[-1]["accepted_best"] = False
            self.best_score = baseline_score
            self.best_candidate = dict(baseline_candidate)
            if self.results:
                self.results[-1]["accepted_best"] = True
            print(self._format_score("baseline", baseline_score))

            if self.args.algorithm == "sweep":
                self._run_sweep(baseline_candidate)
            elif self.args.algorithm == "coordinate":
                self._run_coordinate_descent(baseline_candidate)
            elif self.args.algorithm == "random":
                self._run_random(baseline_candidate)
            elif self.args.algorithm == "cmaes":
                self._run_cmaes(baseline_candidate)
            elif self.args.algorithm == "optuna":
                self._run_optuna(baseline_candidate)
            else:
                raise ValueError(f"Unsupported algorithm {self.args.algorithm}")

            if self.best_candidate is not None and self.best_score is not None:
                if self._repeat_validate_best():
                    self.best_repeat_validation_passed = True
                    final_cfg = AppConfig.load(str(self.config_path))
                    self._apply_candidate(final_cfg, self.best_candidate)
                    self._write_config(final_cfg)
                    print("Best validated candidate written to config.ini")
                else:
                    self.best_repeat_validation_passed = False
                    print("Best candidate failed repeat validation. Restoring safe baseline.")
                    self._write_config(self.safe_baseline_cfg)
            self._persist_results()
            return 0
        except Exception as exc:
            print(f"ERROR: {exc}")
            print("Restoring safe baseline config.")
            try:
                self._write_config(self.safe_baseline_cfg)
            except Exception:
                pass
            raise
        finally:
            self.tracker_listener.stop()
            self.status_listener.stop()
            self.panel_hook.close()
            self.ui_binding.close()

    # ----- algorithms ------------------------------------------------------

    def _run_sweep(self, center: dict[str, float]) -> None:
        trial_index = 1
        for spec in self.scenario.tune_specs:
            values = list(spec.sweep_values) if spec.sweep_values else [spec.low, (spec.low + spec.high) / 2.0, spec.high]
            for value in values:
                if trial_index > self.args.iterations:
                    return
                candidate = dict(center)
                candidate[spec.path] = float(value)
                self._evaluate_candidate(trial_index, candidate, label=f"sweep-{Path(spec.path).name}-{value:.4g}")
                trial_index += 1

    def _run_coordinate_descent(self, center: dict[str, float]) -> None:
        current = dict(center)
        trial_index = 1
        passes = max(1, int(self.args.coordinate_passes))
        for p in range(passes):
            for spec in self.scenario.tune_specs:
                current_val = float(current[spec.path])
                span = float(spec.high - spec.low)
                steps = sorted(set([current_val, _clamp(current_val - 0.25 * span, spec.low, spec.high), _clamp(current_val + 0.25 * span, spec.low, spec.high), (spec.low + spec.high) / 2.0]))
                best_local_score = self.best_score.total if self.best_score else float("inf")
                best_local = dict(current)
                for value in steps:
                    if trial_index > self.args.iterations:
                        return
                    candidate = dict(current)
                    candidate[spec.path] = float(value)
                    score = self._evaluate_candidate(trial_index, candidate, label=f"coord-p{p+1}-{spec.path.split('.')[-1]}-{value:.4g}")
                    if score.total < best_local_score and not score.abort_reason and not score.loss:
                        best_local_score = score.total
                        best_local = dict(candidate)
                    trial_index += 1
                current = best_local

    def _run_random(self, center: dict[str, float]) -> None:
        for trial_index in range(1, int(self.args.iterations) + 1):
            candidate = {}
            for spec in self.scenario.tune_specs:
                candidate[spec.path] = self.rng.uniform(float(spec.low), float(spec.high))
            self._evaluate_candidate(trial_index, candidate, label=f"random-{trial_index}")

    def _run_cmaes(self, center: dict[str, float]) -> None:
        specs = self.scenario.tune_specs
        optimizer = BoundedCmaEs(
            center=[float(center[s.path]) for s in specs],
            sigma=[max(1e-6, (s.high - s.low) * s.sigma_frac) for s in specs],
            lower=[float(s.low) for s in specs],
            upper=[float(s.high) for s in specs],
            seed=int(self.args.seed),
            population_size=int(self.args.population_size),
        )
        trial_index = 1
        while trial_index <= int(self.args.iterations):
            vectors = optimizer.ask()
            scores: list[float] = []
            used_vectors: list[list[float]] = []
            for vector in vectors:
                if trial_index > int(self.args.iterations):
                    break
                candidate = {spec.path: float(value) for spec, value in zip(specs, vector)}
                score = self._evaluate_candidate(trial_index, candidate, label=f"cmaes-g{optimizer.generation+1}-{trial_index}")
                scores.append(score.total)
                used_vectors.append(vector)
                trial_index += 1
            if used_vectors:
                optimizer.tell(used_vectors, scores)

    def _run_optuna(self, center: dict[str, float]) -> None:
        try:
            import optuna  # type: ignore
        except Exception as exc:
            raise RuntimeError("Optuna is not installed. Install with `pip install optuna` or use --algorithm coordinate/cmaes.") from exc

        def objective(trial: Any) -> float:
            trial_index = len(self.results) + 1
            candidate = {}
            for spec in self.scenario.tune_specs:
                candidate[spec.path] = float(trial.suggest_float(spec.path.replace('.', '__'), float(spec.low), float(spec.high)))
            score = self._evaluate_candidate(trial_index, candidate, label=f"optuna-{trial_index}")
            if score.abort_reason or score.loss:
                raise optuna.TrialPruned(score.abort_reason or "loss")
            return float(score.total)

        study = optuna.create_study(direction="minimize", sampler=optuna.samplers.TPESampler(seed=int(self.args.seed)))
        study.optimize(objective, n_trials=int(self.args.iterations))

    # ----- trial lifecycle -------------------------------------------------

    def _evaluate_candidate(self, trial_index: int, candidate: dict[str, float], *, label: str) -> TrialScore:
        cfg = AppConfig.load(str(self.config_path))
        self._apply_freeze(cfg)
        self._apply_candidate(cfg, candidate)
        discarded = False
        discard_reason = ""
        try:
            score = self._run_trial(trial_index, cfg, candidate, label=label)
        except TrialDiscardedError as exc:
            score = self._discarded_trial_score(trial_index, candidate, label=label, reason=exc.reason)
            discarded = True
            discard_reason = exc.reason
            print(f"{label}: candidate discarded. {exc.reason}")
            self._restore_last_accepted_candidate()
        safe_accept = self._candidate_is_acceptably_safe(score)
        improved = safe_accept and (self.best_score is None or score.total < self.best_score.total)
        if self.results:
            self.results[-1]["discarded"] = bool(discarded)
            self.results[-1]["discard_reason"] = discard_reason or None
            self.results[-1]["rejected_for_repeat_validation"] = False
            self.results[-1]["accepted_best"] = False
        print(self._format_score(label, score))
        if improved:
            self.best_score = score
            self.best_candidate = dict(candidate)
            if self.results:
                self.results[-1]["accepted_best"] = True
            print("New best safe candidate accepted.")
        else:
            print("Candidate rejected.")
            self._restore_last_accepted_candidate()
        if score.loss or (score.abort_reason and not self._is_discarded_score(score)):
            print("Unsafe/loss trial detected; restoring safe baseline before next trial.")
            self._write_config(self.safe_baseline_cfg)
        return score

    def _run_trial(self, trial_index: int, cfg: AppConfig, candidate: dict[str, float], *, label: str) -> TrialScore:
        print(f"\nApplying {label} candidate.")
        self._write_config(cfg)
        baseline_static_acquire_ready_start = trial_index == 0 and self.scenario.profile_key == "static_acquire"
        if self.args.auto_slew_control and not baseline_static_acquire_ready_start:
            self._set_tracker_slew(enabled=False, status_label=label)
            self._command_gap()
            time.sleep(max(0.0, float(self.args.post_slew_off_delay_sec)))
        if self._home_each_trial_enabled() and not baseline_static_acquire_ready_start:
            self._home_with_retries(status_label=label)
            self._command_gap()
        if self.scenario.gate.require_start_near_center:
            self._wait_start_near_center(label)
        if self.args.auto_slew_control:
            self._set_tracker_slew(enabled=True, status_label=label)
            self._command_gap()
        self._wait_ready(label)
        self._prepare_manual_gate_setup(label)
        if self._requires_post_enable_gate():
            self._wait_gate(label)
        else:
            print(f"{label}: near-centre start gate satisfied; commencing dynamic trial automatically.")

        start = time.monotonic()
        deadline = start + float(self.args.trial_duration_sec or self.scenario.trial_duration_sec)
        samples: list[TrialSample] = []
        profile_mismatch_count = 0
        loss = False
        abort_reason = ""
        sat_started: Optional[float] = None
        while time.monotonic() < deadline:
            tracker, tracker_rx, status, status_rx = self.state.snapshot()
            now = time.monotonic()
            tracker_fresh = tracker is not None and (now - tracker_rx) <= 1.5
            status_fresh = status is not None and (now - status_rx) <= 1.5
            if not tracker_fresh or not status_fresh:
                time.sleep(max(0.01, self.scenario.sample_period_sec))
                continue
            if not _tracker_locked(tracker or {}):
                loss = True
                abort_reason = "TRACKER_LOST"
                break
            sample = self._make_sample(tracker or {}, status or {}, now - start)
            if sample.active_profile != self.scenario.status_profile_name:
                profile_mismatch_count += 1
                if self.scenario.abort.abort_on_profile_mismatch:
                    abort_reason = "PROFILE_MISMATCH"
                    break
                time.sleep(max(0.01, self.scenario.sample_period_sec))
                continue
            if sample.saturation:
                if sat_started is None:
                    sat_started = now
                elif now - sat_started > self.scenario.abort.saturation_max_duration_sec:
                    abort_reason = "SATURATION_PERSISTENT"
                    break
            else:
                sat_started = None
            abort_reason = self._abort_reason(sample, samples)
            samples.append(sample)
            if abort_reason:
                break
            time.sleep(max(0.01, self.scenario.sample_period_sec))

        if loss or abort_reason:
            _beep()
        max_fe = self._current_max_following_error(cfg)
        score = _score_samples_for_scenario(self.scenario, samples, loss, profile_mismatch_count, abort_reason, max_fe)
        self.results.append(
            {
                "trial_index": trial_index,
                "label": label,
                "timestamp_ms": _now_ms(),
                "scenario": self.scenario.name,
                "candidate": dict(candidate),
                "score": asdict(score),
                "sample_count": len(samples),
            }
        )
        return score

    def _make_sample(self, tracker: dict[str, Any], status: dict[str, Any], t_rel: float) -> TrialSample:
        pan_err = _as_float(tracker.get("tracker_pan_offset_deg"), 0.0)
        tilt_err = _as_float(tracker.get("tracker_tilt_offset_deg"), 0.0)
        vector_error = _as_float(_first_present(status, ["tracking.vector_error_deg", "control.vector_error_deg"], math.hypot(pan_err, tilt_err)), math.hypot(pan_err, tilt_err))
        vector_rate = _as_float(_first_present(status, ["tracking.vector_rate_deg_s", "control.vector_rate_deg_s"], 0.0), 0.0)
        vector_accel = _as_float(_first_present(status, ["tracking.vector_accel_deg_s2", "control.vector_accel_deg_s2"], 0.0), 0.0)
        active_profile = _profile_status_name(_first_present(status, ["control.tracker_profile", "tracking.active_profile_name", "tracking.tracking_profile"], ""))
        tracking_mode = str(_first_present(status, ["control.tracker_mode", "tracking.tracking_mode"], "")).upper().strip()
        pan_actual = _axis_actual_deg(status, "PAN")
        tilt_actual = _axis_actual_deg(status, "TILT")
        saturation_flags = str(_first_present(status, ["tracking.saturation_flags", "control.saturation_flags"], ""))
        saturation = bool(saturation_flags and saturation_flags.upper() not in {"NONE", "-", "0", "FALSE"})
        pan_participates = _as_bool(_first_present(status, ["tracking.pan_participates", "control.pan_participates"], abs(pan_err) > 0.05), abs(pan_err) > 0.05)
        tilt_participates = _as_bool(_first_present(status, ["tracking.tilt_participates", "control.tilt_participates"], abs(tilt_err) > 0.05), abs(tilt_err) > 0.05)
        pan_scale = _as_float(_first_present(status, ["tracking.pan_vector_scale", "control.pan_vector_scale"], abs(pan_err) / max(1e-9, math.hypot(pan_err, tilt_err))), 0.0)
        tilt_scale = _as_float(_first_present(status, ["tracking.tilt_vector_scale", "control.tilt_vector_scale"], abs(tilt_err) / max(1e-9, math.hypot(pan_err, tilt_err))), 0.0)
        stale_tracker_input = _as_bool(_first_present(status, ["tracking.stale_tracker_input", "control.stale_tracker_input"], False), False)
        stale_mount_feedback = _as_bool(_first_present(status, ["tracking.stale_mount_feedback", "control.stale_mount_feedback"], False), False)
        return TrialSample(
            t_rel_sec=float(t_rel),
            raw_pan_error_deg=pan_err,
            raw_tilt_error_deg=tilt_err,
            vector_error_deg=vector_error,
            vector_rate_deg_s=vector_rate,
            vector_accel_deg_s2=vector_accel,
            actual_pan_deg=_as_float(pan_actual, 0.0),
            actual_tilt_deg=_as_float(tilt_actual, 0.0),
            actual_pan_rate_deg_s=_axis_velocity_deg_s(status, "PAN"),
            actual_tilt_rate_deg_s=_axis_velocity_deg_s(status, "TILT"),
            command_pan_deg=_axis_command_deg(status, "PAN"),
            command_tilt_deg=_axis_command_deg(status, "TILT"),
            command_pan_velocity_deg_s=_axis_command_velocity_deg_s(status, "PAN"),
            command_tilt_velocity_deg_s=_axis_command_velocity_deg_s(status, "TILT"),
            following_error_pan_deg=_axis_following_error_deg(status, "PAN"),
            following_error_tilt_deg=_axis_following_error_deg(status, "TILT"),
            saturation=saturation,
            saturation_flags=saturation_flags,
            tracking_mode=tracking_mode,
            active_profile=active_profile,
            pan_participates=pan_participates,
            tilt_participates=tilt_participates,
            pan_scale=pan_scale,
            tilt_scale=tilt_scale,
            stale_tracker_input=stale_tracker_input,
            stale_mount_feedback=stale_mount_feedback,
            tracker_valid=tracker.get("tracker_valid", True) is not False,
        )

    # ----- gate and abort --------------------------------------------------

    def _wait_gate(self, label: str) -> None:
        deadline = time.monotonic() + max(1.0, float(self.args.gate_timeout_sec))
        while True:
            last_gate_failure = "no fresh tracker/status sample available"
            last_gate_snapshot = ""
            while time.monotonic() < deadline:
                tracker, tracker_rx, status, status_rx = self.state.snapshot()
                now = time.monotonic()
                if tracker is not None and status is not None and (now - tracker_rx) <= 1.5 and (now - status_rx) <= 1.5:
                    sample = self._make_sample(tracker, status, 0.0)
                    discard_reason = self._gate_discard_reason(sample)
                    if discard_reason:
                        raise TrialDiscardedError(f"{label}: {discard_reason}. {self._gate_live_snapshot(sample, status)}")
                    gate_failure = self._trial_gate_failure(sample, status)
                    last_gate_snapshot = self._gate_live_snapshot(sample, status)
                    if not gate_failure:
                        return
                    last_gate_failure = gate_failure
                time.sleep(0.05)
            print(f"{label}: waiting for gate [{self._gate_name()}]: {self._gate_summary()}")
            print(f"{label}: gate blocked by: {last_gate_failure}")
            if last_gate_snapshot:
                print(f"{label}: gate snapshot: {last_gate_snapshot}")
            print(_ready_diagnostics(self.state))
            if self.args.no_confirm:
                deadline = time.monotonic() + max(1.0, float(self.args.gate_timeout_sec))
                continue
            if not _confirm("Continue waiting for gate? Choose no to abort safely."):
                raise TrialDiscardedError(f"{label}: scenario gate was not met ({last_gate_failure}).")
            deadline = time.monotonic() + max(1.0, float(self.args.gate_timeout_sec))

    def _trial_gate_ok(self, sample: TrialSample, status: dict[str, Any]) -> bool:
        return self._trial_gate_failure(sample, status) == ""

    def _trial_gate_failure(self, sample: TrialSample, status: dict[str, Any]) -> str:
        g = self.scenario.gate
        if g.require_tracker_enabled and not _tracker_enabled(status):
            return "tracker_enabled=False but gate requires tracker_enabled=True"
        if g.require_profile_active and sample.active_profile != self.scenario.status_profile_name:
            return (
                f"active_profile={sample.active_profile or '-'} "
                f"but expected {self.scenario.status_profile_name}"
            )
        if not (g.min_vector_error_deg <= sample.vector_error_deg <= g.max_vector_error_deg):
            return (
                f"vector_error_deg={sample.vector_error_deg:.3f} outside "
                f"[{g.min_vector_error_deg:.3f}, {g.max_vector_error_deg:.3f}]"
            )
        if abs(sample.raw_pan_error_deg) > g.max_abs_pan_error_deg:
            return (
                f"abs_pan_error_deg={abs(sample.raw_pan_error_deg):.3f} exceeds "
                f"{g.max_abs_pan_error_deg:.3f}"
            )
        if abs(sample.raw_tilt_error_deg) > g.max_abs_tilt_error_deg:
            return (
                f"abs_tilt_error_deg={abs(sample.raw_tilt_error_deg):.3f} exceeds "
                f"{g.max_abs_tilt_error_deg:.3f}"
            )
        if not (g.min_vector_rate_deg_s <= abs(sample.vector_rate_deg_s) <= g.max_vector_rate_deg_s):
            return (
                f"abs_vector_rate_deg_s={abs(sample.vector_rate_deg_s):.3f} outside "
                f"[{g.min_vector_rate_deg_s:.3f}, {g.max_vector_rate_deg_s:.3f}]"
            )
        if g.require_pan_participates is not None and sample.pan_participates is not bool(g.require_pan_participates):
            return (
                f"pan_participates={sample.pan_participates} but expected "
                f"{bool(g.require_pan_participates)}"
            )
        if g.require_tilt_participates is not None and sample.tilt_participates is not bool(g.require_tilt_participates):
            return (
                f"tilt_participates={sample.tilt_participates} but expected "
                f"{bool(g.require_tilt_participates)}"
            )
        if g.require_pan_scale_min is not None and sample.pan_scale < float(g.require_pan_scale_min):
            return f"pan_scale={sample.pan_scale:.3f} below minimum {float(g.require_pan_scale_min):.3f}"
        if g.require_tilt_scale_max is not None and sample.tilt_scale > float(g.require_tilt_scale_max):
            return f"tilt_scale={sample.tilt_scale:.3f} exceeds maximum {float(g.require_tilt_scale_max):.3f}"
        if g.require_static_target and abs(sample.vector_rate_deg_s) > 0.25:
            return f"abs_vector_rate_deg_s={abs(sample.vector_rate_deg_s):.3f} but static target requires <= 0.250"
        return ""

    def _abort_reason(self, sample: TrialSample, prior_samples: list[TrialSample]) -> str:
        a = self.scenario.abort
        if a.abort_on_stale_inputs and (sample.stale_tracker_input or sample.stale_mount_feedback):
            return "STALE_INPUT_OR_FEEDBACK"
        if abs(sample.raw_pan_error_deg) > a.max_abs_pan_error_deg:
            return "PAN_ERROR_TOO_LARGE"
        if abs(sample.raw_tilt_error_deg) > a.max_abs_tilt_error_deg:
            return "TILT_ERROR_TOO_LARGE"
        if sample.vector_error_deg > a.max_vector_error_deg:
            return "VECTOR_ERROR_TOO_LARGE"
        if a.abort_on_wrong_axis_participation:
            if self.scenario.axis_mode == "pan_only" and sample.tilt_participates:
                return "TILT_PARTICIPATED_IN_PAN_ONLY_TEST"
            if self.scenario.axis_mode == "tilt_only" and sample.pan_participates:
                return "PAN_PARTICIPATED_IN_TILT_ONLY_TEST"
        recent = prior_samples[-40:] + [sample]
        flips = _sign_flips([s.raw_pan_error_deg for s in recent]) + _sign_flips([s.raw_tilt_error_deg for s in recent])
        if flips > a.max_sign_flips_per_trial:
            return "EXCESS_SIGN_FLIPS"
        return ""

    def _gate_summary(self) -> str:
        return json.dumps(asdict(self.scenario.gate), separators=(",", ":"))

    def _gate_discard_reason(self, sample: TrialSample) -> str:
        if self.scenario.profile_key != "static_acquire":
            return ""
        if sample.active_profile in {"SAFE LIMITED TRACK", "DYNAMIC 0 7", "DYNAMIC 7 15", "DYNAMIC 15 40", "REVERSAL CURVED"}:
            return f"discarding static-acquire trial because target appears dynamic/hunting (profile={sample.active_profile})"
        return ""

    def _gate_name(self) -> str:
        profile = self.scenario.profile_key.replace("_", " ")
        axis = self.scenario.axis_mode.replace("_", " ")
        return f"{profile} / {axis} / expects {self.scenario.status_profile_name}"

    def _gate_live_snapshot(self, sample: TrialSample, status: dict[str, Any]) -> str:
        return (
            f"profile={sample.active_profile or '-'} mode={sample.tracking_mode or '-'} "
            f"tracker_enabled={_tracker_enabled(status)} "
            f"vector_error_deg={sample.vector_error_deg:.3f} vector_rate_deg_s={sample.vector_rate_deg_s:.3f} "
            f"pan_error_deg={sample.raw_pan_error_deg:.3f} tilt_error_deg={sample.raw_tilt_error_deg:.3f} "
            f"pan_participates={sample.pan_participates} tilt_participates={sample.tilt_participates} "
            f"pan_scale={sample.pan_scale:.3f} tilt_scale={sample.tilt_scale:.3f}"
        )

    def _home_each_trial_enabled(self) -> bool:
        if self.args.home_each_trial is not None:
            return bool(self.args.home_each_trial)
        return self.scenario.profile_key in {"static_settle", "static_acquire", "dynamic_0_7", "dynamic_7_15"}

    def _prepare_manual_gate_setup(self, label: str) -> None:
        return

    def _requires_post_enable_gate(self) -> bool:
        return not self.scenario.gate.require_start_near_center

    # ----- config and IO ---------------------------------------------------

    def _apply_freeze(self, cfg: AppConfig) -> None:
        for frozen in self.scenario.freeze_specs:
            _nested_attr_set(cfg, frozen.path, frozen.value)
        self._apply_profile_ceiling_freeze(cfg)

    def _apply_profile_ceiling_freeze(self, cfg: AppConfig) -> None:
        current_order = PROFILE_ORDER.get(self.scenario.profile_key)
        if current_order is None:
            return
        _nested_attr_set(cfg, "tracking_scheduler.high_speed_enabled", False)
        for profile_key, order in PROFILE_ORDER.items():
            if order <= current_order:
                continue
            try:
                _nested_attr_set(cfg, f"tracking_profile_{profile_key}.enabled", False)
            except Exception:
                continue

    def _apply_candidate(self, cfg: AppConfig, candidate: dict[str, float]) -> None:
        self._apply_freeze(cfg)
        for path, value in candidate.items():
            _nested_attr_set(cfg, path, float(value))
        self._repair_candidate_invariants(cfg)

    def _repair_candidate_invariants(self, cfg: AppConfig) -> None:
        # Keep accel >= rate where meaningful and jerk >= accel where meaningful.
        for prefix in [
            "tracking_profile_static_acquire",
            "tracking_profile_static_settle",
            "tracking_profile_dynamic_0_7",
            "tracking_profile_dynamic_7_15",
            "tracking_profile_reversal_curved",
        ]:
            for axis in ["pan", "tilt"]:
                rate_path = f"{prefix}.max_{axis}_rate_deg_s"
                accel_path = f"{prefix}.max_{axis}_accel_deg_s2"
                jerk_path = f"{prefix}.max_{axis}_jerk_deg_s3"
                try:
                    rate = float(_nested_attr_get(cfg, rate_path))
                    accel = float(_nested_attr_get(cfg, accel_path))
                    jerk = float(_nested_attr_get(cfg, jerk_path))
                    if accel < rate:
                        _nested_attr_set(cfg, accel_path, rate)
                    if jerk < accel:
                        _nested_attr_set(cfg, jerk_path, accel)
                except Exception:
                    continue

    def _candidate_from_cfg(self, cfg: AppConfig) -> dict[str, float]:
        return {spec.path: float(_nested_attr_get(cfg, spec.path)) for spec in self.scenario.tune_specs}

    def _write_config(self, cfg: AppConfig) -> None:
        cfg.save(str(self.config_path))
        self.cfg = AppConfig.load(str(self.config_path))
        self.panel_hook.reload_config(self.cfg)
        self.ui_binding.close()
        self.ui_binding = UiBindingController(self.cfg)

    def _current_max_following_error(self, cfg: AppConfig) -> float:
        try:
            return float(_nested_attr_get(cfg, f"{self.scenario.section_name}.max_following_error_deg"))
        except Exception:
            try:
                return float(cfg.tracking_trajectory.max_following_error_deg)
            except Exception:
                return 1.0

    def _wait_ready(self, label: str) -> None:
        while True:
            if _wait_for_tracker_ready(self.state, timeout_sec=float(self.args.ready_timeout)):
                return
            _beep()
            print(f"{label}: no usable track/status available.")
            print(_ready_diagnostics(self.state))
            if self.args.no_confirm:
                time.sleep(0.5)
                continue
            if not _confirm("Wait and retry tracker availability?"):
                raise RuntimeError(f"{label}: tracker was not available.")
            time.sleep(0.5)

    def _wait_start_near_center(self, label: str) -> None:
        target_pan = float(self.args.home_target_pan_deg)
        target_tilt = float(self.args.home_target_tilt_deg)
        tolerance = float(self.args.home_tolerance_deg)
        deadline = time.monotonic() + max(1.0, float(self.args.gate_timeout_sec))
        while True:
            while time.monotonic() < deadline:
                _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
                if status is None or (time.monotonic() - status_rx) > 1.5:
                    time.sleep(0.05)
                    continue
                pan_actual = _axis_actual_deg(status, "PAN")
                tilt_actual = _axis_actual_deg(status, "TILT")
                pan_moving = _as_bool(_deep_get(status, "axes.pan.moving", False), False)
                tilt_moving = _as_bool(_deep_get(status, "axes.tilt.moving", False), False)
                if (
                    pan_actual is not None
                    and tilt_actual is not None
                    and abs(float(pan_actual) - target_pan) <= tolerance
                    and abs(float(tilt_actual) - target_tilt) <= tolerance
                    and not pan_moving
                    and not tilt_moving
                ):
                    return
                time.sleep(0.05)
            print(
                f"{label}: waiting for near-centre start at pan={target_pan:.3f} tilt={target_tilt:.3f} "
                f"within {tolerance:.3f} deg."
            )
            print(_ready_diagnostics(self.state))
            if self.args.no_confirm:
                deadline = time.monotonic() + max(1.0, float(self.args.gate_timeout_sec))
                continue
            if not _confirm("Continue waiting for near-centre start? Choose no to abort safely."):
                raise RuntimeError(f"{label}: start-near-centre requirement was not met.")
            deadline = time.monotonic() + max(1.0, float(self.args.gate_timeout_sec))

    def _set_tracker_slew(self, *, enabled: bool, status_label: str) -> None:
        desired = bool(enabled)
        status_wait_deadline = time.monotonic() + max(0.1, float(self.args.ready_timeout))
        status = None
        status_rx = 0.0
        current = None
        current_mode = ""
        while time.monotonic() < status_wait_deadline:
            _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
            status_fresh = status is not None and (time.monotonic() - status_rx) <= 1.5
            if status_fresh:
                current = _tracker_enabled(status or {})
                current_mode = _tracker_mode(status or {})
                break
            time.sleep(0.05)
        if status is not None and _tracker_slew_state_matches(status or {}, desired):
            return
        if current is None:
            age_text = "missing"
            if status is not None and status_rx > 0.0:
                age_text = f"{(time.monotonic() - status_rx):.2f}s"
            raise RuntimeError(
                f"{status_label}: cannot toggle tracker slew without fresh status feedback; "
                f"last status age={age_text}."
            )
        print(f"{status_label}: toggling tracker slew {'ON' if desired else 'OFF'} via existing UI binding...")
        self.ui_binding.pulse_tracker_slew_toggle(hold_sec=float(self.args.slew_toggle_pulse_sec))
        deadline = time.monotonic() + max(0.1, float(self.args.ready_timeout))
        observed_transition = False
        last_enabled = current
        last_mode = current_mode
        last_reason = str(_first_present(status or {}, ["control.tracker_reason", "tracking.tracker_reason"], "")).strip()
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
            status_fresh = status is not None and (time.monotonic() - status_rx) <= 1.5
            if status_fresh:
                enabled_now = _tracker_enabled(status or {})
                last_enabled = enabled_now
                last_mode = _tracker_mode(status or {})
                last_reason = str(_first_present(status or {}, ["control.tracker_reason", "tracking.tracker_reason"], "")).strip()
                if enabled_now is not current or last_mode != current_mode:
                    observed_transition = True
                if _tracker_slew_state_matches(status or {}, desired):
                    return
            time.sleep(0.1)
        transition_note = "state never changed after toggle pulse" if not observed_transition else "state changed but did not reach requested value"
        raise RuntimeError(
            f"{status_label}: tracker slew did not toggle to {'ON' if desired else 'OFF'} in time; "
            f"last tracker_enabled={last_enabled}, tracker_mode={last_mode or '-'}, "
            f"tracker_reason={last_reason or '-'}; {transition_note}."
        )

    def home_mount_zero_zero(self) -> None:
        target_pan = float(self.args.home_target_pan_deg)
        target_tilt = float(self.args.home_target_tilt_deg)
        print(f"Homing/PARK via existing panel binding toward {target_pan:.3f},{target_tilt:.3f} ...")
        _tracker, _tracker_rx, initial_status, initial_status_rx = self.state.snapshot()
        initial_fresh = initial_status is not None and (time.monotonic() - initial_status_rx) <= 1.5
        initial_pan_actual = _axis_actual_deg(initial_status or {}, "PAN") if initial_fresh else None
        initial_tilt_actual = _axis_actual_deg(initial_status or {}, "TILT") if initial_fresh else None
        initial_pan_moving = _as_bool(_deep_get(initial_status or {}, "axes.pan.moving", False), False) if initial_fresh else False
        initial_tilt_moving = _as_bool(_deep_get(initial_status or {}, "axes.tilt.moving", False), False) if initial_fresh else False
        already_home = bool(
            initial_pan_actual is not None
            and initial_tilt_actual is not None
            and abs(float(initial_pan_actual) - target_pan) <= float(self.args.home_tolerance_deg)
            and abs(float(initial_tilt_actual) - target_tilt) <= float(self.args.home_tolerance_deg)
            and not initial_pan_moving
            and not initial_tilt_moving
        )
        try:
            self.panel_hook.pulse_park()
        except Exception as exc:
            raise RuntimeError(f"Failed to issue PARK through WCS panel transport: {exc}") from exc
        deadline = time.monotonic() + max(5.0, float(self.args.home_timeout))
        last_pan_actual: Optional[float] = None
        last_tilt_actual: Optional[float] = None
        saw_motion_response = already_home
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
            if status is None or (time.monotonic() - status_rx) > 1.5:
                time.sleep(0.1)
                continue
            pan_actual = _axis_actual_deg(status, "PAN")
            tilt_actual = _axis_actual_deg(status, "TILT")
            last_pan_actual = pan_actual
            last_tilt_actual = tilt_actual
            pan_moving = _as_bool(_deep_get(status, "axes.pan.moving", False), False)
            tilt_moving = _as_bool(_deep_get(status, "axes.tilt.moving", False), False)
            if pan_moving or tilt_moving:
                saw_motion_response = True
            elif initial_pan_actual is not None and pan_actual is not None and abs(float(pan_actual) - float(initial_pan_actual)) > 0.05:
                saw_motion_response = True
            elif initial_tilt_actual is not None and tilt_actual is not None and abs(float(tilt_actual) - float(initial_tilt_actual)) > 0.05:
                saw_motion_response = True
            if (
                pan_actual is not None
                and tilt_actual is not None
                and abs(float(pan_actual) - target_pan) <= float(self.args.home_tolerance_deg)
                and abs(float(tilt_actual) - target_tilt) <= float(self.args.home_tolerance_deg)
                and not pan_moving
                and not tilt_moving
                and saw_motion_response
            ):
                print("Mount homed/PARKed within tolerance.")
                return
            time.sleep(0.1)
        raise RuntimeError(
            f"Home wait timed out. Last actual pan={last_pan_actual!r} tilt={last_tilt_actual!r}; "
            f"target pan={target_pan:.3f} tilt={target_tilt:.3f}; tolerance={float(self.args.home_tolerance_deg):.3f}."
        )

    def _home_with_retries(self, *, status_label: str) -> None:
        attempts = max(1, int(self.args.home_retry_count))
        for attempt in range(1, attempts + 1):
            try:
                if attempt > 1:
                    print(f"{status_label}: retrying home ({attempt}/{attempts})...")
                    time.sleep(max(0.0, float(self.args.home_retry_delay_sec)))
                self.home_mount_zero_zero()
                return
            except RuntimeError:
                if attempt >= attempts:
                    raise

    # ----- acceptance and output ------------------------------------------

    def _candidate_is_acceptably_safe(self, score: TrialScore) -> bool:
        if score.abort_reason or score.loss:
            return False
        if score.sample_count < 30:
            return False
        if score.saturation_count > max(1, int(0.10 * score.sample_count)):
            return False
        if score.profile_mismatch_count > max(2, int(0.15 * score.sample_count)):
            return False
        return True

    @staticmethod
    def _is_discarded_score(score: TrialScore) -> bool:
        return bool(score.abort_reason and str(score.abort_reason).startswith("DISCARDED_GATE:"))

    def _restore_last_accepted_candidate(self) -> None:
        if not self.best_candidate:
            self._write_config(self.safe_baseline_cfg)
            return
        cfg = AppConfig.load(str(self.config_path))
        self._apply_freeze(cfg)
        self._apply_candidate(cfg, self.best_candidate)
        self._write_config(cfg)

    def _discarded_trial_score(self, trial_index: int, candidate: dict[str, float], *, label: str, reason: str) -> TrialScore:
        score = TrialScore(
            total=1_000_000.0,
            pan_rmse_deg=0.0,
            tilt_rmse_deg=0.0,
            pan_p95_deg=0.0,
            tilt_p95_deg=0.0,
            pan_mean_abs_deg=0.0,
            tilt_mean_abs_deg=0.0,
            vector_mean_abs_deg=0.0,
            vector_p95_deg=0.0,
            mean_mount_speed_deg_s=0.0,
            sign_flips=0,
            saturation_count=0,
            cap_hit_count=0,
            profile_mismatch_count=0,
            abort_reason=f"DISCARDED_GATE:{reason}",
            sample_count=0,
            gate_time_sec=-1.0,
            loss=False,
        )
        self.results.append(
            {
                "trial_index": trial_index,
                "label": label,
                "timestamp_ms": _now_ms(),
                "scenario": self.scenario.name,
                "candidate": dict(candidate),
                "score": asdict(score),
                "sample_count": 0,
            }
        )
        return score

    def _repeat_validate_best(self) -> bool:
        if not self.best_candidate or not self.best_score:
            return False
        repeats = max(1, int(self.args.repeat_best or self.scenario.repeat_best))
        passed = 0
        baseline_total = float(self.best_score.total)
        print(f"Repeat-validating best candidate for {repeats} run(s)...")
        for i in range(repeats):
            cfg = AppConfig.load(str(self.config_path))
            self._apply_freeze(cfg)
            self._apply_candidate(cfg, self.best_candidate)
            label = f"best-repeat-{i+1}"
            discarded = False
            discard_reason = ""
            try:
                score = self._run_trial(100000 + i, cfg, self.best_candidate, label=label)
            except TrialDiscardedError as exc:
                score = self._discarded_trial_score(100000 + i, self.best_candidate, label=label, reason=exc.reason)
                discarded = True
                discard_reason = exc.reason
                print(f"{label}: candidate discarded. {exc.reason}")
                self._restore_last_accepted_candidate()
            if self.results:
                self.results[-1]["discarded"] = bool(discarded)
                self.results[-1]["discard_reason"] = discard_reason or None
                self.results[-1]["rejected_for_repeat_validation"] = True
                self.results[-1]["accepted_best"] = False
            print(self._format_score(f"best-repeat-{i+1}", score))
            if self._candidate_is_acceptably_safe(score) and score.total <= baseline_total * float(self.args.repeat_score_factor):
                passed += 1
        return passed == repeats

    def _persist_results(self) -> None:
        self.results_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "config_path": str(self.config_path),
            "scenario": self.scenario.name,
            "algorithm": self.args.algorithm,
            "best_score": None if self.best_score is None else asdict(self.best_score),
            "best_candidate": self.best_candidate,
            "best_repeat_validation_passed": self.best_repeat_validation_passed,
            "results": self.results,
        }
        self.results_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"Results saved to {self.results_path}")

    @staticmethod
    def _format_score(label: str, score: TrialScore) -> str:
        return (
            f"{label}: total={score.total:.3f} pan_rmse={score.pan_rmse_deg:.3f} tilt_rmse={score.tilt_rmse_deg:.3f} "
            f"pan_p95={score.pan_p95_deg:.3f} tilt_p95={score.tilt_p95_deg:.3f} vector_mean={score.vector_mean_abs_deg:.3f} "
            f"vector_p95={score.vector_p95_deg:.3f} flips={score.sign_flips} sat={score.saturation_count} cap={score.cap_hit_count} "
            f"samples={score.sample_count} mismatch={score.profile_mismatch_count} abort={score.abort_reason or '-'} loss={score.loss}"
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Safe scenario-based live autotuner for WCS scheduled tracking profiles.")
    parser.add_argument("--config", default="config.ini", help="Path to config.ini")
    parser.add_argument("--scenario", choices=sorted(SCENARIOS.keys()), required=True, help="Scenario to tune. This determines profile, gate, score, abort policy and parameter set.")
    parser.add_argument("--algorithm", choices=("sweep", "coordinate", "random", "cmaes", "optuna"), default="coordinate")
    parser.add_argument("--iterations", type=int, default=18)
    parser.add_argument("--coordinate-passes", type=int, default=2)
    parser.add_argument("--population-size", type=int, default=6)
    parser.add_argument("--trial-duration-sec", type=float, default=0.0, help="Override scenario trial duration. 0 uses scenario default.")
    parser.add_argument("--ready-timeout", type=float, default=10.0)
    parser.add_argument("--gate-timeout-sec", type=float, default=20.0)
    parser.add_argument("--home-timeout", type=float, default=20.0)
    parser.add_argument("--home-tolerance-deg", type=float, default=0.50)
    parser.add_argument("--home-target-pan-deg", type=float, default=0.0)
    parser.add_argument("--home-target-tilt-deg", type=float, default=0.0)
    parser.add_argument("--home-each-trial", action=argparse.BooleanOptionalAction, default=None, help="Home before every trial. Defaults to on for static acquire/settle and dynamic scenarios, and off for other scenarios.")
    parser.add_argument("--auto-slew-control", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--post-slew-off-delay-sec", type=float, default=1.0)
    parser.add_argument("--slew-toggle-pulse-sec", type=float, default=0.10)
    parser.add_argument("--home-retry-count", type=int, default=3)
    parser.add_argument("--home-retry-delay-sec", type=float, default=1.0)
    parser.add_argument("--repeat-best", type=int, default=2)
    parser.add_argument("--repeat-score-factor", type=float, default=1.15, help="Repeat score must be <= initial best score times this factor.")
    parser.add_argument("--results", default="")
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--no-confirm", action="store_true", help="Keep waiting at gates instead of prompting the operator.")
    parser.add_argument("--list-scenarios", action="store_true")
    args = parser.parse_args()
    if args.list_scenarios:
        print("Available scenarios:")
        for name, scenario in sorted(SCENARIOS.items()):
            print(f"  {name:32s} {scenario.role_summary}")
        raise SystemExit(0)
    return args


def main() -> int:
    args = parse_args()
    tuner = SafeLiveProfileAutoTuner(args)
    return tuner.run()


if __name__ == "__main__":
    raise SystemExit(main())
