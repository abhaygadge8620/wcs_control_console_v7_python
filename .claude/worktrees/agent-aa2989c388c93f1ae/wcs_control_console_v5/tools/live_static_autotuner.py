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
import threading
import time
from typing import Any, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.framing import decode_datagram


INVALID_TRACKER_STATUSES = {"LOST", "INVALID", "STALE", "CAMERA_SWITCH"}
INVALID_WCS_TRACKER_MODES = {"LOST_TRACK", "INVALID", "OFF", "DISABLED", "BLOCKED"}
_PANEL_ACTION_IDS: dict[str, int] = {"PARK": 5}


@dataclass(frozen=True)
class TuneSpec:
    path: str
    low: float
    high: float
    sigma_frac: float


STATIC_TUNE_SPECS: tuple[TuneSpec, ...] = (
    TuneSpec("tracking_outer_loop.kp_pan", 0.05, 1.20, 0.12),
    TuneSpec("tracking_outer_loop.kd_pan", 0.01, 0.50, 0.14),
    TuneSpec("tracking_outer_loop.kp_tilt", 0.05, 1.20, 0.12),
    TuneSpec("tracking_outer_loop.kd_tilt", 0.01, 0.50, 0.14),
    TuneSpec("tracking_friction.pan_friction_rate_bias_deg_s", 0.0, 1.20, 0.18),
    TuneSpec("tracking_friction.tilt_friction_rate_bias_deg_s", 0.0, 1.00, 0.18),
    TuneSpec("tracking_friction.friction_enable_threshold_deg_s", 0.05, 1.20, 0.14),
    TuneSpec("tracking_friction.friction_hysteresis_deg_s", 0.05, 0.80, 0.14),
    TuneSpec("tracking_trajectory.max_pan_accel_deg_s2", 5.0, 120.0, 0.18),
    TuneSpec("tracking_trajectory.max_tilt_accel_deg_s2", 5.0, 80.0, 0.18),
    TuneSpec("tracking_trajectory.max_pan_jerk_deg_s3", 10.0, 400.0, 0.20),
    TuneSpec("tracking_trajectory.max_tilt_jerk_deg_s3", 10.0, 250.0, 0.20),
    TuneSpec("tracker_control.deadband_pan_deg", 0.01, 0.60, 0.18),
    TuneSpec("tracker_control.deadband_tilt_deg", 0.01, 0.80, 0.18),
    TuneSpec("tracker_control.release_deadband_pan_deg", 0.01, 0.80, 0.18),
    TuneSpec("tracker_control.release_deadband_tilt_deg", 0.01, 1.00, 0.18),
    TuneSpec("tracker_control.min_command_delta_deg", 0.001, 0.10, 0.18),
    TuneSpec("tracker_control.min_feedback_delta_deg", 0.001, 0.20, 0.18),
)


@dataclass
class TrialSample:
    t_rel_sec: float
    pan_error_deg: float
    tilt_error_deg: float
    pan_velocity_deg_s: float
    tilt_velocity_deg_s: float
    tracker_mode: str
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
    mean_mount_speed_deg_s: float
    sign_flips: int
    sample_count: int
    loss: bool = False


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


class SharedState:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._tracker_payload: Optional[dict[str, Any]] = None
        self._tracker_rx_monotonic: float = 0.0
        self._status_payload: Optional[dict[str, Any]] = None
        self._status_rx_monotonic: float = 0.0

    def update_tracker(self, payload: dict[str, Any]) -> None:
        with self._lock:
            self._tracker_payload = dict(payload)
            self._tracker_rx_monotonic = time.monotonic()

    def update_status(self, payload: dict[str, Any]) -> None:
        with self._lock:
            self._status_payload = dict(payload)
            self._status_rx_monotonic = time.monotonic()

    def snapshot(self) -> tuple[Optional[dict[str, Any]], float, Optional[dict[str, Any]], float]:
        with self._lock:
            tracker = dict(self._tracker_payload) if self._tracker_payload is not None else None
            status = dict(self._status_payload) if self._status_payload is not None else None
            return tracker, float(self._tracker_rx_monotonic), status, float(self._status_rx_monotonic)


class RawTrackerListener:
    def __init__(self, cfg: AppConfig, state: SharedState) -> None:
        self._cfg = cfg
        self._state = state
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="live-autotune-tracker-rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def _run(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
            try:
                sock.bind((str(self._cfg.tracker_telemetry.group_addr), int(self._cfg.tracker_telemetry.port)))
            except OSError:
                sock.bind(("", int(self._cfg.tracker_telemetry.port)))
            group = socket.inet_aton(str(self._cfg.tracker_telemetry.group_addr))
            iface = str(self._cfg.tracker_telemetry.iface or self._cfg.transport.iface).strip()
            mreq = group + (socket.inet_aton(iface) if iface else struct.pack("=I", socket.INADDR_ANY))
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.25)
            while not self._stop.is_set():
                try:
                    data, _ = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                except OSError:
                    if not self._stop.is_set():
                        raise
                    return
                try:
                    payload = json.loads(data.decode("utf-8"))
                except Exception:
                    continue
                if str(payload.get("type") or "").strip() != "tracker_telemetry":
                    continue
                self._state.update_tracker(payload)
        finally:
            try:
                sock.close()
            except Exception:
                pass


class WcsStatusListener:
    def __init__(self, cfg: AppConfig, structs: TelemetryStructs, state: SharedState) -> None:
        self._cfg = cfg
        self._structs = structs
        self._state = state
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="live-autotune-status-rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def _run(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
            try:
                sock.bind((str(self._cfg.wcs_status_multicast.group_addr), int(self._cfg.wcs_status_multicast.port)))
            except OSError:
                sock.bind(("", int(self._cfg.wcs_status_multicast.port)))
            group = socket.inet_aton(str(self._cfg.wcs_status_multicast.group_addr))
            iface = str(self._cfg.wcs_status_multicast.iface).strip()
            mreq = group + (socket.inet_aton(iface) if iface else struct.pack("=I", socket.INADDR_ANY))
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.25)
            while not self._stop.is_set():
                try:
                    data, _ = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                except OSError:
                    if not self._stop.is_set():
                        raise
                    return
                try:
                    header, payload = decode_datagram(data, self._structs)
                    if int(header.topic_id) != int(self._cfg.wcs_status_multicast.topic_id):
                        continue
                    body = json.loads(payload.decode("utf-8"))
                except Exception:
                    continue
                if str(((body.get("header") or {}).get("topic")) or "") != "WcsStatus":
                    continue
                self._state.update_status(body)
        finally:
            try:
                sock.close()
            except Exception:
                pass


class WcsPanelHook:
    def __init__(self, cfg: AppConfig) -> None:
        self._cfg = cfg
        self._tx_sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._seq = 0
        self._buttons: dict[str, dict[str, int]] = {}

    def reload_config(self, cfg: AppConfig) -> None:
        self._cfg = cfg
        self.close()
        self.start()

    def start(self) -> None:
        if not bool(self._cfg.panel_io.enabled):
            return
        if self._tx_sock is None:
            self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            ttl = struct.pack("b", 1)
            self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, ttl)
            try:
                self._tx_sock.setsockopt(
                    socket.IPPROTO_IP,
                    socket.IP_MULTICAST_LOOP,
                    1 if bool(self._cfg.panel_io.loopback) else 0,
                )
            except OSError:
                pass
            iface_ip = str(self._cfg.panel_io.iface).strip()
            if iface_ip:
                try:
                    self._tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface_ip))
                except OSError:
                    pass
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._heartbeat_loop, name="live-autotune-panel-tx", daemon=True)
        self._thread.start()
        self._send_snapshot()

    def close(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        if self._tx_sock is not None:
            try:
                self._tx_sock.close()
            except Exception:
                pass
        self._tx_sock = None

    def pulse_park(self, hold_sec: float = 0.35) -> None:
        if not bool(self._cfg.panel_io.enabled):
            raise RuntimeError("panel_io is disabled in config")
        self.publish_input_state(_PANEL_ACTION_IDS["PARK"], "PARK", 1)
        time.sleep(max(0.05, float(hold_sec)))
        self.publish_input_state(_PANEL_ACTION_IDS["PARK"], "PARK", 0)

    def publish_input_state(self, panel_id: int, name: str, value: int, *, section: str = "buttons") -> None:
        normalized_section = str(section or "buttons").strip().lower()
        with self._lock:
            bucket = self._buttons.setdefault(normalized_section, {})
            bucket[str(name)] = {"id": int(panel_id), "value": 1 if int(value) else 0}
        self._send_snapshot()

    def _heartbeat_loop(self) -> None:
        period_sec = max(0.25, min(1.0, float(self._cfg.panel_io.staleness_ms) / 3000.0))
        while not self._stop.wait(period_sec):
            self._send_snapshot()

    def _send_snapshot(self) -> None:
        if self._tx_sock is None:
            return
        with self._lock:
            self._seq += 1
            payload = {
                "type": "button_led_snapshot",
                "channel": "button_led",
                "seq": int(self._seq),
                "direction": "tx",
                "source": "live_static_autotuner",
                "buttons": dict(self._buttons.get("buttons", {})),
                "switches": dict(self._buttons.get("switches", {})),
                "knobs": dict(self._buttons.get("knobs", {})),
            }
        self._tx_sock.sendto(
            json.dumps(payload, separators=(",", ":")).encode("utf-8"),
            (str(self._cfg.panel_io.group_addr), int(self._cfg.panel_io.port)),
        )


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


def _now_ms() -> int:
    return int(time.time() * 1000)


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


def _mirror_static_profile(cfg: AppConfig) -> None:
    cfg.tracker_profile_selection.mode = "manual"
    cfg.tracker_profile_selection.manual_profile = "static"
    static_profile = cfg.tracker_profiles.static
    cfg.tracker_control = deepcopy(static_profile.tracker_control)


def _make_backup_path(config_path: Path) -> Path:
    return config_path.with_suffix(config_path.suffix + ".live_autotune.backup")


def _beep() -> None:
    try:
        import winsound

        winsound.Beep(1400, 300)
        winsound.Beep(1000, 350)
        return
    except Exception:
        pass
    print("\a", end="", flush=True)


def _confirm(prompt: str) -> bool:
    while True:
        answer = input(f"{prompt} [Enter=yes, q=quit]: ").strip().lower()
        if answer in ("", "y", "yes"):
            return True
        if answer in ("q", "quit", "n", "no"):
            return False


def _ready_diagnostics(state: SharedState) -> str:
    tracker, tracker_rx, status, status_rx = state.snapshot()
    now = time.monotonic()
    tracker_age = f"{(now - tracker_rx):.2f}s" if tracker is not None and tracker_rx > 0.0 else "missing"
    status_age = f"{(now - status_rx):.2f}s" if status is not None and status_rx > 0.0 else "missing"
    tracker_valid = None if tracker is None else tracker.get("tracker_valid")
    tracker_status = "" if tracker is None else str(tracker.get("tracker_status") or "").upper().strip()
    tracker_mode = "" if status is None else str((((status.get("control") or {}).get("tracker_mode")) or "")).upper().strip()
    return (
        f"tracker_age={tracker_age} tracker_valid={tracker_valid} tracker_status={tracker_status or '-'} "
        f"status_age={status_age} tracker_mode={tracker_mode or '-'}"
    )


def _wait_until_tracker_ready(state: SharedState, timeout_sec: float, status_label: str) -> None:
    while True:
        if _wait_for_tracker_ready(state, timeout_sec=float(timeout_sec)):
            return
        print(f"{status_label}: tracker still not ready; waiting...")
        print(_ready_diagnostics(state))
        time.sleep(0.5)


def _wait_for_tracker_ready(state: SharedState, timeout_sec: float) -> bool:
    deadline = time.monotonic() + max(0.1, float(timeout_sec))
    while time.monotonic() < deadline:
        tracker, tracker_rx, status, status_rx = state.snapshot()
        tracker_fresh = tracker is not None and (time.monotonic() - tracker_rx) <= 1.5
        status_fresh = status is not None and (time.monotonic() - status_rx) <= 1.5
        if tracker_fresh:
            tracker_valid = tracker.get("tracker_valid")
            tracker_status = str(tracker.get("tracker_status") or "").upper().strip()
            if tracker_valid is False or tracker_status in INVALID_TRACKER_STATUSES:
                time.sleep(0.1)
                continue
            if status_fresh:
                tracker_mode = str((((status or {}).get("control") or {}).get("tracker_mode")) or "").upper().strip()
                if tracker_mode in INVALID_WCS_TRACKER_MODES:
                    time.sleep(0.1)
                    continue
            if tracker_valid is not False:
                return True
        time.sleep(0.1)
    return False


def _axis_actual_deg(status: dict[str, Any], axis: str) -> Optional[float]:
    try:
        return float(((status.get("axes") or {}).get(axis.lower()) or {}).get("actual_deg"))
    except Exception:
        return None


def _axis_velocity_deg_s(status: dict[str, Any], axis: str) -> float:
    try:
        return float((((status.get("axes") or {}).get(axis.lower()) or {}).get("velocity_deg_s")) or 0.0)
    except Exception:
        return 0.0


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


def _score_samples(samples: list[TrialSample], loss: bool) -> TrialScore:
    pan_errors = [float(s.pan_error_deg) for s in samples]
    tilt_errors = [float(s.tilt_error_deg) for s in samples]
    pan_abs = [abs(v) for v in pan_errors]
    tilt_abs = [abs(v) for v in tilt_errors]
    pan_rmse = math.sqrt(sum(v * v for v in pan_errors) / max(1, len(pan_errors)))
    tilt_rmse = math.sqrt(sum(v * v for v in tilt_errors) / max(1, len(tilt_errors)))
    speed_mean = statistics.fmean(abs(s.pan_velocity_deg_s) + abs(s.tilt_velocity_deg_s) for s in samples) if samples else 0.0
    flips = _sign_flips(pan_errors) + _sign_flips(tilt_errors)
    insufficient_samples = len(samples) < 20
    total = (
        (3.0 * pan_rmse)
        + (3.0 * tilt_rmse)
        + (1.5 * statistics.fmean(pan_abs) if pan_abs else 0.0)
        + (1.5 * statistics.fmean(tilt_abs) if tilt_abs else 0.0)
        + _p95(pan_abs)
        + _p95(tilt_abs)
        + (0.20 * speed_mean)
        + (0.35 * flips)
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
        loss=bool(loss),
    )


class LiveStaticAutoTuner:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.config_path = Path(args.config).resolve()
        self.results_path = Path(args.results).resolve() if args.results else (self.config_path.parent / "live_static_autotune_results.json")
        self.structs = TelemetryStructs.load_from_file(str(REPO_ROOT / "multicast_telemetry_structs.json"))
        self.cfg = AppConfig.load(str(self.config_path))
        self.base_cfg = deepcopy(self.cfg)
        self.state = SharedState()
        self.tracker_listener = RawTrackerListener(self.cfg, self.state)
        self.status_listener = WcsStatusListener(self.cfg, self.structs, self.state)
        self.panel_hook = WcsPanelHook(self.cfg)
        self.rng = random.Random(int(args.seed))
        self.best_score: Optional[TrialScore] = None
        self.best_candidate: Optional[dict[str, float]] = None
        self.results: list[dict[str, Any]] = []
        self.param_names = [spec.path for spec in STATIC_TUNE_SPECS]

    def run(self) -> int:
        backup_path = _make_backup_path(self.config_path)
        backup_path.write_text(self.config_path.read_text(encoding="utf-8"), encoding="utf-8")
        print(f"Backup saved to {backup_path}")
        self.tracker_listener.start()
        self.status_listener.start()
        self.panel_hook.start()
        try:
            baseline = AppConfig.load(str(self.config_path))
            _mirror_static_profile(baseline)
            baseline.tracking_friction.enable_friction_compensation = True
            self._write_config(baseline)
            self.home_mount_zero_zero()
            print("Waiting for static target lock on baseline...")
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
                print("Best candidate written back to config.ini")
            self._persist_results()
            return 0
        finally:
            self.tracker_listener.stop()
            self.status_listener.stop()
            self.panel_hook.close()

    def home_mount_zero_zero(self) -> None:
        print("Homing mount to 0,0 ...")
        try:
            self.panel_hook.pulse_park()
        except Exception as exc:
            print(f"Failed to issue PARK through WCS panel transport: {exc}")
            _beep()
            if not _confirm("Manually home the mount to 0,0, then continue?"):
                raise RuntimeError("Mount homing aborted by operator.") from exc
            return
        deadline = time.monotonic() + max(5.0, float(self.args.home_timeout))
        while time.monotonic() < deadline:
            _tracker, _tracker_rx, status, status_rx = self.state.snapshot()
            if status is None or (time.monotonic() - status_rx) > 1.5:
                time.sleep(0.1)
                continue
            pan_actual = _axis_actual_deg(status, "PAN")
            tilt_actual = _axis_actual_deg(status, "TILT")
            pan_moving = bool((((status.get("axes") or {}).get("pan")) or {}).get("moving", False))
            tilt_moving = bool((((status.get("axes") or {}).get("tilt")) or {}).get("moving", False))
            if (
                pan_actual is not None
                and tilt_actual is not None
                and abs(float(pan_actual)) <= float(self.args.home_tolerance_deg)
                and abs(float(tilt_actual)) <= float(self.args.home_tolerance_deg)
                and not pan_moving
                and not tilt_moving
            ):
                print("Mount homed.")
                return
            time.sleep(0.1)
        _beep()
        print("Home wait timed out on WCS status feedback.")
        if not _confirm("Confirm the mount is at 0,0 and stationary, then continue?"):
            raise RuntimeError("Mount home confirmation rejected by operator.")

    def _write_config(self, cfg: AppConfig) -> None:
        cfg.save(str(self.config_path))
        self.cfg = AppConfig.load(str(self.config_path))
        self.panel_hook.reload_config(self.cfg)

    def _candidate_from_cfg(self, cfg: AppConfig) -> dict[str, float]:
        values: dict[str, float] = {}
        for spec in STATIC_TUNE_SPECS:
            values[spec.path] = float(_nested_attr_get(cfg, spec.path))
        return values

    def _candidate_to_vector(self, candidate: dict[str, float]) -> list[float]:
        return [float(candidate[name]) for name in self.param_names]

    def _vector_to_candidate(self, vector: list[float]) -> dict[str, float]:
        candidate = {name: float(value) for name, value in zip(self.param_names, vector)}
        if candidate["tracker_control.release_deadband_pan_deg"] < candidate["tracker_control.deadband_pan_deg"]:
            candidate["tracker_control.release_deadband_pan_deg"] = candidate["tracker_control.deadband_pan_deg"]
        if candidate["tracker_control.release_deadband_tilt_deg"] < candidate["tracker_control.deadband_tilt_deg"]:
            candidate["tracker_control.release_deadband_tilt_deg"] = candidate["tracker_control.deadband_tilt_deg"]
        return candidate

    def _apply_candidate(self, cfg: AppConfig, candidate: dict[str, float]) -> None:
        _mirror_static_profile(cfg)
        cfg.tracking_friction.enable_friction_compensation = True
        for path, value in candidate.items():
            _nested_attr_set(cfg, path, float(value))
        static_tc = cfg.tracker_profiles.static.tracker_control
        live_tc = cfg.tracker_control
        for attr in (
            "deadband_pan_deg",
            "deadband_tilt_deg",
            "release_deadband_pan_deg",
            "release_deadband_tilt_deg",
            "min_command_delta_deg",
            "min_feedback_delta_deg",
            "feedback_timeout_ms",
            "max_step_pan_deg",
            "max_step_tilt_deg",
            "max_rate_pan_deg_s",
            "max_rate_tilt_deg_s",
            "ff_gain_pan",
            "ff_gain_tilt",
            "velocity_filter_alpha",
            "error_filter_alpha",
            "prediction_lookahead_ms",
            "require_feedback_advance",
        ):
            setattr(static_tc, attr, getattr(live_tc, attr))

    def _build_optimizer(self, center: dict[str, float]) -> BoundedCmaEs:
        lower = [float(spec.low) for spec in STATIC_TUNE_SPECS]
        upper = [float(spec.high) for spec in STATIC_TUNE_SPECS]
        sigma = [max(1e-6, (float(spec.high) - float(spec.low)) * float(spec.sigma_frac)) for spec in STATIC_TUNE_SPECS]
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
        self.home_mount_zero_zero()
        print(f"{label}: waiting for static target lock after homing...")
        _wait_until_tracker_ready(self.state, float(self.args.ready_timeout), label)
        start = time.monotonic()
        deadline = start + float(self.args.trial_duration_sec)
        samples: list[TrialSample] = []
        loss = False
        while time.monotonic() < deadline:
            tracker, tracker_rx, status, status_rx = self.state.snapshot()
            now = time.monotonic()
            tracker_fresh = tracker is not None and (now - tracker_rx) <= 1.5
            status_fresh = status is not None and (now - status_rx) <= 1.5
            if tracker_fresh:
                tracker_valid_raw = tracker.get("tracker_valid", True)
                tracker_valid = tracker_valid_raw is not False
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
                pan_error = float(pan_error_raw)
                tilt_error = float(tilt_error_raw)
                samples.append(
                    TrialSample(
                        t_rel_sec=float(now - start),
                        pan_error_deg=pan_error,
                        tilt_error_deg=tilt_error,
                        pan_velocity_deg_s=_axis_velocity_deg_s(status or {}, "PAN"),
                        tilt_velocity_deg_s=_axis_velocity_deg_s(status or {}, "TILT"),
                        tracker_mode=tracker_mode,
                        tracker_valid=tracker_valid,
                    )
                )
            time.sleep(max(0.01, float(self.args.sample_period_sec)))
        if loss:
            _beep()
            print(f"{label}: target lost, trial aborted.")
            if not _confirm("Reacquire target and continue autotuning?"):
                return None
        score = _score_samples(samples, loss=loss)
        self.results.append(
            {
                "trial_index": int(trial_index),
                "label": label,
                "loss": bool(loss),
                "score": score.__dict__,
                "candidate": dict(candidate),
                "timestamp_ms": _now_ms(),
            }
        )
        return score

    def _persist_results(self) -> None:
        self.results_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "config_path": str(self.config_path),
            "search_method": "cma_es",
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
            f"sign_flips={score.sign_flips} samples={score.sample_count} loss={score.loss}"
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="External live static-target autotuner for WCS. Homes to 0,0, forces the static profile, "
        "perturbs low-speed tracking parameters, and scores live trials on a real stationary target."
    )
    parser.add_argument("--config", default="config.ini", help="Path to config.ini")
    parser.add_argument("--iterations", type=int, default=20, help="Number of Monte Carlo live trials after baseline")
    parser.add_argument("--population-size", type=int, default=6, help="CMA-ES population size per generation")
    parser.add_argument("--trial-duration-sec", type=float, default=12.0, help="Timed data capture window per trial")
    parser.add_argument("--sample-period-sec", type=float, default=0.05, help="Sampling period while scoring a trial")
    parser.add_argument("--home-timeout", type=float, default=20.0, help="Max seconds to wait for home completion")
    parser.add_argument("--home-tolerance-deg", type=float, default=0.25, help="Home success tolerance")
    parser.add_argument("--ready-timeout", type=float, default=10.0, help="Max seconds to wait for tracker/status readiness")
    parser.add_argument("--results", default="", help="Optional JSON results path")
    parser.add_argument("--seed", type=int, default=11, help="Random seed for reproducible candidate sampling")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    tuner = LiveStaticAutoTuner(args)
    return tuner.run()


if __name__ == "__main__":
    raise SystemExit(main())
