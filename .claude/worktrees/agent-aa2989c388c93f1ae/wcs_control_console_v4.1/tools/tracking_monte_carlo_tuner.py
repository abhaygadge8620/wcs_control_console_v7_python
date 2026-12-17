from __future__ import annotations

import argparse
from copy import deepcopy
from dataclasses import dataclass
import math
from pathlib import Path
import random
import statistics
import sys
from typing import Iterable

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.config import AppConfig
from wcs_hmi.tracking import MountAxisFeedback, TrackingController, TrackingInputSample


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


def _wrap_if_pan(axis: str, value: float) -> float:
    return wrap_m180_180(value) if axis == "PAN" else float(value)


def _angle_error(axis: str, target_deg: float, actual_deg: float) -> float:
    error = float(target_deg) - float(actual_deg)
    return wrap_m180_180(error) if axis == "PAN" else error


@dataclass
class AxisCandidate:
    kp: float
    kd: float
    alpha: float
    beta: float
    gamma: float


@dataclass
class Scenario:
    duration_sec: float
    dt_sec: float
    initial_pan_mount_deg: float
    initial_tilt_mount_deg: float
    pan_segments: list[tuple[float, float]]
    tilt_segments: list[tuple[float, float]]
    tracker_noise_deg: float
    target_loss_window: tuple[float, float] | None
    tracker_latency_sec: float
    mount_time_constant_sec_pan: float
    mount_time_constant_sec_tilt: float


@dataclass
class ScenarioScore:
    total: float
    pan_rmse_deg: float
    tilt_rmse_deg: float
    pan_p95_deg: float
    tilt_p95_deg: float
    diverged: bool
    peak_pan_error_deg: float
    peak_tilt_error_deg: float


def _piecewise_profile(
    rng: random.Random,
    *,
    axis: str,
    total_time: float,
    min_angle_deg: float,
    max_angle_deg: float,
    max_rate_deg_s: float,
) -> list[tuple[float, float]]:
    if axis == "PAN":
        angle_bounds = (max(-70.0, min_angle_deg), min(70.0, max_angle_deg))
    else:
        angle_bounds = (max(-25.0, min_angle_deg), min(55.0, max_angle_deg))
    rate_choices = [
        0.0,
        0.10 * max_rate_deg_s,
        0.20 * max_rate_deg_s,
        0.35 * max_rate_deg_s,
        0.50 * max_rate_deg_s,
        0.70 * max_rate_deg_s,
    ]
    segments: list[tuple[float, float]] = []
    t = 0.0
    angle = rng.uniform(*angle_bounds)
    while t < total_time:
        segment_dt = rng.uniform(0.35, 1.1)
        rate = rng.choice(rate_choices)
        if rng.random() < 0.5:
            rate *= -1.0
        next_t = min(total_time, t + segment_dt)
        angle = _clamp(angle + (rate * (next_t - t)), angle_bounds[0], angle_bounds[1])
        segments.append((next_t, angle))
        t = next_t
        if rng.random() < 0.20:
            hold_t = min(total_time, t + rng.uniform(0.15, 0.45))
            segments.append((hold_t, angle))
            t = hold_t
    if not segments or segments[-1][0] < total_time:
        segments.append((total_time, angle))
    return segments


def _sample_profile(segments: list[tuple[float, float]], t: float) -> float:
    previous_t = 0.0
    previous_angle = segments[0][1] if segments else 0.0
    for end_t, end_angle in segments:
        if t <= end_t:
            span = max(1e-6, end_t - previous_t)
            frac = _clamp((t - previous_t) / span, 0.0, 1.0)
            return previous_angle + ((end_angle - previous_angle) * frac)
        previous_t = end_t
        previous_angle = end_angle
    return previous_angle


def _make_scenarios(rng: random.Random, cfg: AppConfig, count: int) -> list[Scenario]:
    scenarios: list[Scenario] = []
    pan_limits = cfg.drive_pan
    tilt_limits = cfg.drive_tilt
    max_pan_rate = max(1.0, float(cfg.tracking_trajectory.max_pan_rate_deg_s))
    max_tilt_rate = max(1.0, float(cfg.tracking_trajectory.max_tilt_rate_deg_s))
    for _ in range(count):
        duration_sec = rng.uniform(2.5, 4.5)
        dt_sec = rng.choice([0.02, 0.025, 0.03, 0.04])
        loss_window = None
        if rng.random() < 0.35:
            start = rng.uniform(0.6, max(0.8, duration_sec - 1.0))
            end = min(duration_sec - 0.1, start + rng.uniform(0.15, 0.45))
            loss_window = (start, end)
        scenarios.append(
            Scenario(
                duration_sec=duration_sec,
                dt_sec=dt_sec,
                initial_pan_mount_deg=rng.uniform(max(-30.0, float(pan_limits.min_deg)), min(30.0, float(pan_limits.max_deg))),
                initial_tilt_mount_deg=rng.uniform(max(-15.0, float(tilt_limits.min_deg)), min(25.0, float(tilt_limits.max_deg))),
                pan_segments=_piecewise_profile(
                    rng,
                    axis="PAN",
                    total_time=duration_sec,
                    min_angle_deg=float(pan_limits.min_deg),
                    max_angle_deg=float(pan_limits.max_deg),
                    max_rate_deg_s=max_pan_rate,
                ),
                tilt_segments=_piecewise_profile(
                    rng,
                    axis="TILT",
                    total_time=duration_sec,
                    min_angle_deg=float(tilt_limits.min_deg),
                    max_angle_deg=float(tilt_limits.max_deg),
                    max_rate_deg_s=max_tilt_rate,
                ),
                tracker_noise_deg=rng.uniform(0.0, 0.35),
                target_loss_window=loss_window,
                tracker_latency_sec=rng.uniform(0.03, 0.12),
                mount_time_constant_sec_pan=rng.uniform(0.08, 0.22),
                mount_time_constant_sec_tilt=rng.uniform(0.10, 0.28),
            )
        )
    return scenarios


def _latency_buffer_size(latency_sec: float, dt_sec: float) -> int:
    return max(1, int(round(max(0.0, latency_sec) / max(dt_sec, 1e-3))))


def _apply_candidate(cfg: AppConfig, pan: AxisCandidate, tilt: AxisCandidate) -> AppConfig:
    tuned = deepcopy(cfg)
    tuned.tracking_outer_loop.kp_pan = pan.kp
    tuned.tracking_outer_loop.kd_pan = pan.kd
    tuned.tracking_outer_loop.kp_tilt = tilt.kp
    tuned.tracking_outer_loop.kd_tilt = tilt.kd
    tuned.tracking_estimator.alpha_pan = pan.alpha
    tuned.tracking_estimator.beta_pan = pan.beta
    tuned.tracking_estimator.gamma_pan = pan.gamma
    tuned.tracking_estimator.alpha_tilt = tilt.alpha
    tuned.tracking_estimator.beta_tilt = tilt.beta
    tuned.tracking_estimator.gamma_tilt = tilt.gamma
    # The Monte Carlo search should tune the closed-loop controller itself,
    # not optimize around the runtime divergence trip logic.
    tuned.tracking_loss.divergence_error_deg = 0.0
    return tuned


def _sample_axis_candidate(rng: random.Random, base: AxisCandidate, axis: str) -> AxisCandidate:
    if axis == "PAN":
        kp_range = (0.25, 1.6)
        kd_range = (0.05, 0.55)
        alpha_range = (0.35, 0.90)
        beta_range = (0.05, 0.45)
        gamma_range = (0.01, 0.18)
    else:
        kp_range = (0.20, 1.5)
        kd_range = (0.04, 0.50)
        alpha_range = (0.35, 0.90)
        beta_range = (0.05, 0.40)
        gamma_range = (0.01, 0.18)
    if rng.random() < 0.20:
        return base
    return AxisCandidate(
        kp=rng.uniform(*kp_range),
        kd=rng.uniform(*kd_range),
        alpha=rng.uniform(*alpha_range),
        beta=rng.uniform(*beta_range),
        gamma=rng.uniform(*gamma_range),
    )


def _p95(values: Iterable[float]) -> float:
    ordered = sorted(float(v) for v in values)
    if not ordered:
        return 0.0
    idx = int(round(0.95 * (len(ordered) - 1)))
    return float(ordered[idx])


def _run_scenario(cfg: AppConfig, scenario: Scenario) -> ScenarioScore:
    controller = TrackingController(cfg)
    pan_mount = float(scenario.initial_pan_mount_deg)
    tilt_mount = float(scenario.initial_tilt_mount_deg)
    pan_rate = 0.0
    tilt_rate = 0.0
    tracker_queue_pan: list[float] = []
    tracker_queue_tilt: list[float] = []
    latency_steps = _latency_buffer_size(scenario.tracker_latency_sec, scenario.dt_sec)
    pan_errors: list[float] = []
    tilt_errors: list[float] = []
    diverged = False

    for step in range(int(scenario.duration_sec / scenario.dt_sec) + 1):
        t = step * scenario.dt_sec
        actual_pan_los = _sample_profile(scenario.pan_segments, t)
        actual_tilt_los = _sample_profile(scenario.tilt_segments, t)

        tracker_queue_pan.append(actual_pan_los)
        tracker_queue_tilt.append(actual_tilt_los)
        delayed_pan_los = tracker_queue_pan.pop(0) if len(tracker_queue_pan) > latency_steps else tracker_queue_pan[0]
        delayed_tilt_los = tracker_queue_tilt.pop(0) if len(tracker_queue_tilt) > latency_steps else tracker_queue_tilt[0]

        tracker_valid = True
        tracker_confidence = 1.0
        if scenario.target_loss_window is not None and scenario.target_loss_window[0] <= t <= scenario.target_loss_window[1]:
            tracker_valid = False
            tracker_confidence = 0.0

        pan_camera_error = _angle_error("PAN", delayed_pan_los, pan_mount) + scenario.tracker_noise_deg * random.uniform(-1.0, 1.0)
        tilt_camera_error = _angle_error("TILT", delayed_tilt_los, tilt_mount) + scenario.tracker_noise_deg * random.uniform(-1.0, 1.0)

        result = controller.update(
            now_sec=t,
            sample=TrackingInputSample(
                timestamp_sec=t,
                pan_camera_error_deg=pan_camera_error,
                tilt_camera_error_deg=tilt_camera_error,
                target_valid=tracker_valid,
                tracker_confidence=tracker_confidence,
            ),
            pan_mount=MountAxisFeedback(angle_deg=pan_mount, rate_deg_s=pan_rate, timestamp_sec=t, stale=False),
            tilt_mount=MountAxisFeedback(angle_deg=tilt_mount, rate_deg_s=tilt_rate, timestamp_sec=t, stale=False),
        )

        pan_target_rate = float(result.pan.trajectory.command_velocity_deg_s)
        tilt_target_rate = float(result.tilt.trajectory.command_velocity_deg_s)
        pan_rate += (pan_target_rate - pan_rate) * _clamp(scenario.dt_sec / scenario.mount_time_constant_sec_pan, 0.0, 1.0)
        tilt_rate += (tilt_target_rate - tilt_rate) * _clamp(scenario.dt_sec / scenario.mount_time_constant_sec_tilt, 0.0, 1.0)
        pan_mount = _wrap_if_pan("PAN", pan_mount + (pan_rate * scenario.dt_sec))
        tilt_mount = _wrap_if_pan("TILT", tilt_mount + (tilt_rate * scenario.dt_sec))
        pan_mount = _clamp(pan_mount, float(cfg.drive_pan.min_deg), float(cfg.drive_pan.max_deg))
        tilt_mount = _clamp(tilt_mount, float(cfg.drive_tilt.min_deg), float(cfg.drive_tilt.max_deg))

        pan_err = abs(_angle_error("PAN", actual_pan_los, pan_mount))
        tilt_err = abs(_angle_error("TILT", actual_tilt_los, tilt_mount))
        pan_errors.append(pan_err)
        tilt_errors.append(tilt_err)
        if result.reason == "TRACK DIVERGING":
            diverged = True

    pan_rmse = math.sqrt(sum(e * e for e in pan_errors) / max(1, len(pan_errors)))
    tilt_rmse = math.sqrt(sum(e * e for e in tilt_errors) / max(1, len(tilt_errors)))
    pan_p95 = _p95(pan_errors)
    tilt_p95 = _p95(tilt_errors)
    peak_pan = max(pan_errors) if pan_errors else 0.0
    peak_tilt = max(tilt_errors) if tilt_errors else 0.0
    total = (
        (2.0 * pan_rmse)
        + (2.0 * tilt_rmse)
        + pan_p95
        + tilt_p95
        + (0.25 * peak_pan)
        + (0.25 * peak_tilt)
        + (150.0 if diverged else 0.0)
    )
    return ScenarioScore(
        total=float(total),
        pan_rmse_deg=float(pan_rmse),
        tilt_rmse_deg=float(tilt_rmse),
        pan_p95_deg=float(pan_p95),
        tilt_p95_deg=float(tilt_p95),
        diverged=bool(diverged),
        peak_pan_error_deg=float(peak_pan),
        peak_tilt_error_deg=float(peak_tilt),
    )


def _evaluate_candidate(cfg: AppConfig, scenarios: list[Scenario]) -> ScenarioScore:
    scores = [_run_scenario(cfg, scenario) for scenario in scenarios]
    return ScenarioScore(
        total=statistics.fmean(s.total for s in scores),
        pan_rmse_deg=statistics.fmean(s.pan_rmse_deg for s in scores),
        tilt_rmse_deg=statistics.fmean(s.tilt_rmse_deg for s in scores),
        pan_p95_deg=statistics.fmean(s.pan_p95_deg for s in scores),
        tilt_p95_deg=statistics.fmean(s.tilt_p95_deg for s in scores),
        diverged=any(s.diverged for s in scores),
        peak_pan_error_deg=max(s.peak_pan_error_deg for s in scores),
        peak_tilt_error_deg=max(s.peak_tilt_error_deg for s in scores),
    )


def _candidate_from_cfg(cfg: AppConfig, axis: str) -> AxisCandidate:
    if axis == "PAN":
        return AxisCandidate(
            kp=float(cfg.tracking_outer_loop.kp_pan),
            kd=float(cfg.tracking_outer_loop.kd_pan),
            alpha=float(cfg.tracking_estimator.alpha_pan),
            beta=float(cfg.tracking_estimator.beta_pan),
            gamma=float(cfg.tracking_estimator.gamma_pan),
        )
    return AxisCandidate(
        kp=float(cfg.tracking_outer_loop.kp_tilt),
        kd=float(cfg.tracking_outer_loop.kd_tilt),
        alpha=float(cfg.tracking_estimator.alpha_tilt),
        beta=float(cfg.tracking_estimator.beta_tilt),
        gamma=float(cfg.tracking_estimator.gamma_tilt),
    )


def _print_candidate(label: str, pan: AxisCandidate, tilt: AxisCandidate, score: ScenarioScore) -> None:
    print(
        f"{label}: total={score.total:.3f} pan_rmse={score.pan_rmse_deg:.3f} "
        f"tilt_rmse={score.tilt_rmse_deg:.3f} pan_p95={score.pan_p95_deg:.3f} "
        f"tilt_p95={score.tilt_p95_deg:.3f} diverged={score.diverged}"
    )
    print(
        "  PAN  "
        f"kp={pan.kp:.4f} kd={pan.kd:.4f} alpha={pan.alpha:.4f} "
        f"beta={pan.beta:.4f} gamma={pan.gamma:.4f}"
    )
    print(
        "  TILT "
        f"kp={tilt.kp:.4f} kd={tilt.kd:.4f} alpha={tilt.alpha:.4f} "
        f"beta={tilt.beta:.4f} gamma={tilt.gamma:.4f}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Monte Carlo tuner for tracking estimator and outer-loop gains.")
    parser.add_argument("--config", default="config.ini")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--scenario-count", type=int, default=28)
    parser.add_argument("--iterations", type=int, default=120)
    parser.add_argument("--apply", action="store_true", help="Write the best values back to the config file.")
    args = parser.parse_args()

    rng = random.Random(args.seed)
    cfg_path = Path(args.config)
    cfg = AppConfig.load(str(cfg_path))
    scenarios = _make_scenarios(rng, cfg, args.scenario_count)

    best_pan = _candidate_from_cfg(cfg, "PAN")
    best_tilt = _candidate_from_cfg(cfg, "TILT")
    best_cfg = _apply_candidate(cfg, best_pan, best_tilt)
    best_score = _evaluate_candidate(best_cfg, scenarios)
    _print_candidate("baseline", best_pan, best_tilt, best_score)

    for iteration in range(1, args.iterations + 1):
        trial_pan = _sample_axis_candidate(rng, best_pan, "PAN")
        trial_tilt = _sample_axis_candidate(rng, best_tilt, "TILT")
        trial_cfg = _apply_candidate(cfg, trial_pan, trial_tilt)
        trial_score = _evaluate_candidate(trial_cfg, scenarios)
        if trial_score.total < best_score.total:
            best_pan = trial_pan
            best_tilt = trial_tilt
            best_score = trial_score
            print(f"improved at iteration {iteration}")
            _print_candidate("best", best_pan, best_tilt, best_score)

    if args.apply:
        tuned_cfg = AppConfig.load(str(cfg_path))
        tuned_cfg.tracking_outer_loop.kp_pan = best_pan.kp
        tuned_cfg.tracking_outer_loop.kd_pan = best_pan.kd
        tuned_cfg.tracking_outer_loop.kp_tilt = best_tilt.kp
        tuned_cfg.tracking_outer_loop.kd_tilt = best_tilt.kd
        tuned_cfg.tracking_estimator.alpha_pan = best_pan.alpha
        tuned_cfg.tracking_estimator.beta_pan = best_pan.beta
        tuned_cfg.tracking_estimator.gamma_pan = best_pan.gamma
        tuned_cfg.tracking_estimator.alpha_tilt = best_tilt.alpha
        tuned_cfg.tracking_estimator.beta_tilt = best_tilt.beta
        tuned_cfg.tracking_estimator.gamma_tilt = best_tilt.gamma
        tuned_cfg.save(str(cfg_path))
        print(f"applied best candidate to {cfg_path}")


if __name__ == "__main__":
    main()
