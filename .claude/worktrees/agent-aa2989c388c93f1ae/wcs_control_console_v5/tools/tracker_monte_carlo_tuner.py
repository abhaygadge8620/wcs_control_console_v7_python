from __future__ import annotations

"""DEPRECATED LEGACY TRACKER PROFILE SYSTEM.
This module/tool is retained for backward compatibility only.
The active production visual-servo scheduler is:
    wcs_hmi.tracking.profiles
    wcs_hmi.tracking.scheduler
Do not add new visual-servo tuning logic here.
"""

import argparse
import copy
import logging
import math
import random
import sys
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools.tracker_config_harness import DT_MS, DT_S, AxisPlant, adaptive_motion_limits, target_bounce
from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.config import AppConfig, TrackerMotionProfileSection
from wcs_hmi.tracker.service import TrackerController

log = logging.getLogger("wcs_hmi.tracker.legacy")

PROFILE_NAMES = ("crawl", "creep", "static", "wobble", "medium", "medium_fast", "fast", "very_fast")


@dataclass
class Scenario:
    family: str
    kind: str
    duration_s: float
    amplitude_deg: float
    speed_deg_s: float
    step_target_deg: float
    noise_std_deg: float
    dropout_prob: float
    age_spike_prob: float
    age_spike_ms: int


@dataclass
class ScenarioResult:
    score: float
    mean_abs_error_deg: float
    p95_abs_error_deg: float
    rms_error_deg: float
    max_abs_error_deg: float
    mean_lag_s: float
    sign_flips: float
    cmd_ratio: float
    timeout_count: float


@dataclass
class CandidateResult:
    score: float
    cfg: AppConfig
    scenario_scores: list[float]


@dataclass
class ProfileCandidateResult:
    profile_name: str
    score: float
    profile: TrackerMotionProfileSection
    scenario_scores: list[float]


def _sample_log_uniform(rng: random.Random, lo: float, hi: float) -> float:
    return math.exp(rng.uniform(math.log(lo), math.log(hi)))


def _profile_section(cfg: AppConfig, profile_name: str) -> TrackerMotionProfileSection:
    return getattr(cfg.tracker_profiles, str(profile_name).strip().lower())


def _assign_profile_to_runtime_cfg(cfg: AppConfig, profile: TrackerMotionProfileSection) -> AppConfig:
    runtime_cfg = copy.deepcopy(cfg)
    runtime_cfg.tracker_control = copy.deepcopy(profile.tracker_control)
    runtime_cfg.tracker_adaptive_drive = copy.deepcopy(profile.tracker_adaptive_drive)
    runtime_cfg.drive_pan.velocity = float(profile.drive_pan_velocity)
    runtime_cfg.drive_pan.accel = float(profile.drive_pan_accel)
    runtime_cfg.drive_pan.decel = float(profile.drive_pan_decel)
    runtime_cfg.drive_tilt.velocity = float(profile.drive_tilt_velocity)
    runtime_cfg.drive_tilt.accel = float(profile.drive_tilt_accel)
    runtime_cfg.drive_tilt.decel = float(profile.drive_tilt_decel)
    return runtime_cfg


def _sample_global_config(base: AppConfig, rng: random.Random, *, tune_drive_pan: bool) -> AppConfig:
    cfg = copy.deepcopy(base)
    tc = cfg.tracker_control
    ta = cfg.tracker_adaptive_drive

    tc.deadband_pan_deg = rng.uniform(0.02, 0.18)
    tc.release_deadband_pan_deg = tc.deadband_pan_deg + rng.uniform(0.01, 0.10)
    tc.deadband_tilt_deg = rng.uniform(0.10, 0.60)
    tc.release_deadband_tilt_deg = tc.deadband_tilt_deg + rng.uniform(0.02, 0.20)
    tc.min_command_delta_deg = rng.uniform(0.005, 0.05)
    tc.min_feedback_delta_deg = rng.uniform(0.01, 0.08)
    tc.feedback_timeout_ms = int(rng.uniform(100, 350))
    tc.max_step_pan_deg = rng.uniform(0.25, 3.0)
    tc.max_step_tilt_deg = rng.uniform(0.25, 2.0)
    tc.max_rate_pan_deg_s = rng.uniform(2.0, 10.0)
    tc.max_rate_tilt_deg_s = rng.uniform(1.5, 8.0)
    tc.ff_gain_pan = rng.uniform(0.4, 3.0)
    tc.ff_gain_tilt = rng.uniform(0.1, 1.5)
    tc.velocity_filter_alpha = rng.uniform(0.15, 0.75)
    tc.error_filter_alpha = rng.uniform(0.15, 0.75)
    tc.prediction_lookahead_ms = int(rng.uniform(10, 120))
    tc.require_feedback_advance = True

    ta.enabled = True
    ta.velocity_min_scale = rng.uniform(0.55, 1.0)
    ta.velocity_max_scale = rng.uniform(max(ta.velocity_min_scale, 1.0), 2.0)
    ta.accel_min_scale = rng.uniform(0.55, 1.0)
    ta.accel_max_scale = rng.uniform(max(ta.accel_min_scale, 1.0), 2.0)
    ta.error_low_deg = rng.uniform(0.10, 1.0)
    ta.error_high_deg = rng.uniform(max(ta.error_low_deg + 0.2, 1.2), 6.0)
    ta.catchup_error_deg = rng.uniform(max(ta.error_low_deg, 0.3), 3.0)
    ta.velocity_catchup_frac = rng.uniform(0.30, 0.95)

    if tune_drive_pan:
        cfg.drive_pan.velocity = rng.uniform(4.0, 12.0)
        cfg.drive_pan.accel = rng.uniform(4.0, 18.0)
        cfg.drive_pan.decel = rng.uniform(4.0, 18.0)
    return cfg


def _sample_profile(profile_name: str, base: TrackerMotionProfileSection, rng: random.Random) -> TrackerMotionProfileSection:
    family = str(profile_name).strip().lower()
    profile = copy.deepcopy(base)
    tc = profile.tracker_control
    ta = profile.tracker_adaptive_drive

    if family == "crawl":
        drive_velocity = (0.8, 5.5)
        drive_accel = (1.0, 9.0)
        deadband_pan = (0.08, 0.40)
        deadband_tilt = (0.18, 1.20)
        min_cmd = (0.008, 0.12)
        max_step_pan = (0.06, 0.90)
        max_step_tilt = (0.04, 0.35)
        max_rate_pan = (0.3, 3.8)
        max_rate_tilt = (0.2, 1.8)
        ff_pan = (0.0, 0.8)
        ff_tilt = (0.0, 0.4)
        lookahead = (0, 60)
        adaptive_vmax = 1.2
        adaptive_amax = 1.3
        adaptive_ehigh = 4.0
        adaptive_catchup = 2.2
    elif family == "creep":
        drive_velocity = (1.2, 8.0)
        drive_accel = (1.5, 12.0)
        deadband_pan = (0.06, 0.30)
        deadband_tilt = (0.15, 0.95)
        min_cmd = (0.007, 0.10)
        max_step_pan = (0.10, 1.20)
        max_step_tilt = (0.06, 0.45)
        max_rate_pan = (0.6, 4.8)
        max_rate_tilt = (0.4, 2.4)
        ff_pan = (0.0, 1.0)
        ff_tilt = (0.0, 0.5)
        lookahead = (0, 70)
        adaptive_vmax = 1.35
        adaptive_amax = 1.45
        adaptive_ehigh = 4.5
        adaptive_catchup = 2.5
    elif family == "static":
        drive_velocity = (0.8, 8.0)
        drive_accel = (1.0, 16.0)
        deadband_pan = (0.05, 0.60)
        deadband_tilt = (0.12, 0.80)
        min_cmd = (0.006, 0.09)
        max_step_pan = (0.10, 1.20)
        max_step_tilt = (0.08, 0.80)
        max_rate_pan = (0.5, 5.0)
        max_rate_tilt = (0.5, 4.0)
        ff_pan = (0.0, 1.1)
        ff_tilt = (0.0, 0.9)
        lookahead = (0, 80)
        adaptive_vmax = 1.8
        adaptive_amax = 1.8
        adaptive_ehigh = 4.5
        adaptive_catchup = 3.0
    elif family == "wobble":
        drive_velocity = (1.5, 12.0)
        drive_accel = (3.0, 24.0)
        deadband_pan = (0.03, 0.35)
        deadband_tilt = (0.08, 0.55)
        min_cmd = (0.005, 0.06)
        max_step_pan = (0.20, 2.00)
        max_step_tilt = (0.15, 1.20)
        max_rate_pan = (1.0, 8.0)
        max_rate_tilt = (1.0, 6.0)
        ff_pan = (0.2, 1.8)
        ff_tilt = (0.05, 1.0)
        lookahead = (15, 100)
        adaptive_vmax = 2.0
        adaptive_amax = 2.0
        adaptive_ehigh = 5.0
        adaptive_catchup = 3.0
    elif family == "medium_fast":
        drive_velocity = (10.0, 28.0)
        drive_accel = (12.0, 48.0)
        deadband_pan = (0.01, 0.16)
        deadband_tilt = (0.04, 0.32)
        min_cmd = (0.003, 0.03)
        max_step_pan = (0.40, 4.20)
        max_step_tilt = (0.18, 2.20)
        max_rate_pan = (4.0, 18.0)
        max_rate_tilt = (2.2, 10.0)
        ff_pan = (0.8, 3.6)
        ff_tilt = (0.15, 1.8)
        lookahead = (20, 180)
        adaptive_vmax = 2.4
        adaptive_amax = 2.5
        adaptive_ehigh = 6.5
        adaptive_catchup = 4.0
    elif family == "fast":
        drive_velocity = (8.0, 35.0)
        drive_accel = (10.0, 60.0)
        deadband_pan = (0.01, 0.18)
        deadband_tilt = (0.05, 0.35)
        min_cmd = (0.003, 0.03)
        max_step_pan = (0.50, 5.00)
        max_step_tilt = (0.25, 3.00)
        max_rate_pan = (5.0, 24.0)
        max_rate_tilt = (3.0, 16.0)
        ff_pan = (0.8, 4.0)
        ff_tilt = (0.2, 2.0)
        lookahead = (30, 200)
        adaptive_vmax = 2.8
        adaptive_amax = 2.8
        adaptive_ehigh = 7.5
        adaptive_catchup = 5.0
    elif family == "very_fast":
        drive_velocity = (14.0, 44.0)
        drive_accel = (18.0, 85.0)
        deadband_pan = (0.005, 0.12)
        deadband_tilt = (0.03, 0.25)
        min_cmd = (0.002, 0.025)
        max_step_pan = (0.55, 6.00)
        max_step_tilt = (0.22, 3.20)
        max_rate_pan = (6.0, 26.0)
        max_rate_tilt = (2.5, 18.0)
        ff_pan = (1.0, 4.8)
        ff_tilt = (0.18, 2.4)
        lookahead = (35, 240)
        adaptive_vmax = 3.0
        adaptive_amax = 3.2
        adaptive_ehigh = 8.0
        adaptive_catchup = 5.5
    else:
        drive_velocity = (4.0, 20.0)
        drive_accel = (5.0, 32.0)
        deadband_pan = (0.02, 0.24)
        deadband_tilt = (0.08, 0.50)
        min_cmd = (0.005, 0.05)
        max_step_pan = (0.25, 3.0)
        max_step_tilt = (0.20, 2.0)
        max_rate_pan = (2.0, 12.0)
        max_rate_tilt = (1.5, 8.0)
        ff_pan = (0.4, 3.0)
        ff_tilt = (0.1, 1.5)
        lookahead = (10, 140)
        adaptive_vmax = 2.0
        adaptive_amax = 2.0
        adaptive_ehigh = 5.5
        adaptive_catchup = 3.0

    tc.deadband_pan_deg = rng.uniform(*deadband_pan)
    tc.release_deadband_pan_deg = tc.deadband_pan_deg + rng.uniform(0.01, max(0.02, tc.deadband_pan_deg * 0.8))
    tc.deadband_tilt_deg = rng.uniform(*deadband_tilt)
    tc.release_deadband_tilt_deg = tc.deadband_tilt_deg + rng.uniform(0.01, max(0.03, tc.deadband_tilt_deg * 0.8))
    tc.min_command_delta_deg = rng.uniform(*min_cmd)
    tc.min_feedback_delta_deg = rng.uniform(0.005, 0.09)
    tc.feedback_timeout_ms = int(rng.uniform(80, 380))
    tc.max_step_pan_deg = rng.uniform(*max_step_pan)
    tc.max_step_tilt_deg = rng.uniform(*max_step_tilt)
    tc.max_rate_pan_deg_s = rng.uniform(*max_rate_pan)
    tc.max_rate_tilt_deg_s = rng.uniform(*max_rate_tilt)
    tc.ff_gain_pan = rng.uniform(*ff_pan)
    tc.ff_gain_tilt = rng.uniform(*ff_tilt)
    tc.velocity_filter_alpha = rng.uniform(0.12, 0.85)
    tc.error_filter_alpha = rng.uniform(0.12, 0.85)
    tc.prediction_lookahead_ms = int(rng.uniform(*lookahead))
    tc.require_feedback_advance = True

    ta.enabled = True
    ta.velocity_min_scale = rng.uniform(0.45, 1.1)
    ta.velocity_max_scale = rng.uniform(max(ta.velocity_min_scale, 0.9), adaptive_vmax)
    ta.accel_min_scale = rng.uniform(0.45, 1.1)
    ta.accel_max_scale = rng.uniform(max(ta.accel_min_scale, 0.9), adaptive_amax)
    ta.error_low_deg = rng.uniform(0.05, 1.0)
    ta.error_high_deg = rng.uniform(max(ta.error_low_deg + 0.15, 0.8), adaptive_ehigh)
    ta.catchup_error_deg = rng.uniform(max(ta.error_low_deg, 0.15), adaptive_catchup)
    ta.velocity_catchup_frac = rng.uniform(0.20, 0.98)

    profile.drive_pan_velocity = rng.uniform(*drive_velocity)
    profile.drive_pan_accel = rng.uniform(*drive_accel)
    profile.drive_pan_decel = rng.uniform(*drive_accel)
    profile.drive_tilt_velocity = rng.uniform(*drive_velocity)
    profile.drive_tilt_accel = rng.uniform(*drive_accel)
    profile.drive_tilt_decel = rng.uniform(*drive_accel)
    return profile


def _build_scenarios(rng: random.Random, count: int, *, family: str) -> list[Scenario]:
    family = str(family).strip().lower()
    scenarios: list[Scenario] = []
    for idx in range(count):
        if family == "crawl":
            step_slot = idx % 2 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(3.0, 7.0),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(0.1, 1.2),
                        noise_std_deg=rng.uniform(0.0, 0.03),
                        dropout_prob=rng.uniform(0.0, 0.008),
                        age_spike_prob=rng.uniform(0.0, 0.008),
                        age_spike_ms=rng.randint(120, 280),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(8.0, 16.0),
                        amplitude_deg=rng.uniform(0.1, 1.0),
                        speed_deg_s=rng.uniform(0.02, 0.15),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.03),
                        dropout_prob=rng.uniform(0.0, 0.008),
                        age_spike_prob=rng.uniform(0.0, 0.008),
                        age_spike_ms=rng.randint(120, 260),
                    )
                )
        elif family == "creep":
            step_slot = idx % 2 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(3.0, 7.0),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(0.15, 2.0),
                        noise_std_deg=rng.uniform(0.0, 0.04),
                        dropout_prob=rng.uniform(0.0, 0.01),
                        age_spike_prob=rng.uniform(0.0, 0.01),
                        age_spike_ms=rng.randint(120, 320),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(8.0, 16.0),
                        amplitude_deg=rng.uniform(0.2, 2.0),
                        speed_deg_s=rng.uniform(0.05, 0.35),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.04),
                        dropout_prob=rng.uniform(0.0, 0.01),
                        age_spike_prob=rng.uniform(0.0, 0.01),
                        age_spike_ms=rng.randint(120, 300),
                    )
                )
        elif family == "static":
            step_slot = idx % 2 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(3.0, 8.0),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(0.2, 3.0),
                        noise_std_deg=rng.uniform(0.0, 0.04),
                        dropout_prob=rng.uniform(0.0, 0.01),
                        age_spike_prob=rng.uniform(0.0, 0.01),
                        age_spike_ms=rng.randint(120, 350),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(6.0, 14.0),
                        amplitude_deg=rng.uniform(0.2, 2.0),
                        speed_deg_s=rng.uniform(0.05, 0.35),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.05),
                        dropout_prob=rng.uniform(0.0, 0.01),
                        age_spike_prob=rng.uniform(0.0, 0.01),
                        age_spike_ms=rng.randint(120, 300),
                    )
                )
        elif family == "wobble":
            scenarios.append(
                Scenario(
                    family=family,
                    kind="bounce",
                    duration_s=rng.uniform(8.0, 18.0),
                    amplitude_deg=rng.uniform(1.0, 8.0),
                    speed_deg_s=rng.uniform(0.10, 1.50),
                    step_target_deg=0.0,
                    noise_std_deg=rng.uniform(0.0, 0.07),
                    dropout_prob=rng.uniform(0.0, 0.02),
                    age_spike_prob=rng.uniform(0.0, 0.015),
                    age_spike_ms=rng.randint(150, 420),
                )
            )
        elif family == "medium_fast":
            step_slot = idx % 4 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(2.5, 5.0),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(6.0, 22.0),
                        noise_std_deg=rng.uniform(0.0, 0.07),
                        dropout_prob=rng.uniform(0.0, 0.02),
                        age_spike_prob=rng.uniform(0.0, 0.015),
                        age_spike_ms=rng.randint(160, 500),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(8.0, 16.0),
                        amplitude_deg=rng.uniform(10.0, 36.0),
                        speed_deg_s=rng.uniform(2.5, 8.5),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.08),
                        dropout_prob=rng.uniform(0.0, 0.02),
                        age_spike_prob=rng.uniform(0.0, 0.018),
                        age_spike_ms=rng.randint(180, 560),
                    )
                )
        elif family == "fast":
            step_slot = idx % 5 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(2.5, 5.0),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(8.0, 25.0),
                        noise_std_deg=rng.uniform(0.0, 0.06),
                        dropout_prob=rng.uniform(0.0, 0.02),
                        age_spike_prob=rng.uniform(0.0, 0.015),
                        age_spike_ms=rng.randint(150, 450),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(8.0, 16.0),
                        amplitude_deg=rng.uniform(15.0, 45.0),
                        speed_deg_s=rng.uniform(5.0, 12.0),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.09),
                        dropout_prob=rng.uniform(0.0, 0.02),
                        age_spike_prob=rng.uniform(0.0, 0.02),
                        age_spike_ms=rng.randint(180, 600),
                    )
                )
        elif family == "very_fast":
            step_slot = idx % 5 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(2.2, 4.5),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(10.0, 30.0),
                        noise_std_deg=rng.uniform(0.0, 0.07),
                        dropout_prob=rng.uniform(0.0, 0.025),
                        age_spike_prob=rng.uniform(0.0, 0.02),
                        age_spike_ms=rng.randint(180, 650),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(8.0, 16.0),
                        amplitude_deg=rng.uniform(18.0, 50.0),
                        speed_deg_s=rng.uniform(7.0, 15.0),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.10),
                        dropout_prob=rng.uniform(0.0, 0.025),
                        age_spike_prob=rng.uniform(0.0, 0.02),
                        age_spike_ms=rng.randint(180, 700),
                    )
                )
        else:
            step_slot = idx % 3 == 0
            if step_slot:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="step",
                        duration_s=rng.uniform(3.0, 5.0),
                        amplitude_deg=0.0,
                        speed_deg_s=0.0,
                        step_target_deg=rng.uniform(4.0, 18.0),
                        noise_std_deg=rng.uniform(0.0, 0.06),
                        dropout_prob=rng.uniform(0.0, 0.02),
                        age_spike_prob=rng.uniform(0.0, 0.01),
                        age_spike_ms=rng.randint(200, 500),
                    )
                )
            else:
                scenarios.append(
                    Scenario(
                        family=family,
                        kind="bounce",
                        duration_s=rng.uniform(8.0, 16.0),
                        amplitude_deg=rng.uniform(8.0, 30.0),
                        speed_deg_s=rng.uniform(0.5, 7.0),
                        step_target_deg=0.0,
                        noise_std_deg=rng.uniform(0.0, 0.08),
                        dropout_prob=rng.uniform(0.0, 0.03),
                        age_spike_prob=rng.uniform(0.0, 0.015),
                        age_spike_ms=rng.randint(180, 550),
                    )
                )
    return scenarios


def _scenario_target(s: Scenario, now_s: float) -> float:
    if s.kind == "step":
        return float(s.step_target_deg) if now_s >= 0.20 else 0.0
    return target_bounce(now_s, amplitude_deg=s.amplitude_deg, speed_deg_s=s.speed_deg_s)


def _scenario_seed(s: Scenario) -> int:
    return hash(
        (
            s.family,
            s.kind,
            round(s.duration_s, 3),
            round(s.amplitude_deg, 3),
            round(s.speed_deg_s, 3),
            round(s.step_target_deg, 3),
            round(s.noise_std_deg, 4),
            round(s.dropout_prob, 4),
            round(s.age_spike_prob, 4),
            s.age_spike_ms,
        )
    )


def simulate_scenario(cfg: AppConfig, s: Scenario, *, family: str) -> ScenarioResult:
    tracker = TrackerController(cfg)
    tracker.set_toggle_button_state(True)
    plant = AxisPlant()
    plant.set_command(
        target_deg=0.0,
        vmax_deg_s=cfg.drive_pan.velocity,
        accel_deg_s2=cfg.drive_pan.accel,
        decel_deg_s2=cfg.drive_pan.decel,
    )

    rng = random.Random(_scenario_seed(s))
    abs_errors: list[float] = []
    signed_errors: list[float] = []
    lag_samples: list[float] = []
    cmd_count = 0
    wait_count = 0
    sign_flips = 0
    timeout_count = 0
    prev_sign = 0
    last_feedback_ms = 0

    for i in range(int(s.duration_s / DT_S)):
        now_ms = i * DT_MS
        now_s = i * DT_S
        desired = _scenario_target(s, now_s)
        ideal_error = wrap_m180_180(desired - plant.pos_deg)
        measured_error = ideal_error + rng.gauss(0.0, s.noise_std_deg)
        dropout = rng.random() < s.dropout_prob
        age_spike = rng.random() < s.age_spike_prob
        tracker_age_ms = s.age_spike_ms if age_spike else max(0, now_ms - last_feedback_ms)
        tracker_state = SimpleNamespace(
            stale=dropout,
            tracker_valid=not dropout,
            tracker_status="TRACKING" if not dropout else "LOST",
            tracker_enable_mode=0 if dropout else 1,
            tracker_pan_offset_deg=None if dropout else measured_error,
            tracker_tilt_offset_deg=None if dropout else 0.0,
            tracker_age_ms=tracker_age_ms,
        )
        pan_feedback_ms = last_feedback_ms if dropout else now_ms
        cmd = tracker.update(
            now_ms=now_ms,
            tracker_state=tracker_state,
            pan_actual_deg=plant.pos_deg,
            tilt_actual_deg=0.0,
            pan_actual_velocity_deg_s=plant.vel_deg_s,
            tilt_actual_velocity_deg_s=0.0,
            pan_feedback_ms=pan_feedback_ms,
            tilt_feedback_ms=pan_feedback_ms,
            pan_drive_cfg=cfg.drive_pan,
            tilt_drive_cfg=cfg.drive_tilt,
        )
        if cmd.track_valid and cmd.pan_target_deg is not None:
            vmax, accel, decel = adaptive_motion_limits(
                cfg,
                target_ui_deg=float(cmd.pan_target_deg),
                actual_deg=plant.pos_deg,
                feedback_vel=plant.vel_deg_s,
            )
            plant.set_command(
                target_deg=float(cmd.pan_target_deg),
                vmax_deg_s=vmax,
                accel_deg_s2=accel,
                decel_deg_s2=decel,
            )
            tracker.note_command_sent(float(cmd.pan_target_deg), 0.0)
            cmd_count += 1
        else:
            wait_count += 1
            if cmd.reason == "TRACKER WAIT":
                timeout_count += 1

        if not dropout:
            last_feedback_ms = now_ms
        plant.step(DT_S)
        post_error = wrap_m180_180(desired - plant.pos_deg)
        abs_errors.append(abs(post_error))
        signed_errors.append(post_error)
        if s.kind == "bounce" and abs(s.speed_deg_s) > 1e-6:
            lag_samples.append(post_error / s.speed_deg_s)
        sign = 1 if post_error > 0.15 else (-1 if post_error < -0.15 else 0)
        if prev_sign != 0 and sign != 0 and sign != prev_sign:
            sign_flips += 1
        if sign != 0:
            prev_sign = sign

    mean_abs = sum(abs_errors) / max(1, len(abs_errors))
    p95 = sorted(abs_errors)[int(0.95 * (len(abs_errors) - 1))]
    rms = math.sqrt(sum(v * v for v in signed_errors) / max(1, len(signed_errors)))
    mean_lag = sum(lag_samples) / max(1, len(lag_samples)) if lag_samples else 0.0
    cmd_ratio = cmd_count / max(1, cmd_count + wait_count)
    max_abs = max(abs_errors) if abs_errors else 0.0
    score = _score_profile_family(
        family,
        mean_abs=mean_abs,
        p95=p95,
        rms=rms,
        max_abs=max_abs,
        mean_lag=mean_lag,
        sign_flips=sign_flips,
        cmd_ratio=cmd_ratio,
        timeout_count=timeout_count,
    )
    return ScenarioResult(
        score=score,
        mean_abs_error_deg=mean_abs,
        p95_abs_error_deg=p95,
        rms_error_deg=rms,
        max_abs_error_deg=max_abs,
        mean_lag_s=mean_lag,
        sign_flips=float(sign_flips),
        cmd_ratio=cmd_ratio,
        timeout_count=float(timeout_count),
    )


def _score_profile_family(
    family: str,
    *,
    mean_abs: float,
    p95: float,
    rms: float,
    max_abs: float,
    mean_lag: float,
    sign_flips: float,
    cmd_ratio: float,
    timeout_count: float,
) -> float:
    family = str(family).strip().lower()
    if family == "crawl":
        return (
            (3.2 * mean_abs)
            + (2.6 * p95)
            + (1.8 * rms)
            + (0.9 * max_abs)
            + (2.5 * abs(mean_lag))
            + (7.5 * sign_flips)
            + (3.5 * max(0.0, 0.25 - cmd_ratio))
            + (0.15 * timeout_count)
        )
    if family == "creep":
        return (
            (3.0 * mean_abs)
            + (2.4 * p95)
            + (1.7 * rms)
            + (0.8 * max_abs)
            + (3.5 * abs(mean_lag))
            + (6.8 * sign_flips)
            + (3.0 * max(0.0, 0.28 - cmd_ratio))
            + (0.14 * timeout_count)
        )
    if family == "static":
        return (
            (2.8 * mean_abs)
            + (2.2 * p95)
            + (1.5 * rms)
            + (0.8 * max_abs)
            + (3.0 * abs(mean_lag))
            + (6.0 * sign_flips)
            + (3.0 * max(0.0, 0.30 - cmd_ratio))
            + (0.12 * timeout_count)
        )
    if family == "wobble":
        return (
            (2.2 * mean_abs)
            + (1.8 * p95)
            + (1.4 * rms)
            + (0.5 * max_abs)
            + (7.0 * abs(mean_lag))
            + (4.5 * sign_flips)
            + (5.0 * max(0.0, 0.55 - cmd_ratio))
            + (0.12 * timeout_count)
        )
    if family == "medium_fast":
        return (
            (1.5 * mean_abs)
            + (1.8 * p95)
            + (1.2 * rms)
            + (0.5 * max_abs)
            + (9.0 * abs(mean_lag))
            + (3.0 * sign_flips)
            + (9.0 * max(0.0, 0.93 - cmd_ratio))
            + (0.11 * timeout_count)
        )
    if family == "fast":
        return (
            (1.2 * mean_abs)
            + (1.8 * p95)
            + (1.2 * rms)
            + (0.5 * max_abs)
            + (13.0 * abs(mean_lag))
            + (3.5 * sign_flips)
            + (11.0 * max(0.0, 0.96 - cmd_ratio))
            + (0.10 * timeout_count)
        )
    if family == "very_fast":
        return (
            (1.0 * mean_abs)
            + (1.7 * p95)
            + (1.1 * rms)
            + (0.5 * max_abs)
            + (15.0 * abs(mean_lag))
            + (3.0 * sign_flips)
            + (13.0 * max(0.0, 0.97 - cmd_ratio))
            + (0.10 * timeout_count)
        )
    return (
        (2.0 * mean_abs)
        + (1.5 * p95)
        + (1.0 * rms)
        + (0.5 * max_abs)
        + (6.0 * abs(mean_lag))
        + (2.5 * sign_flips)
        + (8.0 * max(0.0, 0.90 - cmd_ratio))
        + (0.15 * timeout_count)
    )


def evaluate_candidate(cfg: AppConfig, scenarios: list[Scenario], *, family: str) -> CandidateResult:
    results = [simulate_scenario(cfg, s, family=family) for s in scenarios]
    score = sum(r.score for r in results) / max(1, len(results))
    return CandidateResult(score=score, cfg=cfg, scenario_scores=[r.score for r in results])


def evaluate_profile_candidate(base_cfg: AppConfig, profile_name: str, profile: TrackerMotionProfileSection, scenarios: list[Scenario]) -> ProfileCandidateResult:
    runtime_cfg = _assign_profile_to_runtime_cfg(base_cfg, profile)
    results = [simulate_scenario(runtime_cfg, s, family=profile_name) for s in scenarios]
    score = sum(r.score for r in results) / max(1, len(results))
    return ProfileCandidateResult(
        profile_name=profile_name,
        score=score,
        profile=copy.deepcopy(profile),
        scenario_scores=[r.score for r in results],
    )


def _print_profile(rank: int, result: ProfileCandidateResult) -> None:
    tc = result.profile.tracker_control
    ta = result.profile.tracker_adaptive_drive
    print(f"RANK {rank} score={result.score:.4f}")
    print(f"[tracker_profile_{result.profile_name}]")
    print(f"drive_pan_velocity = {result.profile.drive_pan_velocity:.4f}")
    print(f"drive_pan_accel = {result.profile.drive_pan_accel:.4f}")
    print(f"drive_pan_decel = {result.profile.drive_pan_decel:.4f}")
    print(f"drive_tilt_velocity = {result.profile.drive_tilt_velocity:.4f}")
    print(f"drive_tilt_accel = {result.profile.drive_tilt_accel:.4f}")
    print(f"drive_tilt_decel = {result.profile.drive_tilt_decel:.4f}")
    print(f"deadband_pan_deg = {tc.deadband_pan_deg:.4f}")
    print(f"deadband_tilt_deg = {tc.deadband_tilt_deg:.4f}")
    print(f"release_deadband_pan_deg = {tc.release_deadband_pan_deg:.4f}")
    print(f"release_deadband_tilt_deg = {tc.release_deadband_tilt_deg:.4f}")
    print(f"min_command_delta_deg = {tc.min_command_delta_deg:.4f}")
    print(f"min_feedback_delta_deg = {tc.min_feedback_delta_deg:.4f}")
    print(f"feedback_timeout_ms = {tc.feedback_timeout_ms}")
    print(f"max_step_pan_deg = {tc.max_step_pan_deg:.4f}")
    print(f"max_step_tilt_deg = {tc.max_step_tilt_deg:.4f}")
    print(f"max_rate_pan_deg_s = {tc.max_rate_pan_deg_s:.4f}")
    print(f"max_rate_tilt_deg_s = {tc.max_rate_tilt_deg_s:.4f}")
    print(f"ff_gain_pan = {tc.ff_gain_pan:.4f}")
    print(f"ff_gain_tilt = {tc.ff_gain_tilt:.4f}")
    print(f"velocity_filter_alpha = {tc.velocity_filter_alpha:.4f}")
    print(f"error_filter_alpha = {tc.error_filter_alpha:.4f}")
    print(f"prediction_lookahead_ms = {tc.prediction_lookahead_ms}")
    print(f"require_feedback_advance = {str(tc.require_feedback_advance).lower()}")
    print(f"adaptive_enabled = {str(ta.enabled).lower()}")
    print(f"velocity_min_scale = {ta.velocity_min_scale:.4f}")
    print(f"velocity_max_scale = {ta.velocity_max_scale:.4f}")
    print(f"accel_min_scale = {ta.accel_min_scale:.4f}")
    print(f"accel_max_scale = {ta.accel_max_scale:.4f}")
    print(f"error_low_deg = {ta.error_low_deg:.4f}")
    print(f"error_high_deg = {ta.error_high_deg:.4f}")
    print(f"catchup_error_deg = {ta.catchup_error_deg:.4f}")
    print(f"velocity_catchup_frac = {ta.velocity_catchup_frac:.4f}")
    print()


def _print_candidate(rank: int, result: CandidateResult) -> None:
    tc = result.cfg.tracker_control
    ta = result.cfg.tracker_adaptive_drive
    dp = result.cfg.drive_pan
    print(f"RANK {rank} score={result.score:.4f}")
    print("[drive_pan]")
    print(f"velocity = {dp.velocity:.4f}")
    print(f"accel = {dp.accel:.4f}")
    print(f"decel = {dp.decel:.4f}")
    print()
    print("[tracker_control]")
    print(f"deadband_pan_deg = {tc.deadband_pan_deg:.4f}")
    print(f"release_deadband_pan_deg = {tc.release_deadband_pan_deg:.4f}")
    print(f"deadband_tilt_deg = {tc.deadband_tilt_deg:.4f}")
    print(f"release_deadband_tilt_deg = {tc.release_deadband_tilt_deg:.4f}")
    print(f"min_command_delta_deg = {tc.min_command_delta_deg:.4f}")
    print(f"min_feedback_delta_deg = {tc.min_feedback_delta_deg:.4f}")
    print(f"feedback_timeout_ms = {tc.feedback_timeout_ms}")
    print(f"max_step_pan_deg = {tc.max_step_pan_deg:.4f}")
    print(f"max_step_tilt_deg = {tc.max_step_tilt_deg:.4f}")
    print(f"max_rate_pan_deg_s = {tc.max_rate_pan_deg_s:.4f}")
    print(f"max_rate_tilt_deg_s = {tc.max_rate_tilt_deg_s:.4f}")
    print(f"ff_gain_pan = {tc.ff_gain_pan:.4f}")
    print(f"ff_gain_tilt = {tc.ff_gain_tilt:.4f}")
    print(f"velocity_filter_alpha = {tc.velocity_filter_alpha:.4f}")
    print(f"error_filter_alpha = {tc.error_filter_alpha:.4f}")
    print(f"prediction_lookahead_ms = {tc.prediction_lookahead_ms}")
    print(f"require_feedback_advance = {str(tc.require_feedback_advance).lower()}")
    print()
    print("[tracker_adaptive_drive]")
    print(f"enabled = {str(ta.enabled).lower()}")
    print(f"velocity_min_scale = {ta.velocity_min_scale:.4f}")
    print(f"velocity_max_scale = {ta.velocity_max_scale:.4f}")
    print(f"accel_min_scale = {ta.accel_min_scale:.4f}")
    print(f"accel_max_scale = {ta.accel_max_scale:.4f}")
    print(f"error_low_deg = {ta.error_low_deg:.4f}")
    print(f"error_high_deg = {ta.error_high_deg:.4f}")
    print(f"catchup_error_deg = {ta.catchup_error_deg:.4f}")
    print(f"velocity_catchup_frac = {ta.velocity_catchup_frac:.4f}")
    print()


def _apply_profile_result(cfg: AppConfig, result: ProfileCandidateResult) -> None:
    setattr(cfg.tracker_profiles, result.profile_name, copy.deepcopy(result.profile))
    if result.profile_name == "medium":
        cfg.tracker_control = copy.deepcopy(result.profile.tracker_control)
        cfg.tracker_adaptive_drive = copy.deepcopy(result.profile.tracker_adaptive_drive)


def _run_legacy_mode(args: argparse.Namespace) -> int:
    base_cfg = AppConfig.load(str(Path(args.config)))
    rng = random.Random(args.seed)
    family = "fast" if bool(args.fast_bias) else "medium"
    scenarios = _build_scenarios(rng, args.scenarios, family=family)
    results: list[CandidateResult] = []

    baseline = evaluate_candidate(copy.deepcopy(base_cfg), scenarios, family=family)
    results.append(baseline)
    bias_label = "FAST_BIAS" if args.fast_bias else "STANDARD"
    print(f"MODE={bias_label}")
    print(f"BASELINE score={baseline.score:.4f}")

    for idx in range(args.iterations):
        candidate = _sample_global_config(base_cfg, rng, tune_drive_pan=bool(args.tune_drive_pan))
        result = evaluate_candidate(candidate, scenarios, family=family)
        results.append(result)
        if (idx + 1) % 20 == 0:
            best = min(results, key=lambda item: item.score)
            print(f"ITER {idx + 1} best_score={best.score:.4f}")

    ranked = sorted(results, key=lambda item: item.score)[: max(1, int(args.top_k))]
    print()
    print("BEST CANDIDATES")
    for rank, result in enumerate(ranked, start=1):
        _print_candidate(rank, result)
    return 0


def _run_profile_mode(args: argparse.Namespace) -> int:
    config_path = Path(args.config)
    cfg = AppConfig.load(str(config_path))
    rng = random.Random(args.seed)
    best_by_profile: dict[str, ProfileCandidateResult] = {}

    for profile_name in PROFILE_NAMES:
        print()
        print(f"PROFILE={profile_name.upper()}")
        scenarios = _build_scenarios(rng, args.scenarios, family=profile_name)
        base_profile = copy.deepcopy(_profile_section(cfg, profile_name))
        baseline = evaluate_profile_candidate(cfg, profile_name, base_profile, scenarios)
        candidates: list[ProfileCandidateResult] = [baseline]
        print(f"BASELINE score={baseline.score:.4f}")

        for idx in range(args.iterations):
            candidate_profile = _sample_profile(profile_name, base_profile, rng)
            result = evaluate_profile_candidate(cfg, profile_name, candidate_profile, scenarios)
            candidates.append(result)
            if (idx + 1) % 20 == 0:
                best = min(candidates, key=lambda item: item.score)
                print(f"ITER {idx + 1} best_score={best.score:.4f}")

        ranked = sorted(candidates, key=lambda item: item.score)[: max(1, int(args.top_k))]
        best = ranked[0]
        best_by_profile[profile_name] = best
        print()
        print(f"BEST {profile_name.upper()} CANDIDATES")
        for rank, result in enumerate(ranked, start=1):
            _print_profile(rank, result)

    if args.write_config:
        updated = AppConfig.load(str(config_path))
        for profile_name in PROFILE_NAMES:
            _apply_profile_result(updated, best_by_profile[profile_name])
        if not args.keep_manual:
            updated.tracker_profile_selection.mode = "auto"
            updated.tracker_profile_selection.manual_profile = "medium"
        updated.save(str(config_path))
        print(f"UPDATED {config_path}")
    return 0


def main() -> int:
    log.warning("Legacy tracker profile tool invoked. This does not tune the scheduled visual-servo controller.")
    parser = argparse.ArgumentParser(description="Monte Carlo tracker tuning harness.")
    parser.add_argument("--config", default="config.ini")
    parser.add_argument("--seed", type=int, default=17)
    parser.add_argument("--iterations", type=int, default=120)
    parser.add_argument("--scenarios", type=int, default=18)
    parser.add_argument("--top-k", type=int, default=5)
    parser.add_argument("--tune-drive-pan", action="store_true")
    parser.add_argument("--fast-bias", action="store_true")
    parser.add_argument(
        "--per-profile",
        action="store_true",
        help="Tune crawl/creep/static/wobble/medium/medium_fast/fast/very_fast profile blocks independently.",
    )
    parser.add_argument("--write-config", action="store_true", help="Write the best profile results back into config.ini.")
    parser.add_argument("--keep-manual", action="store_true", help="Do not force tracker_profile_selection.mode back to auto when writing config.")
    args = parser.parse_args()

    if args.per_profile:
        return _run_profile_mode(args)
    return _run_legacy_mode(args)


if __name__ == "__main__":
    raise SystemExit(main())
