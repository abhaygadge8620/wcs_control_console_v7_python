from __future__ import annotations

import argparse
import csv
import math
import random
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple


REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from modules.config_loader import load_app_config
from modules.tracker_measurement import TrackerOutputSettings, shape_tracker_measurement


def _normalize_harness_output_mode(settings: TrackerOutputSettings, apply_tracker_output_processing: bool) -> str:
    mode = str(settings.jitter_reduction_mode or "").strip().lower().replace("-", "_")
    if not apply_tracker_output_processing or mode in {"none", "off", "raw", "bypass"}:
        return "raw"
    return "processed"


@dataclass(frozen=True)
class CameraPoseSample:
    time_sec: float
    azimuth_deg: float
    elevation_deg: float


@dataclass(frozen=True)
class StaticTargetScenario:
    name: str = "static_target"
    frame_width: int = 1920
    frame_height: int = 1080
    hfov_deg: float = 87.13
    vfov_deg: Optional[float] = 56.30
    target_x_px: float = 960.0
    target_y_px: float = 540.0
    reticle_x_px: Optional[float] = None
    reticle_y_px: Optional[float] = None
    jitter_stddev_x_px: float = 0.0
    jitter_stddev_y_px: float = 0.0
    sample_count: int = 200
    sample_period_sec: float = 0.05
    random_seed: Optional[int] = 12345
    initial_camera_azimuth_deg: float = 0.0
    initial_camera_elevation_deg: float = 0.0
    camera_pose_samples: Optional[Sequence[CameraPoseSample]] = None
    apply_tracker_output_processing: bool = True


@dataclass(frozen=True)
class TrackerHarnessSample:
    sample_index: int
    time_sec: float
    camera_azimuth_deg: float
    camera_elevation_deg: float
    nominal_target_x_px: float
    nominal_target_y_px: float
    measured_target_x_px: float
    measured_target_y_px: float
    reticle_x_px: float
    reticle_y_px: float
    raw_pixel_dx: float
    raw_pixel_dy: float
    raw_pan_error_deg: float
    raw_tilt_error_deg: float
    processed_pan_error_deg: float
    processed_tilt_error_deg: float
    active_output_pan_error_deg: float
    active_output_tilt_error_deg: float
    raw_output_azimuth_deg: float
    raw_output_elevation_deg: float
    processed_output_azimuth_deg: float
    processed_output_elevation_deg: float
    active_output_azimuth_deg: float
    active_output_elevation_deg: float
    active_output_mode: str
    tracker_valid: bool
    tracker_reason: str
    hfov_deg: float
    vfov_deg: float


@dataclass(frozen=True)
class TrackerHarnessReport:
    scenario: StaticTargetScenario
    tracker_output_settings: TrackerOutputSettings
    samples: List[TrackerHarnessSample]


def load_tracker_output_settings(config_path: Optional[Path] = None) -> TrackerOutputSettings:
    app_config = load_app_config(Path(config_path) if config_path is not None else REPO_ROOT / "config.ini")
    return app_config.tracker_output


def build_camera_pose_sequence(
    *,
    sample_count: int,
    sample_period_sec: float,
    initial_azimuth_deg: float,
    initial_elevation_deg: float,
    azimuth_step_deg: float = 0.0,
    elevation_step_deg: float = 0.0,
) -> List[CameraPoseSample]:
    sequence: List[CameraPoseSample] = []
    for sample_index in range(max(0, int(sample_count))):
        sequence.append(
            CameraPoseSample(
                time_sec=float(sample_index) * float(sample_period_sec),
                azimuth_deg=float(initial_azimuth_deg) + float(sample_index) * float(azimuth_step_deg),
                elevation_deg=float(initial_elevation_deg) + float(sample_index) * float(elevation_step_deg),
            )
        )
    return sequence


def _resolve_vertical_fov_deg(frame_width: int, frame_height: int, horizontal_fov_deg: float, explicit_vfov_deg: Optional[float]) -> float:
    if explicit_vfov_deg is not None:
        return float(explicit_vfov_deg)
    if frame_width <= 0 or frame_height <= 0 or horizontal_fov_deg <= 0.0:
        return 0.0
    half_h_rad = math.radians(float(horizontal_fov_deg)) / 2.0
    half_v_rad = math.atan(math.tan(half_h_rad) * (float(frame_height) / float(frame_width)))
    return math.degrees(2.0 * half_v_rad)


def _pixels_to_angle_deg(pixel_error: float, frame_extent: int, fov_deg: float) -> float:
    half_extent = max(1.0, float(frame_extent) / 2.0)
    half_fov_rad = math.radians(max(1e-6, float(fov_deg))) / 2.0
    normalized = float(pixel_error) / half_extent
    return math.degrees(math.atan(normalized * math.tan(half_fov_rad)))


def _resolve_pose_for_sample(scenario: StaticTargetScenario, sample_index: int, time_sec: float) -> CameraPoseSample:
    sequence = scenario.camera_pose_samples
    if sequence:
        if sample_index < len(sequence):
            pose = sequence[sample_index]
        else:
            pose = sequence[-1]
        return CameraPoseSample(
            time_sec=float(getattr(pose, "time_sec", time_sec)),
            azimuth_deg=float(pose.azimuth_deg),
            elevation_deg=float(pose.elevation_deg),
        )
    return CameraPoseSample(
        time_sec=float(time_sec),
        azimuth_deg=float(scenario.initial_camera_azimuth_deg),
        elevation_deg=float(scenario.initial_camera_elevation_deg),
    )


def run_static_target_scenario(
    scenario: StaticTargetScenario,
    *,
    tracker_output_settings: Optional[TrackerOutputSettings] = None,
    config_path: Optional[Path] = None,
) -> TrackerHarnessReport:
    settings = tracker_output_settings or load_tracker_output_settings(config_path)
    active_output_mode = _normalize_harness_output_mode(settings, scenario.apply_tracker_output_processing)
    sample_count = max(0, int(scenario.sample_count))
    frame_width = max(1, int(scenario.frame_width))
    frame_height = max(1, int(scenario.frame_height))
    hfov_deg = float(scenario.hfov_deg)
    vfov_deg = _resolve_vertical_fov_deg(frame_width, frame_height, hfov_deg, scenario.vfov_deg)
    reticle_x_px = float(scenario.reticle_x_px) if scenario.reticle_x_px is not None else frame_width / 2.0
    reticle_y_px = float(scenario.reticle_y_px) if scenario.reticle_y_px is not None else frame_height / 2.0
    rng = random.Random(scenario.random_seed)
    previous_pan_output: Optional[float] = None
    previous_tilt_output: Optional[float] = None
    previous_pan_filtered: Optional[float] = None
    previous_tilt_filtered: Optional[float] = None
    previous_pan_derivative = 0.0
    previous_tilt_derivative = 0.0
    samples: List[TrackerHarnessSample] = []

    for sample_index in range(sample_count):
        time_sec = float(sample_index) * float(scenario.sample_period_sec)
        pose = _resolve_pose_for_sample(scenario, sample_index, time_sec)
        measured_target_x_px = float(scenario.target_x_px) + rng.gauss(0.0, float(scenario.jitter_stddev_x_px))
        measured_target_y_px = float(scenario.target_y_px) + rng.gauss(0.0, float(scenario.jitter_stddev_y_px))
        raw_pixel_dx = measured_target_x_px - reticle_x_px
        raw_pixel_dy = measured_target_y_px - reticle_y_px
        raw_pan_error_deg = _pixels_to_angle_deg(raw_pixel_dx, frame_width, hfov_deg)
        raw_tilt_error_deg = -_pixels_to_angle_deg(raw_pixel_dy, frame_height, vfov_deg)
        if bool(settings.tracker_pan_invert):
            raw_pan_error_deg *= -1.0
        if bool(settings.tracker_tilt_invert):
            raw_tilt_error_deg *= -1.0

        result = shape_tracker_measurement(
            raw_pixel_dx=raw_pixel_dx,
            raw_pixel_dy=raw_pixel_dy,
            frame_width=frame_width,
            frame_height=frame_height,
            hfov_deg=hfov_deg,
            vfov_deg=vfov_deg,
            previous_pan_error_deg=previous_pan_output,
            previous_tilt_error_deg=previous_tilt_output,
            config=settings,
            dt_sec=float(scenario.sample_period_sec),
            previous_pan_filtered_deg=previous_pan_filtered,
            previous_tilt_filtered_deg=previous_tilt_filtered,
            previous_pan_derivative_deg_per_sec=previous_pan_derivative,
            previous_tilt_derivative_deg_per_sec=previous_tilt_derivative,
        )

        previous_pan_output = float(result.pan_error_deg)
        previous_tilt_output = float(result.tilt_error_deg)
        previous_pan_filtered = float(result.pan_error_deg)
        previous_tilt_filtered = float(result.tilt_error_deg)
        previous_pan_derivative = float(result.pan_filter_derivative_deg_per_sec)
        previous_tilt_derivative = float(result.tilt_filter_derivative_deg_per_sec)

        if active_output_mode == "processed":
            active_pan = float(result.pan_error_deg)
            active_tilt = float(result.tilt_error_deg)
            active_mode = "processed"
        else:
            active_pan = float(raw_pan_error_deg)
            active_tilt = float(raw_tilt_error_deg)
            active_mode = "raw"

        raw_output_azimuth_deg = float(pose.azimuth_deg) + float(raw_pan_error_deg)
        raw_output_elevation_deg = float(pose.elevation_deg) + float(raw_tilt_error_deg)
        processed_output_azimuth_deg = float(pose.azimuth_deg) + float(result.pan_error_deg)
        processed_output_elevation_deg = float(pose.elevation_deg) + float(result.tilt_error_deg)
        active_output_azimuth_deg = float(pose.azimuth_deg) + float(active_pan)
        active_output_elevation_deg = float(pose.elevation_deg) + float(active_tilt)

        samples.append(
            TrackerHarnessSample(
                sample_index=sample_index,
                time_sec=float(pose.time_sec),
                camera_azimuth_deg=float(pose.azimuth_deg),
                camera_elevation_deg=float(pose.elevation_deg),
                nominal_target_x_px=float(scenario.target_x_px),
                nominal_target_y_px=float(scenario.target_y_px),
                measured_target_x_px=float(measured_target_x_px),
                measured_target_y_px=float(measured_target_y_px),
                reticle_x_px=float(reticle_x_px),
                reticle_y_px=float(reticle_y_px),
                raw_pixel_dx=float(raw_pixel_dx),
                raw_pixel_dy=float(raw_pixel_dy),
                raw_pan_error_deg=float(raw_pan_error_deg),
                raw_tilt_error_deg=float(raw_tilt_error_deg),
                processed_pan_error_deg=float(result.pan_error_deg),
                processed_tilt_error_deg=float(result.tilt_error_deg),
                active_output_pan_error_deg=float(active_pan),
                active_output_tilt_error_deg=float(active_tilt),
                raw_output_azimuth_deg=float(raw_output_azimuth_deg),
                raw_output_elevation_deg=float(raw_output_elevation_deg),
                processed_output_azimuth_deg=float(processed_output_azimuth_deg),
                processed_output_elevation_deg=float(processed_output_elevation_deg),
                active_output_azimuth_deg=float(active_output_azimuth_deg),
                active_output_elevation_deg=float(active_output_elevation_deg),
                active_output_mode=active_mode,
                tracker_valid=bool(result.valid),
                tracker_reason=str(result.reason),
                hfov_deg=float(hfov_deg),
                vfov_deg=float(vfov_deg),
            )
        )

    return TrackerHarnessReport(
        scenario=scenario,
        tracker_output_settings=settings,
        samples=samples,
    )


def export_report_csv(report: TrackerHarnessReport, csv_path: Path) -> Path:
    csv_path = Path(csv_path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    field_names = list(asdict(report.samples[0]).keys()) if report.samples else list(TrackerHarnessSample.__dataclass_fields__.keys())
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=field_names)
        writer.writeheader()
        for sample in report.samples:
            writer.writerow(asdict(sample))
    return csv_path


def export_summary_csv(report: TrackerHarnessReport, csv_path: Path) -> Path:
    csv_path = Path(csv_path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    pan_errors = [sample.active_output_pan_error_deg - sample.raw_pan_error_deg for sample in report.samples]
    tilt_errors = [sample.active_output_tilt_error_deg - sample.raw_tilt_error_deg for sample in report.samples]
    rows = [
        ("scenario_name", report.scenario.name),
        ("sample_count", len(report.samples)),
        ("active_output_mode", _normalize_harness_output_mode(report.tracker_output_settings, report.scenario.apply_tracker_output_processing)),
        ("jitter_mode", report.tracker_output_settings.jitter_reduction_mode),
        ("publish_period_ms", report.tracker_output_settings.publish_period_ms),
        ("pixel_deadband_px", report.tracker_output_settings.pixel_deadband_px),
        ("pixel_hold_band_px", report.tracker_output_settings.pixel_hold_band_px),
        ("angular_deadband_deg", report.tracker_output_settings.angular_deadband_deg),
        ("mean_pan_delta_deg", sum(pan_errors) / len(pan_errors) if pan_errors else 0.0),
        ("mean_tilt_delta_deg", sum(tilt_errors) / len(tilt_errors) if tilt_errors else 0.0),
        ("max_abs_pan_delta_deg", max((abs(value) for value in pan_errors), default=0.0)),
        ("max_abs_tilt_delta_deg", max((abs(value) for value in tilt_errors), default=0.0)),
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["metric", "value"])
        writer.writerows(rows)
    return csv_path


def plot_report(report: TrackerHarnessReport, output_dir: Path) -> List[Path]:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise RuntimeError("matplotlib is required to generate plots for tracker_output_harness") from exc

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    times = [sample.time_sec for sample in report.samples]
    raw_pixel_dx = [sample.raw_pixel_dx for sample in report.samples]
    raw_pixel_dy = [sample.raw_pixel_dy for sample in report.samples]
    raw_pan = [sample.raw_pan_error_deg for sample in report.samples]
    raw_tilt = [sample.raw_tilt_error_deg for sample in report.samples]
    processed_pan = [sample.processed_pan_error_deg for sample in report.samples]
    processed_tilt = [sample.processed_tilt_error_deg for sample in report.samples]
    active_pan = [sample.active_output_pan_error_deg for sample in report.samples]
    active_tilt = [sample.active_output_tilt_error_deg for sample in report.samples]
    azimuth = [sample.camera_azimuth_deg for sample in report.samples]
    elevation = [sample.camera_elevation_deg for sample in report.samples]
    raw_output_azimuth = [sample.raw_output_azimuth_deg for sample in report.samples]
    raw_output_elevation = [sample.raw_output_elevation_deg for sample in report.samples]
    processed_output_azimuth = [sample.processed_output_azimuth_deg for sample in report.samples]
    processed_output_elevation = [sample.processed_output_elevation_deg for sample in report.samples]
    active_output_azimuth = [sample.active_output_azimuth_deg for sample in report.samples]
    active_output_elevation = [sample.active_output_elevation_deg for sample in report.samples]

    figures: List[Path] = []

    figure, axes = plt.subplots(4, 1, figsize=(12, 14), sharex=True)
    axes[0].plot(times, raw_pixel_dx, label="pixel dx", color="tab:blue")
    axes[0].plot(times, raw_pixel_dy, label="pixel dy", color="tab:orange")
    axes[0].set_ylabel("Pixels")
    axes[0].set_title(f"Tracker Input Pixels: {report.scenario.name}")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    axes[1].plot(times, raw_pan, label="raw pan", color="tab:green")
    axes[1].plot(times, processed_pan, label="processed pan", color="tab:red", linestyle="--")
    axes[1].plot(times, active_pan, label="active pan", color="tab:purple", alpha=0.8)
    axes[1].set_ylabel("Pan deg")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend()

    axes[2].plot(times, raw_tilt, label="raw tilt", color="tab:green")
    axes[2].plot(times, processed_tilt, label="processed tilt", color="tab:red", linestyle="--")
    axes[2].plot(times, active_tilt, label="active tilt", color="tab:purple", alpha=0.8)
    axes[2].set_ylabel("Tilt deg")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend()

    axes[3].plot(times, azimuth, label="camera azimuth", color="tab:brown")
    axes[3].plot(times, elevation, label="camera elevation", color="tab:pink")
    axes[3].set_ylabel("Camera deg")
    axes[3].set_xlabel("Time (s)")
    axes[3].grid(True, alpha=0.3)
    axes[3].legend()

    figure.tight_layout()
    overview_path = output_dir / f"{report.scenario.name}_overview.png"
    figure.savefig(overview_path, dpi=150)
    plt.close(figure)
    figures.append(overview_path)

    for axis_name, raw_values, processed_values, active_values, ylabel in (
        ("pan", raw_pan, processed_pan, active_pan, "Pan deg"),
        ("tilt", raw_tilt, processed_tilt, active_tilt, "Tilt deg"),
    ):
        figure, axis = plt.subplots(figsize=(12, 5))
        axis.plot(times, raw_values, label="raw", color="tab:blue")
        axis.plot(times, processed_values, label="processed", color="tab:orange", linestyle="--")
        axis.plot(times, active_values, label="active output", color="tab:red", alpha=0.85)
        axis.set_title(f"{axis_name.title()} Comparison: {report.scenario.name}")
        axis.set_xlabel("Time (s)")
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)
        axis.legend()
        figure.tight_layout()
        figure_path = output_dir / f"{report.scenario.name}_{axis_name}_comparison.png"
        figure.savefig(figure_path, dpi=150)
        plt.close(figure)
        figures.append(figure_path)

    for axis_name, base_values, raw_values, processed_values, active_values, ylabel in (
        ("azimuth", azimuth, raw_output_azimuth, processed_output_azimuth, active_output_azimuth, "Azimuth deg"),
        ("elevation", elevation, raw_output_elevation, processed_output_elevation, active_output_elevation, "Elevation deg"),
    ):
        figure, axis = plt.subplots(figsize=(12, 5))
        axis.plot(times, base_values, label="camera pose", color="tab:gray")
        axis.plot(times, raw_values, label="raw output", color="tab:blue")
        axis.plot(times, processed_values, label="processed output", color="tab:orange", linestyle="--")
        axis.plot(times, active_values, label="active output", color="tab:red", alpha=0.85)
        axis.set_title(f"Absolute {axis_name.title()} Comparison: {report.scenario.name}")
        axis.set_xlabel("Time (s)")
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)
        axis.legend()
        figure.tight_layout()
        figure_path = output_dir / f"{report.scenario.name}_{axis_name}_absolute_comparison.png"
        figure.savefig(figure_path, dpi=150)
        plt.close(figure)
        figures.append(figure_path)

    return figures


def run_and_export(
    scenario: StaticTargetScenario,
    *,
    tracker_output_settings: Optional[TrackerOutputSettings] = None,
    config_path: Optional[Path] = None,
    output_dir: Optional[Path] = None,
    write_plots: bool = True,
) -> Tuple[TrackerHarnessReport, List[Path]]:
    report = run_static_target_scenario(
        scenario,
        tracker_output_settings=tracker_output_settings,
        config_path=config_path,
    )
    artifact_dir = Path(output_dir) if output_dir is not None else REPO_ROOT / "tests" / "artifacts" / scenario.name
    artifact_dir.mkdir(parents=True, exist_ok=True)
    created_paths = [
        export_report_csv(report, artifact_dir / f"{scenario.name}_samples.csv"),
        export_summary_csv(report, artifact_dir / f"{scenario.name}_summary.csv"),
    ]
    if write_plots:
        created_paths.extend(plot_report(report, artifact_dir))
    return report, created_paths


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Static tracker-output harness for config.ini [tracker_output] evaluation.")
    parser.add_argument("--config", type=Path, default=REPO_ROOT / "config.ini", help="Path to config.ini")
    parser.add_argument("--output-dir", type=Path, default=REPO_ROOT / "tests" / "artifacts" / "tracker_output_harness")
    parser.add_argument("--scenario-name", default="static_target")
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--hfov-deg", type=float, default=87.13)
    parser.add_argument("--vfov-deg", type=float, default=56.30)
    parser.add_argument("--initial-target-x-px", "--target-x-px", dest="initial_target_x_px", type=float, default=960.0)
    parser.add_argument("--initial-target-y-px", "--target-y-px", dest="initial_target_y_px", type=float, default=540.0)
    parser.add_argument("--reticle-x-px", type=float, default=None)
    parser.add_argument("--reticle-y-px", type=float, default=None)
    parser.add_argument("--jitter-stddev-x-px", type=float, default=0.0)
    parser.add_argument("--jitter-stddev-y-px", type=float, default=0.0)
    parser.add_argument("--sample-count", type=int, default=200)
    parser.add_argument("--sample-period-sec", type=float, default=0.05)
    parser.add_argument("--random-seed", type=int, default=12345)
    parser.add_argument("--initial-camera-azimuth-deg", type=float, default=0.0)
    parser.add_argument("--initial-camera-elevation-deg", type=float, default=0.0)
    parser.add_argument("--camera-azimuth-step-deg", type=float, default=0.0)
    parser.add_argument("--camera-elevation-step-deg", type=float, default=0.0)
    parser.add_argument("--raw-only", action="store_true", help="Use raw geometry output as the active output instead of tracker_output processing.")
    parser.add_argument("--skip-plots", action="store_true", help="Do not generate matplotlib plots.")
    return parser.parse_args(argv)


def _build_scenario_from_args(args: argparse.Namespace) -> StaticTargetScenario:
    pose_sequence = build_camera_pose_sequence(
        sample_count=args.sample_count,
        sample_period_sec=args.sample_period_sec,
        initial_azimuth_deg=args.initial_camera_azimuth_deg,
        initial_elevation_deg=args.initial_camera_elevation_deg,
        azimuth_step_deg=args.camera_azimuth_step_deg,
        elevation_step_deg=args.camera_elevation_step_deg,
    )
    return StaticTargetScenario(
        name=str(args.scenario_name),
        frame_width=int(args.frame_width),
        frame_height=int(args.frame_height),
        hfov_deg=float(args.hfov_deg),
        vfov_deg=args.vfov_deg,
        target_x_px=float(args.initial_target_x_px),
        target_y_px=float(args.initial_target_y_px),
        reticle_x_px=args.reticle_x_px,
        reticle_y_px=args.reticle_y_px,
        jitter_stddev_x_px=float(args.jitter_stddev_x_px),
        jitter_stddev_y_px=float(args.jitter_stddev_y_px),
        sample_count=int(args.sample_count),
        sample_period_sec=float(args.sample_period_sec),
        random_seed=args.random_seed,
        initial_camera_azimuth_deg=float(args.initial_camera_azimuth_deg),
        initial_camera_elevation_deg=float(args.initial_camera_elevation_deg),
        camera_pose_samples=pose_sequence,
        apply_tracker_output_processing=not bool(args.raw_only),
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    scenario = _build_scenario_from_args(args)
    report, paths = run_and_export(
        scenario,
        config_path=args.config,
        output_dir=args.output_dir / scenario.name,
        write_plots=not bool(args.skip_plots),
    )
    print(f"scenario={report.scenario.name}")
    print(f"samples={len(report.samples)}")
    for path in paths:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
