from __future__ import annotations

from pathlib import Path
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample
from wcs_hmi.tracking.vector_control import VectorControlRuntime


def _sample(*, pan_err: float, tilt_err: float, age_sec: float = 0.0) -> TrackingInputSample:
    now = time.time()
    return TrackingInputSample(
        timestamp_sec=now - age_sec,
        pan_camera_error_deg=pan_err,
        tilt_camera_error_deg=tilt_err,
        target_valid=True,
        sample_age_sec=age_sec,
    )


def _mount(angle_pan: float, angle_tilt: float, rate_pan: float = 0.0, rate_tilt: float = 0.0) -> tuple[MountAxisFeedback, MountAxisFeedback]:
    now = time.time()
    return (
        MountAxisFeedback(angle_deg=angle_pan, rate_deg_s=rate_pan, timestamp_sec=now, stale=False, timestamp_source="test"),
        MountAxisFeedback(angle_deg=angle_tilt, rate_deg_s=rate_tilt, timestamp_sec=now, stale=False, timestamp_source="test"),
    )


def main() -> int:
    cfg = AppConfig.load(str(REPO_ROOT / "config.ini"))
    cfg.tracking.enabled = True
    rt = VectorControlRuntime(cfg)

    cases = [
        ("pan_positive", _sample(pan_err=1.0, tilt_err=0.0), _mount(0.0, 0.0)),
        ("pan_negative", _sample(pan_err=-1.0, tilt_err=0.0), _mount(0.0, 0.0)),
        ("tilt_positive", _sample(pan_err=0.0, tilt_err=1.0), _mount(0.0, 0.0)),
        ("diagonal", _sample(pan_err=0.5, tilt_err=0.5), _mount(0.0, 0.0)),
        ("settle_band", _sample(pan_err=0.01, tilt_err=0.0), _mount(0.0, 0.0)),
    ]

    for name, sample, mounts in cases:
        rt.reset()
        plans = []
        status = None
        for _ in range(6):
            status, plans = rt.tick(sample=sample, pan_mount=mounts[0], tilt_mount=mounts[1])
            time.sleep(0.02)
        print(
            f"{name}: mode={status.mode} reason={status.reason} "
            f"pan_q={status.pan_quantized_step_deg:.4f} tilt_q={status.tilt_quantized_step_deg:.4f} "
            f"emit={status.should_emit} plans={[ (p.axis, round(p.target_deg,4), round(p.velocity_deg_s,4), round(p.accel_deg_s2,4)) for p in plans ]}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
