"""Shared fakes for the Target Designator tests (no real drive, mocked network)."""

from __future__ import annotations

import json
import os
import time
from typing import Any, Dict, List, Optional, Tuple

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication  # noqa: E402

from wcs_hmi.config import AppConfig  # noqa: E402
from wcs_hmi.td.manager import TdManager  # noqa: E402
from wcs_hmi.td.models import DriveFeedback, MoveRequest  # noqa: E402

_APP: Optional[QApplication] = None


def qapp() -> QApplication:
    global _APP
    app = QApplication.instance()
    if app is None:
        _APP = QApplication([])
        app = _APP
    return app  # type: ignore[return-value]


class FakeClock:
    def __init__(self, start: float = 1_800_000_000.0) -> None:
        self.now = float(start)

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += float(seconds)


class FakePublisher:
    def __init__(self, *args, **kwargs) -> None:
        self.messages: List[Dict[str, Any]] = []
        self.started = False
        self.stopped = False

    def start(self) -> bool:
        self.started = True
        return True

    def stop(self) -> None:
        self.stopped = True

    @property
    def is_open(self) -> bool:
        return self.started and not self.stopped

    def publish(self, payload: Dict[str, Any]) -> bool:
        # Round-trip through JSON exactly like the real publisher.
        self.messages.append(json.loads(json.dumps(payload)))
        return True


class FakeDrive:
    def __init__(self, pan: Optional[float] = 0.0, tilt: Optional[float] = 0.0) -> None:
        self.pan = pan
        self.tilt = tilt
        self.valid = True
        self.interlocks: List[str] = []
        self.sent: List[MoveRequest] = []
        self.send_result: Tuple[bool, str] = (True, "sent")

    def feedback(self) -> DriveFeedback:
        return DriveFeedback(self.pan, self.tilt, self.valid)

    def interlock_failures(self) -> List[str]:
        return list(self.interlocks)

    def send_move(self, request: MoveRequest) -> Tuple[bool, str]:
        self.sent.append(request)
        return self.send_result


def td_config(
    *,
    mode: str = "CENTRALISED",
    td_on: bool = True,
    drive_output: bool = True,
    dry_run: bool = False,
) -> AppConfig:
    cfg = AppConfig()
    cfg.drive_pan.min_deg, cfg.drive_pan.max_deg = -90.0, 90.0
    cfg.drive_pan.velocity, cfg.drive_pan.accel, cfg.drive_pan.decel = 8.0, 10.0, 10.0
    cfg.drive_tilt.min_deg, cfg.drive_tilt.max_deg = 0.0, 50.0
    cfg.drive_tilt.velocity, cfg.drive_tilt.accel, cfg.drive_tilt.decel = 6.0, 8.0, 8.0
    td = cfg.target_designator
    td.feature_enabled = True
    td.td_on = td_on
    td.mode = mode
    td.drive_output_enabled = drive_output
    td.dry_run = dry_run
    td.selection_debounce_ms = 0
    td.data_timeout_ms = 1000
    td.target_suppress_s = 30.0
    # Static ship pose (no IMU): the moving-ship IMU path is covered in test_td_imu_*.py.
    cfg.td_reference.heading_source = "STATIC"
    cfg.td_reference.position_source = "STATIC"
    cfg.td_reference.static_heading_deg = 0.0
    cfg.td_reference.static_latitude = 10.0
    cfg.td_reference.static_longitude = 20.0
    cfg.td_reference.static_altitude_m = 0.0
    assert cfg.validate() == [], cfg.validate()
    return cfg


def make_manager(cfg: AppConfig, drive: FakeDrive, clock: FakeClock, mono: Optional[FakeClock] = None, **kwargs):
    qapp()
    mono = mono or FakeClock(1000.0)
    publisher = FakePublisher()
    persisted: List[bool] = []
    manager = TdManager(
        cfg,
        send_move=drive.send_move,
        feedback_getter=drive.feedback,
        interlock_getter=drive.interlock_failures,
        persist_td_on=persisted.append,
        reserved_panel_ids=kwargs.pop("reserved", {5: "PARK", 21: "LOCK", 94: "UNLOCK"}),
        publisher_factory=lambda *a, **k: publisher,
        clock=clock,
        monotonic=mono,
        use_timers=False,
        **kwargs,
    )
    manager.fake_publisher = publisher  # type: ignore[attr-defined]
    manager.persisted = persisted  # type: ignore[attr-defined]
    manager.mono = mono  # type: ignore[attr-defined]
    return manager


def polar(target_id: str, ts: float, rng: float, bearing: float, elev: Optional[float] = None, **extra) -> bytes:
    rec: Dict[str, Any] = {"target_id": target_id, "timestamp": ts, "range": rng, "bearing": bearing}
    if elev is not None:
        rec["elevation_angle"] = elev
    rec.update(extra)
    return json.dumps(rec).encode()


def now_epoch() -> float:
    return time.time()
