from __future__ import annotations

"""Minimal tracker state shim after trajectory stack removal."""

from dataclasses import dataclass


CAMERA_DAY = "DAY"
CAMERA_LOW_LIGHT = "LOW_LIGHT"
CAMERA_THERMAL = "THERMAL"

TRACK_CAM_ID_TO_CAMERA = {
    1: CAMERA_THERMAL,
    2: CAMERA_LOW_LIGHT,
    3: CAMERA_DAY,
}


@dataclass
class TrackerCommand:
    enabled: bool = False
    track_valid: bool = False
    hold_position: bool = True
    reason: str = "TRACKER SLEW OFF"


class TrackerController:
    TRACKER_TOGGLE_BUTTON_ID = 6

    def __init__(self, cfg: object | None = None) -> None:
        self._enabled = False
        self._last_reason = "TRACKER SLEW OFF"
        self.apply_settings_from_config(cfg)

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def last_reason(self) -> str:
        return str(self._last_reason or "")

    def apply_settings_from_config(self, cfg: object | None) -> None:
        tracking_cfg = getattr(cfg, "tracking", None)
        self._enabled = bool(getattr(tracking_cfg, "enabled", False))
        self._last_reason = "TRACKER SLEW ON" if self._enabled else "TRACKER SLEW OFF"

    def set_toggle_button_state(self, pressed: bool) -> None:
        if not bool(pressed):
            return
        self._enabled = not self._enabled
        self._last_reason = "TRACKER SLEW ON" if self._enabled else "TRACKER SLEW OFF"

    def disable(self, reason: str = "TRACKER SLEW OFF") -> None:
        self._enabled = False
        self._last_reason = str(reason or "TRACKER SLEW OFF")

    def reset_motion_state(self, reason: str = "") -> None:
        if reason:
            self._last_reason = str(reason)
