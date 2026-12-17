"""
@file       panel_adapter.py
@brief      TD panel-button edge detection, debounce and ID-conflict check.

@details    The TD button is read from the existing panel I/O snapshot (no second
            socket). The button reports value 1 while pressed; a rising edge 0->1
            toggles TD ON/OFF. Releases (1->0) and repeated 1s are ignored, and a
            rising edge within ``debounce_ms`` of the last accepted edge is dropped.
            A button absent from the snapshot is treated as 0 (released).
"""

from __future__ import annotations

import time
from typing import Any, Callable, Mapping, Optional


class PanelButtonMonitor:
    def __init__(
        self,
        button_id: int,
        debounce_ms: int,
        reserved_ids: Optional[Mapping[int, str]] = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._button_id = int(button_id)
        self._debounce_s = max(0.0, float(debounce_ms) / 1000.0)
        self._reserved = {int(k): str(v) for k, v in dict(reserved_ids or {}).items()}
        self._clock = clock
        self._prev_value = 0
        self._last_edge_at: Optional[float] = None
        self._primed = False

    @property
    def button_id(self) -> int:
        return self._button_id

    @property
    def debounce_ms(self) -> int:
        return int(round(self._debounce_s * 1000.0))

    def conflict(self) -> str:
        """Return a description of the conflicting assignment, or '' when free."""
        owner = self._reserved.get(self._button_id)
        if owner:
            return f"panel button ID {self._button_id} is already assigned to {owner}"
        return ""

    def reset(self) -> None:
        self._prev_value = 0
        self._last_edge_at = None
        self._primed = False

    def process_value(self, value: Optional[int]) -> bool:
        """Feed the current button value. Returns True exactly once per accepted press."""
        current = 1 if (value is not None and int(value) != 0) else 0
        previous = self._prev_value
        self._prev_value = current
        if not self._primed:
            # First sample after start: a button already held must not toggle.
            self._primed = True
            return False
        if not (current == 1 and previous == 0):
            return False
        now = self._clock()
        if self._last_edge_at is not None and (now - self._last_edge_at) < self._debounce_s:
            return False
        self._last_edge_at = now
        return True

    def process_inputs(self, inputs_by_id: Mapping[int, Any]) -> bool:
        """Convenience for a PanelSnapshot.inputs_by_id mapping (items expose ``.value``)."""
        state = inputs_by_id.get(self._button_id) if inputs_by_id is not None else None
        value = getattr(state, "value", None) if state is not None else None
        return self.process_value(value)
