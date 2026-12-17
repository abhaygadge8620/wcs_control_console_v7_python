"""
@file       stabilisation.py
@brief      Placeholder types for future IMU-based stabilization support.
@details    This module reserves the public API shape for a future stabilization
            controller that will compensate mount motion using IMU telemetry. The
            current implementation is intentionally non-functional so the rest of
            the codebase can reference a stable module path without implying that
            stabilization is already available.
@author
@date
@version
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass
class StabilisedCommand:
    """
    @class      StabilisedCommand
    @brief      Future command container for IMU-compensated pan/tilt targets.
    @details    The eventual stabilization layer is expected to populate these
                fields with corrected mount targets after accounting for platform
                motion and disturbance rejection.
    """

    pan_target_deg: Optional[float] = None
    tilt_target_deg: Optional[float] = None


class StabilisationController:
    """
    @class      StabilisationController
    @brief      Reserved controller interface for future stabilization logic.
    @details    The class will eventually consume IMU telemetry, combine it with
                commanded slewing targets, and output corrected pan/tilt requests so
                the target remains centered on screen while the platform moves.
                Right now it is a deliberate stub that documents the intended API.
    @warning    Calling @ref update always raises NotImplementedError because the
                stabilization algorithm has not been implemented yet.
    """

    def __init__(self) -> None:
        """@brief Construct the placeholder controller without runtime state."""
        pass

    def update(self) -> StabilisedCommand:
        """
        @brief      Placeholder hook for future stabilization compensation.
        @return     StabilisedCommand Never returned in the current implementation.
        @throws     NotImplementedError Always raised until stabilization logic is implemented.
        """
        raise NotImplementedError("Stabilisation logic is not implemented yet.")
