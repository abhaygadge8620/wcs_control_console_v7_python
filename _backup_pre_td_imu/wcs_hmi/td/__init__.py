"""
Target Designator (TD) package.

Isolation contract (enforced by tests/test_td_isolation.py):
- No imports of drive-command builders, the TCP command transport, or tracker code.
- The only drive output is the ``send_move`` callback given to :class:`TdManager`.
- The only network output is the diagnostics publisher (heartbeat + reject event).
"""

from wcs_hmi.td.models import (
    CoordinateType,
    DriveFeedback,
    MoveRequest,
    ReviewInfo,
    TargetRecord,
    TdMode,
    TdState,
    TdStatus,
)

__all__ = [
    "CoordinateType",
    "DriveFeedback",
    "MoveRequest",
    "ReviewInfo",
    "TargetRecord",
    "TdMode",
    "TdState",
    "TdStatus",
]
