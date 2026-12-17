from __future__ import annotations

SUSPICIOUS_FEEDBACK_TOKENS = ("target_pos", "target_position", "command_pos", "commanded", "setpoint", "target")


def is_suspicious_actual_feedback_path(path: str) -> bool:
    normalized = str(path or "").strip().lower()
    return any(token in normalized for token in SUSPICIOUS_FEEDBACK_TOKENS)
