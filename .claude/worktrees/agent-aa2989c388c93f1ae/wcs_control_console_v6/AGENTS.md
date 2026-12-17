# Live Mount Instructions

- Treat this repository as connected to a live industrial mount with a jerk-sensitive optical payload.
- Prefer conservative `config.ini` tuning over code changes unless explicitly requested.
- Assume drive velocity and acceleration commands are integer-only.
- Assume angle commands and feedback are effectively limited by 12-bit quantization, about `0.0879 deg` per step over `360 deg`.
- Prioritize smoothness, balanced two-axis motion, and avoidance of stop-start cadence over raw peak speed.
- Make small reversible changes, explain the rationale from logs, and avoid jumping straight to the final `15 deg/s` target.
- When reviewing logs, look first for trajectory caps, vector-rate clamps, quantization notices, tracker validity dropouts, and axis starvation.
- Code changes are not to be done unsless absolutely inescapable
