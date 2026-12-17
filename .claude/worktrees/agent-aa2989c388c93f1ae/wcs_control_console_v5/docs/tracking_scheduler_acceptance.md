# Tracking Scheduler Acceptance

This document covers bench validation, guarded heavy-mount trials, and the diagnostic evidence required before field release.

## Bench Simulation

- `static_large_error`: pan `-33 deg`, tilt `+12 deg`
- `static_small_error`
- `dynamic_linear` at `1`, `3`, `5`, `7 deg/s`
- `ellipse`
- `figure_8`

Review logs and CSV fields including `tracking_mode`, `active_profile_name`, `target_profile_name`, `scheduler_reason`, vector scales, scheduled gains/limits, center-hold state, dispatch state, and safety fields.

## Bench Hardware

- Verify joystick direction and sign conventions.
- Verify actual feedback paths are true measured feedback, not synthetic `target_pos` mirrors.
- Run static acquire for pan-only, tilt-only, and combined offsets.
- Run dynamic `0-7 deg/s` linear motion.
- Run `ellipse` and `figure_8`.

Acceptance metrics:

- Static acquire: `-33/+12 deg` enters the `0.5 deg` vector-error gate within the planned target time.
- Static acquire: no hook, no tilt kick, and no pan overshoot above `10-15%`.
- Static settle: no visible hunting for `60 s` and no center-hold chatter.
- Dynamic `0-7`: steady-state error `< 1 deg`, no false center-hold, no repeated saturation, no divergence.
- Ellipse: no persistent axis phase lag and no rubber-band behavior at the tips.
- Figure-of-8: no flat stop at reversal, no large overshoot at reversal, and no center-hold during moving crossover.

## Heavy Mount Guarded Test

- Set `profile_scale = 0.6`.
- Set `jerk_scale = 0.5`.
- Keep `high_speed_enabled = false`.
- Start with smaller static offsets before `-33/+12 deg`.
- Limit testing to `0-7 deg/s`.
- Do not test `15-40 deg/s` until a separate qualification pass is complete.

Acceptance metrics:

- No violent motion.
- `EStop` path verified.
- Manual override verified.
- No high-speed profile selection.
- All mode decisions and dispatch decisions logged.

## Commands

- Fast tracking tests: `python -m pytest -q tests/tracking tests/test_tracking_controller.py -m "not qt and not hardware and not network"`
- Legacy tests: `python -m pytest -q tests/legacy -m legacy`
- Full non-hardware tests: `python -m pytest -q tests -m "not hardware and not network"`
- Production readiness: `python tools/check_tracking_production_readiness.py --config config.ini`
- Simulation smoke: `python tools/simulate_tracking_profiles.py --scenario static_large_error --duration 5 --out /tmp/static_large_error.csv`
