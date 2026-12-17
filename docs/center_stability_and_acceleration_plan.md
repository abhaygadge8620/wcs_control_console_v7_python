# Center Stability And Acceleration Correction Plan

## Purpose

This document narrows the earlier refactor brief to the two symptoms now confirmed as primary:

- instability near center / hold / final approach
- excessively high demanded acceleration

It is written so the next implementation pass addresses root causes instead of circling around secondary effects.

## Executive Summary

The center instability is not just a gain problem.

The current design has a structural mismatch between:

- a quantized position-controlled mount
- a tracker runtime that emits sparse target retargets
- a hold/settle definition that allows authority withdrawal too early
- a downstream command model that treats each retarget like a fresh move

That combination naturally creates:

- stop-start cadence near center
- residual accumulation followed by discrete corrections
- direction chatter
- large demanded accel values relative to the tiny remaining move

## What Is Happening Near Center

### 1. Hold Is Entered Too Early

In live config, [config.ini](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/config.ini:169) sets:

- `settle_enter_error_deg = 0.25`
- `fine_settle_error_deg = 0.20`
- `hold_enter_error_deg = 0.22`

For a system targeting approximately `0.2 deg` class tracking error, that means the runtime can decide to stop actively driving while the residual error is still around the full required accuracy band.

That is a structural contradiction.

### 2. Quantized Suppression Is Being Experienced Like Hold

In [_emit_decision()`](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:481), the runtime can decide not to emit because:

- min period has not elapsed
- residual is still sub-quantum
- effective angle threshold suppressed the step

Those are ordinary pacing / realizability events. They are not true hold events. But operationally they look like hold because the mount receives nothing new while error still exists.

Near center, that creates the pattern:

1. error becomes small
2. command step is too small to emit
3. controller withholds command
4. residual grows
5. next quantized step emits
6. move restarts with fresh motion parameters

That is the center chatter you are seeing.

### 3. The Runtime Still Thinks In “Track” Or “Hold”, Not In A Dedicated Precision-Settle Regime

The runtime has some settle-band rate limiting in [runtime.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:186), but it is still fundamentally a track loop with bounded speed, not a dedicated precision-final-approach controller.

For this mount, center behavior must be its own regime, with:

- hysteresis
- bounded micro-correction logic
- explicit quantization-aware final approach
- true hold only after sustained predicted residual is inside a validated hold envelope

## Why The Acceleration Commands Become Excessive

### Direct Code Cause

The main source is in [_tracking_motion_for_axis()`](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:396):

- each emitted tracking retarget is treated as a fresh downstream move
- the code intentionally sends per-axis accel capability rather than instantaneous shaped accel

Specifically, it does this:

- `accel_deg_s2 = max(accel_limit * axis_fraction, min_realizable_accel * axis_fraction)`

So the tracker does not ask for “the accel needed for this tiny correction.”  
It asks for “a realizable accel capability for a fresh move.”

That may help chase a moving target in gross motion, but near center it is the wrong behavior. A one-quantum correction should not be paired with an aggressive fresh-move accel demand.

### Operational Consequence

Near center, the system is doing something like this:

1. wait for a realizable step
2. emit a small target jump
3. command that jump with a relatively strong accel capability
4. wait again
5. repeat

That is exactly how to excite a jerk-sensitive payload.

### Important Evidence Note About The Very Large Logged Numbers

The current log excerpt shows tracker commands like:

- velocity around `3.5` to `7.0`
- accel around `1760.0`

That is not consistent with the current visible tracker runtime limits alone, which suggest accel demand should be on the order of the configured vector accel envelope, not thousands of `deg/s^2`.

That means one of these is true:

1. the log was produced by an older code path or older unit-conversion behavior
2. the tracker command path still has a hidden unit mismatch in the live running build
3. the displayed value is not in the same engineering units assumed by the runtime

This must be resolved explicitly. Production work cannot continue with ambiguity over whether tracker accel is in:

- `deg/s^2`
- transformed linear units from a legacy conversion path
- downstream native engineering units

## Root Causes To Treat As Primary

1. Hold entry criteria are too loose for the stated requirement.
2. Non-emission conditions are operationally conflated with hold behavior.
3. Final-approach logic is not a dedicated precision mode.
4. Each emitted retarget is treated like a fresh move with high accel authority.
5. The tracker-to-command accel unit contract is not proven end to end.

## Required End State

The fix is complete only when all statements below are true.

### Center Stability End State

1. The controller has a dedicated precision-settle regime.
2. The settle regime has hysteresis on both entry and exit.
3. Sub-quantum residual accumulation is not labeled or treated as hold.
4. True hold is entered only when predicted residual, measured residual, and relative rate are all within validated bounds for a sustained dwell.
5. The mount does not exhibit stop-start cadence near center.
6. Sign flips and command reversals near center are bounded and test-covered.

### Acceleration End State

1. Tracker-emitted acceleration is bounded by an explicit tracking-accel policy, not just by gross vector capability.
2. Near-center micro-corrections use a dedicated low-accel envelope.
3. Gross-track accel and precision-settle accel are separated.
4. The logged accel unit is unambiguous and verified from runtime through payload emission.
5. Tiny target retargets never carry gross-motion accel authority unless a clearly documented scenario requires it.

## Concrete Refactor Tasks

### Task 1: Split Runtime States Properly

Implement explicit states:

- `TRACK`
- `PRECISION_SETTLE`
- `TRUE_HOLD`
- `REACQUIRE`
- `DEGRADED`
- `FAULTED`

Rules:

- `PRECISION_SETTLE` is active when residual is small but still actionable.
- `TRUE_HOLD` is active only when residual is no longer worth correcting and prediction says it will stay so.
- `no command emitted` is never itself a state.

### Task 2: Redefine Hold Entry And Exit

Replace single-threshold hold behavior with:

- position residual bound
- residual rate bound
- predicted future residual bound
- dwell requirement
- exit hysteresis

Required behavior:

- hold entry must be harder than hold exit
- once in hold, small one-sample noise must not reawaken the controller
- once out of hold, it must not drop back immediately

### Task 3: Add Precision-Settle Motion Limits

Add config-backed settle-specific motion fields, separate from gross track:

- `precision_settle_max_rate_deg_s`
- `precision_settle_max_accel_deg_s2`
- `precision_settle_max_decel_deg_s2`
- `precision_settle_max_jerk_deg_s3`
- `precision_settle_entry_error_deg`
- `precision_settle_exit_error_deg`
- `precision_hold_entry_error_deg`
- `precision_hold_exit_error_deg`
- `precision_hold_max_rate_deg_s`
- `precision_hold_dwell_ms`

Rules:

- these are defaults only, not hardcoded hidden values
- they must validate against quantization and the stated physical limits

### Task 4: Change How Tracking Accel Is Commanded

Current behavior to replace:

- sending per-axis accel capability for every tracker retarget

Required behavior:

- command accel must be a policy output, not just “full capability”
- in `PRECISION_SETTLE`, accel must be explicitly reduced
- accel demand should scale with:
  - residual magnitude
  - residual rate
  - predicted residual at the next realizable command instant
  - state (`TRACK` vs `PRECISION_SETTLE`)

Important:

- do not collapse accel to zero
- do not reintroduce trailing/creep in gross-motion tracking
- separate “can chase target” from “should hit tiny correction aggressively”

### Task 5: Verify The Accel Unit Contract

Must produce a written contract for tracker command units:

- runtime internal accel unit
- command builder accel unit
- emitted JSON accel unit
- downstream drive expected accel unit
- UI display accel unit

This must be validated by:

- a unit test at the command-builder layer
- a tracker command emission test
- a replay test showing that logged accel matches intended engineering units

Until this is done, any conclusion from logged `1760.0` accel values is incomplete.

### Task 6: Improve Quantization-Aware Final Approach

Required behavior:

- the runtime should plan around the next realizable quantized target rather than repeatedly computing ideal continuous corrections and suppressing them

That means:

- expose the next realizable target band
- know whether the controller is “inside one-quantum actionable window”
- avoid repeated recomputation that alternates around the same threshold

### Task 7: Add Better Diagnostics

For every emitted or suppressed tracker tick, log:

- tracking state
- suppression category
- true hold category
- residual per axis
- predicted residual per axis
- planned quantized step
- residual carried forward
- shaped rate
- shaped accel
- commanded accel
- accel unit label

## Test Coverage Required For This Specific Problem

### Center Stability Tests

Add tests for:

- static target final approach from `1.0 deg`
- static target final approach from `0.5 deg`
- static target final approach from `0.25 deg`
- one-quantum dither around center
- two-quantum noise around center
- target enters hold band, exits hold band, and re-enters

Pass criteria:

- no repeated hold/track chatter
- bounded command reversal count
- bounded sign changes in emitted steps
- monotonic or intentionally damped convergence

### Acceleration Tests

Add tests for:

- accel command in gross tracking
- accel command in precision settle
- accel command for one-quantum correction
- accel command during reversal near center

Pass criteria:

- precision-settle accel must be materially lower than gross-track accel
- one-quantum correction must not request gross-motion accel
- accel units must match the documented contract exactly

### Combined Replay / Simulation Tests

Add acceptance scenarios for:

- slow target entering hold
- moving target decelerating to zero
- direction reversal near center
- diagonal target crossing center

Required outputs:

- max error
- max commanded accel
- accel histogram
- sign-change count
- suppression count by category
- true hold count
- time spent in `PRECISION_SETTLE`

## Recommended Implementation Order

1. Prove the accel unit contract.
2. Split `TRUE_HOLD` from pacing / quantization suppression.
3. Introduce `PRECISION_SETTLE`.
4. Add settle-specific accel/rate/jerk config.
5. Rework tracker accel command policy.
6. Add center-stability and accel acceptance tests.
7. Only then tune config values.

## Immediate Engineering Conclusion

If you do not change the center-state logic, tuning alone will keep going in circles.

If you do not change the tracker accel-command policy, the mount will continue seeing tiny retargets paired with unnecessarily aggressive motion authority.

Those two issues should be treated as the next primary refactor target.
