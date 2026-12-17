# Tracking Refactor End-State Document

## Purpose

This document defines the required end state for the WCS vector tracking stack in this repository. It is written as a control-plumbing reference for future refactoring work, not as a tuning note.

The target system is a production-grade tracker for a live industrial mount carrying a jerk-sensitive optical payload. The implementation must remain compatible with existing multicast integrations. Multicast transports and payload schemas are out of scope for change unless a separate integration program explicitly authorizes them.

## Scope

In scope:

- Tracking control runtime
- Tracking state machine
- Feedback conditioning used by tracking
- Latency accounting used by prediction
- Hold / settle / reacquire behavior
- Command emission and dispatch shaping
- Tracking diagnostics and acceptance telemetry
- Test coverage and validation harnesses

Out of scope:

- Multicast transport behavior, addresses, framing, or schemas
- Drive firmware changes
- Mechanical changes
- Final live gain tuning values

## Reality Check: Are The Expectations Meetable?

Yes, but not with the current evidence base and not with the current hold-phase behavior.

The requested performance target is broadly reasonable only if all of the following become true at the same time:

- End-to-end latency is bounded, measured, and used consistently.
- Prediction is based on a stable state estimate, not on mixed-age signals.
- Hold/settle behavior never creates stop-start cadence near the target.
- Quantization is treated as a physical constraint, not fought reactively.
- The system is verified against dynamic profiles that match the real requirement, not just unit-level wiring tests.

The present codebase does not yet demonstrate that. Current logs show tracking error excursions well above `0.2 deg` during live operation and repeated `VECTOR TRACK HOLD` events caused by cadence/quantization gating while error is still material. That is not a tuning-only symptom; it is a structural control-plumbing problem.

## Current Evidence From The Codebase

### Active Runtime

The active runtime is `VectorControlRuntime`, instantiated in [wcs_hmi/ui/main_window.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/ui/main_window.py:1198) and ticked from [wcs_hmi/ui/main_window.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/ui/main_window.py:2348).

### Structural Risks Already Visible

1. Hold behavior is overloaded.
   The runtime returns non-emission reasons such as `min emit period not reached` and `max emit period reached but residual still sub-quantum` from [_emit_decision()`](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:481). The UI then logs these as `VECTOR TRACK HOLD`, which conflates safety hold, tracker invalidity, cadence suppression, and quantization residual accumulation.

2. Hold-phase thresholds are large in live config.
   [config.ini](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/config.ini:169) sets `hold_enter_error_deg = 0.22`, effectively allowing the controller to stop actively driving while error is still on the order of the full requirement.

3. Latency compensation is additive but not state-estimator based.
   [_effective_compensation_delay_sec()`](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:433) sums multiple latency terms, and prediction then applies a simple forward lead in [runtime.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:124). This can work for stable constant-velocity cases but is not enough proof for aggressive dynamic motion where delay variation and target acceleration matter.

4. Runtime timing and sample timing are mixed.
   The controller computes `dt` from `time.monotonic()` in [runtime.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:104), while divergence checks use tracker sample timestamps in [runtime.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/runtime.py:314). This split is acceptable only if timing contracts are explicit and validated. They are not yet formalized.

5. Quantization suppression can preserve residual while refusing emission.
   [wcs_hmi/tracking/vector_control/quantization.py](/D:/Organised/Development/Scorpion%20WCS/wcs_control_console_v6/wcs_hmi/tracking/vector_control/quantization.py:53) accumulates residual and suppresses emission below threshold. Combined with cadence gating, this creates exactly the stop-start pattern that appears in logs.

6. The codebase still contains overlapping tracking stacks.
   There is an active `vector_control` runtime and a separate `tracking/control_v2` tree present in the repository. Even if one is inactive, this is a production risk because it dilutes ownership and acceptance criteria.

7. Test coverage is structural, not performance-certifying.
   Existing tests confirm wiring, guard behavior, wrap handling, and config validation, but explicitly do not certify `<= 0.2 deg` tracking accuracy under full dynamic scenarios.

## Bottom Line Assessment

The current implementation is not yet production-grade for the stated mission.

Primary reason:

- The system does not yet have a cleanly separated tracking state machine with deterministic behavior through `TRACK`, `SETTLE`, `HOLD`, `REACQUIRE`, `DEGRADED`, and `FAULTED` states.

Secondary reasons:

- No closed-loop acceptance suite proves the true dynamic requirement.
- Hold-phase behavior is structurally unstable.
- Latency/prediction plumbing is not yet rigorous enough for a strong production claim.
- Diagnostics do not yet expose the exact signals needed to tune or certify the system.

## Required End State

The refactor is complete only when all statements below are true.

### Architecture

1. There is exactly one production tracking runtime.
2. All tracking decisions flow through one explicit state machine.
3. State transitions are deterministic, logged, and test-covered.
4. No control-critical behavior depends on UI-side special cases.
5. No control-critical thresholds are hardcoded in runtime code except mathematical constants.
6. All tunable behavior is sourced from validated configuration.
7. Multicast transport behavior is unchanged.

### Control Behavior

1. The controller never enters a pseudo-hold merely because emission was cadence-limited or sub-quantum.
2. `HOLD` means a true commanded hold / authority withdrawal state, not “no command emitted this tick.”
3. Near-target behavior is continuous and monotonic, without chatter, polarity flipping, or stop-start cadence.
4. Quantization is explicitly integrated into the planner so the loop remains smooth at one-quantum scale.
5. Prediction uses a coherent state estimate and bounded latency model.
6. Reacquire ramps authority intentionally and measurably.
7. Dual-axis vector motion cannot starve one axis under diagonal or curved target motion.
8. The controller behaves safely and predictably through static, constant-rate, accelerating, decelerating, reversal, diagonal, wrap-crossing, dropout, and reacquire scenarios.

### Production Acceptance

1. The repo contains an automated acceptance suite that tests the real requirement envelope.
2. The suite emits machine-readable results and human-readable summaries.
3. The suite includes pass/fail thresholds for error, smoothness, latency handling, stability, and safety state transitions.
4. The suite must pass before any “production-ready” claim is made.

## Refactoring Goals By Workstream

### Workstream 1: Collapse To One Tracking Pipeline

Goal:

- Establish one authoritative runtime and one authoritative tracking state machine.

Required actions:

- Remove or archive dead/experimental tracking paths from production control flow.
- Document the single active call path from tracker sample intake to downstream drive command emission.
- Make runtime ownership independent of `MainWindow` presentation concerns.

Done when:

- A new engineer can point to one source of truth for tracking decisions.

### Workstream 2: Replace Implicit Modes With An Explicit State Machine

Required states:

- `IDLE`
- `TRACK`
- `SETTLE`
- `HOLD`
- `REACQUIRE`
- `DEGRADED`
- `FAULTED`

Rules:

- Every transition has a named cause.
- Every cause is logged with timestamp and relevant metrics.
- Non-emission due to pacing or quantization is not a state transition.
- `HOLD` is reserved for true safety/authority withdrawal conditions.

Done when:

- State transition logs explain every unstable event without reading code.

### Workstream 3: Rebuild Hold-Phase Logic

Problem to solve:

- Current hold-phase behavior is unstable because cadence gating and quantization suppression masquerade as hold behavior while nontrivial error remains.

Required end state:

- Near target, the controller either:
  - continues bounded micro-corrections using realizable quantized planning, or
  - intentionally transitions into a true hold state only when residual error, residual rate, and predicted future error are all within validated hold bounds.

Rules:

- Hold entry must require more than instantaneous position error alone.
- Hold exit must be hysteretic.
- Hold logic must account for quantization, residual accumulation, and prediction horizon.
- No chatter across hold boundary.

Done when:

- Static and low-rate profiles converge without repeated alternation between drive and no-drive behavior.

### Workstream 4: Formalize Latency And Prediction Plumbing

Required end state:

- Every latency term has a precise definition, source, unit, freshness rule, and confidence level.

Must distinguish:

- tracker sample age
- tracker processing latency
- transport age
- WCS queue latency
- downstream actuation latency
- feedback observation latency

Rules:

- Prediction must consume a coherent state vector and a coherent latency model.
- Mixed timestamp domains must be documented and validated.
- If latency confidence is poor, the runtime must degrade gracefully rather than overlead.

Done when:

- Prediction quality can be audited from logs without inference.

### Workstream 5: Improve State Estimation

Required end state:

- The tracking runtime uses a consistent target-state estimate suitable for the control problem.

Minimum expectation:

- position estimate
- rate estimate
- estimator freshness / confidence

Preferred behavior:

- acceleration-aware prediction for dynamic profiles
- bounded smoothing that does not add opaque lag

Rules:

- Estimation logic must be separately testable.
- No hidden filters inside unrelated UI logic.

### Workstream 6: Make Quantization A First-Class Constraint

Required end state:

- The planner knows the drive can only realize integer-like command fields and approximately `0.088 deg` angular steps.

Rules:

- Quantization handling must produce smooth behavior near final approach.
- Residual accumulation must not generate hidden integrator-like behavior without observability.
- The runtime must expose residual state directly in diagnostics.
- Direction changes across small residuals must be damped and hysteretic.

Done when:

- One-quantum-scale motion is understandable, stable, and reproducible.

### Workstream 7: Separate Safety Holds From Control Holds

Required categories:

- tracker invalid hold
- mount feedback stale hold
- divergence reject hold
- safety gate hold
- operator hold
- control settle hold
- pacing suppression
- sub-quantum accumulation

Rules:

- These must never share the same operator-facing status text.
- Logs and telemetry must identify which category occurred.

Done when:

- “hold” in logs always means one specific thing.

### Workstream 8: Production Diagnostics

Required outputs per control tick or sampled at a bounded diagnostic rate:

- tracking state
- state transition cause
- predicted target position
- measured mount position
- position error per axis
- vector error magnitude
- estimated target rate per axis
- measured mount rate per axis
- effective delay used for prediction
- emitted command target / velocity / accel
- quantized emitted step per axis
- residual per axis
- pacing suppression reason
- hold category
- tracker freshness metrics
- feedback freshness metrics

Done when:

- A log review can determine whether a bad run failed due to tracker quality, latency, quantization, control law, dispatch starvation, or downstream realization.

## Test Coverage Required Before Production Claim

The refactor is incomplete until the following test layers exist.

### 1. Unit Tests

Must cover:

- state machine transitions
- hold hysteresis
- settle entry / exit
- divergence reject
- reacquire ramp
- wrap crossing
- quantized residual accumulation
- direction reversal near quantum scale
- pacing logic independent of hold state
- latency-term aggregation
- estimator behavior on stale / jittery / dropped samples

### 2. Component Tests

Must cover:

- runtime tick behavior using deterministic virtual time
- estimator + controller integration
- feedback conditioning + controller integration
- command dispatch behavior under pan-only, tilt-only, and dual-axis motion

### 3. Closed-Loop Simulation Tests

Must cover at minimum:

- static target
- low-rate constant velocity
- medium-rate constant velocity
- `7 deg/s` constant velocity
- acceleration ramps
- deceleration into hold
- S-curve trajectory
- reversal trajectory
- diagonal vector trajectory
- pan wrap crossing near `+/-180`
- tracker dropout and reacquire
- feedback latency step change
- latency jitter
- velocity feedback quantized-to-zero defect
- asymmetric axis capability cases

### 4. Robustness / Fuzz Tests

Must vary:

- tracker sample rate
- tracker sample jitter
- packet delay
- packet dropout bursts
- feedback timestamp irregularities
- quantization thresholds
- config bounds near valid limits

### 5. Hardware-Representative Acceptance Tests

Must be runnable against:

- simulation
- recorded telemetry replay
- live mount in a guarded test mode

Must report:

- max absolute error
- RMS error
- 95th percentile error
- 99th percentile error
- settling time
- overshoot
- sign-change count near hold
- command rate
- command reversals per second
- hold entries
- reacquire count
- divergence reject count

## Acceptance Outputs Required

Every acceptance run must produce:

1. A scenario manifest.
2. A machine-readable result file, such as JSON.
3. A CSV or parquet time-series trace.
4. A concise summary report.
5. A pass/fail decision per requirement.

### Mandatory Per-Scenario Metrics

- scenario name
- config hash
- code commit or working tree identifier
- duration
- target profile definition
- worst-case position error per axis
- worst-case vector error
- RMS vector error
- time above `0.2 deg`
- time above `0.5 deg`
- settle completion time
- number of hold transitions
- number of pacing suppressions
- number of quantization suppressions
- number of command polarity reversals
- max command velocity
- max command accel
- max estimated latency

## Minimum Production Gates

The system is not production-ready unless all gates pass.

### Gate A: Functional

- All unit, component, and simulation tests pass.
- No ambiguous hold-state logging remains.
- No inactive parallel control path remains in production flow.

### Gate B: Stability

- Static and near-hold scenarios show monotonic or intentionally damped convergence.
- No repeated drive/no-drive chatter around the target.
- No axis starvation under diagonal motion.

### Gate C: Dynamic Accuracy

- The acceptance suite demonstrates the required error envelope across the stated motion classes.
- This must be demonstrated with the actual configured latency and quantization assumptions.

### Gate D: Safety

- Tracker invalidity, stale feedback, divergence spikes, and safety-gate blocks all produce deterministic safe behavior.
- Reacquire authority is bounded and verified.

### Gate E: Observability

- Any failure can be diagnosed from generated artifacts without adding ad hoc logs.

## Specific Instructions For A Future Codex Refactor

These instructions are intentionally strict because previous refactors addressed secondary symptoms instead of primary causes.

1. Do not modify multicast transport code or schemas.
2. Do not start with tuning.
3. First produce the explicit tracking state machine and make all control decisions route through it.
4. Separate true hold states from non-emission conditions.
5. Remove or quarantine dead/duplicate tracking paths before changing control law details.
6. Move every non-mathematical threshold into validated configuration.
7. Make latency and prediction terms observable before claiming compensation improvements.
8. Add acceptance tests for hold-phase stability before changing gains.
9. Do not claim success because one scenario improves; the full scenario matrix must pass.
10. Prefer reversible config changes over code changes only after the control plumbing is made coherent.

## Recommended Refactor Order

1. Document current production call path and freeze transport boundaries.
2. Introduce explicit tracking state machine types and transition logging.
3. Reclassify hold causes and remove pseudo-hold semantics from pacing/quantization suppression.
4. Refactor latency and estimator plumbing into isolated, testable modules.
5. Refactor quantization-aware near-target planning.
6. Build closed-loop acceptance harness with deterministic time and scenario manifests.
7. Only then tune configuration on simulation, replay, and live guarded tests.

## What Must Be Proven, Not Assumed

The final refactor must prove all of the following with artifacts:

- The system can track across the required motion envelope.
- Hold-phase instability is removed.
- The runtime remains smooth under quantization and latency.
- Dual-axis vector motion remains balanced.
- Tracker dropouts and reacquire events are safe.
- No hardcoded control bias remains outside mathematical constants and default config values.

## Present Conclusion

The current codebase has meaningful groundwork:

- config validation is stronger than usual
- feedback-conditioning awareness exists
- quantization is at least acknowledged
- some structural regressions are already covered by tests

But the core production blockers are still open:

- ambiguous hold semantics
- unstable near-hold behavior
- insufficient acceptance coverage for the real requirement
- incomplete control-state architecture

The next refactor should be judged successful only if it removes those primary blockers, not if it merely improves one or two traces.
