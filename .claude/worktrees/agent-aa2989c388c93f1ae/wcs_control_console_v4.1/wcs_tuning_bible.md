# WCS Visual Servo Tuning Bible
## Pan-Tilt Mount — Strapped-Down Camera — 0–15 °/s Target Range

**System:** `wcs_control_console_v4`  
**Applies to:** `config.ini` tracking sections  
**Drive ceiling:** 40 °/s pan, 30 °/s tilt  
**Operational target ceiling:** 15 °/s  
**Document status:** Engineering reference — read in full before first real-system commissioning

---

## Contents

1. [How the Control Loop Works](#1-how-the-control-loop-works)
2. [Parameter Map — Every Knob and What It Does](#2-parameter-map)
3. [Root-Cause Analysis: Why the Conservative Tune Would Not Move](#3-root-cause-no-motion)
4. [Interaction Traps — Parameter Pairs That Deadlock Each Other](#4-interaction-traps)
5. [Staged Commissioning Procedure](#5-staged-commissioning)
6. [Symptom → Root Cause → Fix Table](#6-symptom-table)
7. [Recommended Config Values by Stage](#7-config-values-by-stage)
8. [Feed-Forward Path — Correctness Analysis](#8-feed-forward-analysis)
9. [Safety Architecture](#9-safety-architecture)
10. [Diagnostic Logging Reference](#10-diagnostic-logging)

---

## 1. How the Control Loop Works

Understanding the signal chain is a prerequisite for tuning. Parameters in isolation mean nothing — they interact across five sequential stages.

### 1.1 Signal chain (one axis, one cycle)

```
Tracker                Mount feedback
(pan/tilt error, deg)  (angle_deg, rate_deg_s)
        |                      |
        +----------+-----------+
                   |
           [ LOS Combiner ]
           los_measured = mount_angle + camera_error
           (reconstructs inertial line-of-sight)
                   |
           [ α-β-γ Estimator ]
           Smooths LOS into: angle, rate, accel estimates
           Config: alpha, beta, gamma
                   |
           [ Latency Predictor ]
           Advances state by total pipeline delay (~60 ms)
           Output: predicted_angle, predicted_rate
                   |
           [ Outer Loop PID + Feed-Forward ]
           cmd_rate = FF_rate + kp*predicted_error + kd*rate_error + ki*integral
           Config: kp, kd, ki, ff_rate_scale
                   |
           [ Trajectory Generator ]         ← PRIMARY SAFETY LAYER
           Applies jerk → accel → rate limits
           Output: command_position, command_velocity
                   |
           [ Command Dispatch ]
           MoveToPositionDeg sent via TCP to drive controller
           Gated by: require_feedback_advance, min_command_delta_deg,
                     feedback_timeout_ms, safety_gate
```

### 1.2 Critical detail: what the drive actually receives

The drive receives a `MoveToPositionDeg` command with:
- `target_deg` = `trajectory.command_position_deg` (clamped to drive limits)
- `velocity` = `trajectory.command_velocity_deg_s` (clamped to `max_*_rate_deg_s`)
- `accel` = `max_*_accel_deg_s2` (fixed from trajectory config — NOT the instantaneous accel estimate)

The drive then profiles its own motion internally to reach that position at the given velocity with that acceleration. The WCS is issuing a new target every `command_period_sec` (20 ms). The drive treats each new command as a moving target update. This means:

- The drive does not wait for each command to complete before accepting the next
- The rate fed as `velocity` is the drive's profiling limit for that move, not a direct rate command
- If `velocity` is very small, the drive will reach the target slowly — even if it is nearby

### 1.3 Center-hold logic

When camera error falls within the deadband AND the mount rate AND the estimated LOS rate are both very low, the system enters **center-hold**:

- `commanded_rate = 0`
- `command_position = mount.angle_deg` (re-anchored each cycle)
- This continues until error exits the *release* deadband (which is larger than the *engage* deadband — hysteresis)

Center-hold is the mechanism for static target precision. It is **not** a bug — but it will prevent motion if it activates prematurely on a moving target.

### 1.4 Trajectory re-anchor logic

Inside the trajectory generator, if:

```
abs(current_following_error) >= 0.5 * max_following_error_deg
AND commanded_rate is in the opposite direction to the following error
```

…the trajectory command position is snapped back to mount.angle_deg. This is designed to recover from stale trajectory state after a hold. **If max_following_error_deg is too small, this fires constantly at low commanded velocities**, resetting the position command to the mount's current position every cycle — producing no net motion.

---

## 2. Parameter Map

### 2.1 `[tracking_estimator]` — LOS state estimator

| Parameter | Effect | Typical range | Increase if | Decrease if |
|---|---|---|---|---|
| `alpha_pan/tilt` | Angle correction per cycle | 0.2 – 0.5 | Angle lags measurement | Angle estimate is noisy/jumpy |
| `beta_pan/tilt` | Rate correction per cycle | 0.05 – 0.25 | Rate estimate lags speed changes; FF is slow to respond | Rate estimate oscillates; overshoot on acceleration |
| `gamma_pan/tilt` | Accel correction per cycle | 0.005 – 0.03 | Accel estimate won't build up (rarely needed) | Accel estimate oscillates and disturbs rate |
| `measurement_jump_reject_deg` | Max single-cycle LOS step before re-init | 1.5 – 5.0 | Estimator re-inits on fast genuine motion | Tracker glitches inject large errors |
| `min_dt_sec` | Minimum timestep assumed | 0.005 – 0.02 | — | — (leave at 0.01) |
| `max_dt_sec` | Maximum timestep clamped | 0.1 – 0.5 | — | — (leave at 0.25) |

**Physical interpretation of beta:**

At 50 Hz with `beta = 0.06`, a step change in target speed is absorbed over approximately `1/beta = 17` cycles = **340 ms**. During that ramp-up, the FF term undershoots the real target rate, and `kp` must compensate. With `beta = 0.12`, the same ramp takes ~8 cycles = **160 ms**. For 0–15 °/s coverage, 0.10–0.15 is appropriate.

**Warning:** `measurement_jump_reject_deg` must be larger than the maximum per-cycle LOS displacement a genuine fast target can produce. At 15 °/s and 50 Hz, that is 0.30°/cycle. Keep this value above 1.0°; values below 0.5° will cause constant re-inits on fast targets.

---

### 2.2 `[tracking_latency]` — Latency predictor

| Parameter | Effect | Notes |
|---|---|---|
| `upstream_tracker_latency_sec` | Tracker processing + network delay | Measure with timestamps if possible |
| `processing_latency_sec` | WCS processing delay | Usually 5–10 ms |
| `tracker_filter_latency_sec` | Tracker's internal filter group delay | Depends on tracker |
| `command_transport_latency_sec` | TCP command transit time | Usually 5–15 ms on local network |
| `drive_response_latency_sec` | Drive profiler first-response delay | Usually 5–20 ms |
| `min_lead_scale` | Minimum lead fraction (near center) | 0.3 – 0.6 |
| `full_lead_error_deg` | Error at which full lead is applied | 0.8 – 2.5 |
| `closing_lead_scale` | Lead multiplier when closing on target | 0.5 – 0.8 |

**Total lead time** = sum of all `*_latency_sec` entries. Default = 60 ms. This is the time horizon over which the predicted LOS is computed. Errors here cause systematic pointing offset — the mount aims where the target *will be* based on a wrong latency estimate.

**`full_lead_error_deg`** controls when the predictor applies full vs partial lead compensation. When camera error is small (target near center), it is undesirable to apply full lead — the target is nearly stationary relative to the camera, so a strong lead prediction can pull the mount past the target. The lead is scaled from `min_lead_scale` at zero error to 1.0 at `full_lead_error_deg`. For low-speed targets, reducing this value (e.g. 1.0–1.2°) ensures full lead kicks in at smaller errors.

---

### 2.3 `[tracking_outer_loop]` — PID + Feed-Forward

| Parameter | Effect | Typical range | Increase if | Decrease if |
|---|---|---|---|---|
| `kp_pan/tilt` | Proportional: deg error → deg/s command | 0.10 – 0.40 | Persistent lag at constant speed | Oscillation around target |
| `kd_pan/tilt` | Derivative: rate error → deg/s command | 0.03 – 0.15 | Oscillation persists after kp reduction | Motion feels sluggish, overdamped |
| `ki_pan/tilt` | Integral: accumulated error → deg/s command | 0.0 – 0.05 | Steady-state offset on constant-rate targets | Windup oscillation after transients |
| `ff_rate_scale_pan/tilt` | Fraction of predicted LOS rate fed forward | 0.6 – 1.0 | Lag at constant speed despite good estimator | Overshoot on acceleration; oscillation |
| `closing_ff_rate_scale` | FF scale multiplier when closing on target | 0.5 – 0.8 | Mount undershoots on deceleration | Mount overshoots, rubber-bands |
| `reversal_ff_rate_scale` | FF scale multiplier at direction reversal | 0.4 – 0.7 | Lag after reversal | Overshoot at reversal |
| `integral_limit_deg` | Maximum integral accumulation (deg) | 0.5 – 3.0 | Integral limited too quickly | Integral windup after saturation |

**How `kp` interacts with `ff_rate_scale`:**

The commanded rate is:

```
cmd_rate = (predicted_rate × ff_scale) + kp × predicted_error + kd × rate_error
```

At steady tracking (constant target speed, zero error), the FF term carries all the load. The PID terms are zero. If FF scale is 1.0 and the estimator is accurate, kp need only handle transients — so it can be low.

If FF scale is reduced (e.g. 0.72), the system permanently undershoots target rate by (1 - 0.72) = 28%. At 15 °/s target this is 4.2 °/s deficit. kp must generate this from predicted_error:

```
required_error = 4.2 / kp_tilt = 4.2 / 0.2 = 21°
```

This means the mount needs to lag 21° behind the target before kp generates enough command to close the gap. **This was the primary defect in the original tilt configuration.** The tilt axis would perpetually lag by a large margin at any significant speed. The correct fix is to raise `ff_rate_scale_tilt` to match `ff_rate_scale_pan`, not to raise kp.

**Why ki should stay at zero until late commissioning:**

The integral accumulates `predicted_error × dt` every cycle. If the system is oscillating or the gains are mis-tuned, the integral will wind up during the overshoot phase and create a sustained bias in the opposite direction. Enable ki only when: (a) kp and kd are stable, (b) you observe consistent steady-state offset at constant-rate targets (which indicates the FF is slightly wrong), and (c) you have verified the system does not oscillate under those conditions.

---

### 2.4 `[tracking_trajectory]` — Trajectory generator (primary safety layer)

| Parameter | Effect | Notes |
|---|---|---|
| `max_pan_rate_deg_s` | Ceiling on commanded velocity (pan) | Set 20–25% above max target speed |
| `max_tilt_rate_deg_s` | Ceiling on commanded velocity (tilt) | Set 20–25% above max target speed |
| `max_pan_accel_deg_s2` | Max rate of velocity change (pan) | Controls how fast the mount can build speed |
| `max_tilt_accel_deg_s2` | Max rate of velocity change (tilt) | |
| `max_pan_jerk_deg_s3` | Max rate of accel change (pan) | **Primary wild-motion safeguard** |
| `max_tilt_jerk_deg_s3` | Max rate of accel change (tilt) | |
| `max_following_error_deg` | Max distance trajectory may lead mount | **Must be generous — see Section 3** |
| `command_period_sec` | How often a new command is sent to drive | 20 ms (50 Hz) nominal |

**`max_following_error_deg` — the most misunderstood parameter:**

This controls how far ahead of the physical mount the trajectory command position is allowed to be. It is **not** a tracking accuracy target — it is a trajectory leash length. If the drive is executing a move and the trajectory has advanced by more than this value, the trajectory re-anchors to the mount.

Setting this too small (e.g. 1.0–1.5°) creates a deadlock at low speeds:
- Trajectory generates a 0.5 °/cycle advance
- At 50 Hz, following_error builds at 25 °/s... but the drive is still profiling the *previous* position command
- Following error hits 0.5 × max_following_error, re-anchor fires, position command is reset to mount
- Net displacement: zero. The mount never moves.

**Rule of thumb:** `max_following_error_deg` should be approximately `max_rate × command_period × 3` = at least 3 command cycles of motion buffer. For 18 °/s pan at 20 ms period: `18 × 0.02 × 3 = 1.08°` minimum. **Use 2.5–3.0° as a conservative safe value for commissioning.**

**Jerk limits and physical motion feel:**

Jerk (°/s³) caps how quickly commanded acceleration can change. At 50 °/s³ jerk, to ramp velocity from 0 to 15 °/s requires `accel_time = sqrt(2 × 15 / 50) = 0.77 s` (through the jerk-limited accel phase). At 100 °/s³, this is 0.55 s. On a heavy mount this ramp time prevents the violent impulse that would otherwise occur at engage. **For first real-system tests, halve the jerk limits from whatever you have. You can always raise them.**

---

### 2.5 `[tracker_control]` — Command dispatch gating

| Parameter | Effect | Notes |
|---|---|---|
| `deadband_pan_deg` | Camera error below which center-hold engages | Engage threshold |
| `deadband_tilt_deg` | " | |
| `release_deadband_pan_deg` | Camera error above which center-hold releases | Must be > engage deadband |
| `release_deadband_tilt_deg` | " | |
| `min_command_delta_deg` | Minimum position change to send a new command | Filters redundant commands |
| `min_feedback_delta_deg` | Minimum feedback advance to allow next command | Part of feedback-advance gate |
| `feedback_timeout_ms` | Max wait for feedback advance before forcing next cmd | Prevents deadlock if drive is stalled |
| `require_feedback_advance` | Gate next command on feedback advancing | Prevents command flooding |
| `max_rate_pan_deg_s` | *(currently unused in tracking path — see note)* | Used in legacy tracker slew path |
| `max_step_pan_deg` | *(currently unused in tracking path — see note)* | Used in legacy tracker slew path |

**Important note on `max_rate_*` and `max_step_*` in `[tracker_control]`:**

These values exist in the config and were used by an earlier simpler tracker-slew path. In the current tracking controller path (`wcs_hmi/tracking/controller.py` → `outer_loop.py` → `trajectory.py`), the velocity ceiling comes from `[tracking_trajectory].max_*_rate_deg_s`, not from `[tracker_control].max_rate_*`. Do not rely on `tracker_control.max_rate_pan_deg_s` as a safety ceiling in the current architecture — it has no effect on the advanced tracking path.

**`require_feedback_advance` interaction:**

When `require_feedback_advance = true`, the system will not send a new tracking command until one of:
1. The feedback timestamp has advanced past the time of the last command, OR
2. The feedback angle has changed by at least `min_feedback_delta_deg` since the last command, OR
3. `feedback_timeout_ms` has elapsed since the last command

If the drive is slow to report feedback (e.g. 100+ ms between telemetry packets), and `feedback_timeout_ms` is too short, the system will withhold commands even when the trajectory has advanced. The result is intermittent or stuttered motion. **Set `feedback_timeout_ms` to at least 3× your nominal telemetry packet interval.**

---

### 2.6 `[tracking_loss]` — Divergence and loss detection

| Parameter | Effect | Increase if | Decrease if |
|---|---|---|---|
| `divergence_error_deg` | Min error before divergence can be declared | Spurious trips on large acquisitions | Mount runs away for too long before tripping |
| `divergence_growth_deg` | Error must grow this much per cycle to count | False trips on noise | Slow growth not detected |
| `divergence_cycles` | Consecutive worsening cycles to declare divergence | False trips on brief manoeuvres | Too slow to respond to real runaway |
| `prediction_hold_time_sec` | How long to track on prediction after tracker loss | Target temporarily occluded | Risk of runaway on mis-prediction grows with time |
| `lost_rate_decay_time_sec` | How fast predicted rate decays when tracking lost | Abrupt stop on track loss | Mount coasts too long on stale rate |
| `confidence_min` | Minimum tracker confidence to use measurement | Tracker reports fluctuating confidence | Low-quality measurements accepted |

---

### 2.7 `[tracking_input]` — Input gating

| Parameter | Notes |
|---|---|
| `max_usable_camera_error_deg` | **Must not be 0.** Zero disables the guard entirely, allowing any tracker glitch to drive the mount. Set to the maximum plausible error for your camera FOV — typically 10–20°. |
| `stale_tracker_timeout_sec` | 10.0 is very generous. If tracker drops out, mount will hold prediction for `prediction_hold_time_sec` then stop — the stale timeout is a backstop. Leave at 10.0 unless tracker has long silent periods. |
| `stale_feedback_timeout_sec` | 200 ms. If drive telemetry stops for longer than this, tracking stops. Leave at 0.2. |

---

## 3. Root-Cause Analysis: Why the Conservative Tune Would Not Move

The tuned config published in the previous iteration set `max_following_error_deg = 1.2`. This created a cascading failure:

**Step 1:** Trajectory generates a small position advance each cycle (e.g. at 5 °/s, this is 0.10° per 20 ms cycle).

**Step 2:** The re-anchor condition in `trajectory.py` line 66 fires when:
```python
abs(current_following_error) >= 0.5 * max_following_error_deg   # 0.5 × 1.2 = 0.6°
AND commanded_rate and following_error have opposite signs
```

**Step 3:** With jerk-limited acceleration, the command velocity builds slowly. During the jerk ramp, the commanded rate may temporarily be smaller than mount rate (e.g. mount has slight drift), triggering the opposite-sign condition at following errors well below 0.6°.

**Step 4:** Re-anchor fires → `command_position = mount.angle_deg`, `command_velocity = mount.rate_deg_s`. Net motion command: zero displacement from current position.

**Step 5:** `require_feedback_advance = true`. Drive receives a command for its current position, does not move meaningfully. Feedback does not advance by `min_feedback_delta_deg = 0.06°`. The dispatch gate blocks the next command.

**Step 6:** `feedback_timeout_ms = 250` eventually unblocks the gate. But the trajectory has already re-anchored again. Loop repeats. **Net result: mount appears frozen.**

**Secondary contributor — center-hold:**

With `max_following_error_deg` so tight, the `predicted_error_deg` (= predicted_angle - mount_angle) stays near zero (because the trajectory is re-anchoring to mount every cycle). The center-hold condition checks `predicted_error_mag <= max(release_deadband, 2 × engage_deadband)`. If this is satisfied alongside low mount rate (which it will be, since the mount isn't moving), center-hold engages and commands rate = 0 explicitly.

**The fix:** `max_following_error_deg` must be large enough that at least 2–3 cycles of commanded motion can accumulate before the re-anchor condition could possibly fire. The original value of 2.2° is correct and should not be reduced below 2.0° for any commissioning stage.

---

## 4. Interaction Traps — Parameter Pairs That Deadlock Each Other

These are the non-obvious couplings where changing one parameter without changing another creates a silent failure mode.

### Trap 1: `max_following_error_deg` × `max_*_jerk_deg_s3`

**Failure mode:** Low jerk limit causes slow velocity ramp-up. During the ramp, commanded rate may transiently be lower than any residual mount drift. This triggers the opposite-sign re-anchor condition repeatedly. Effective commanded displacement: zero.

**Rule:** If you lower jerk limits, you must either (a) accept a larger `max_following_error_deg`, or (b) raise `feedback_timeout_ms` so the gate does not block while the ramp builds.

**Safe ratio:** `max_following_error_deg ≥ (max_rate / max_jerk) × max_rate × 1.5`  
For pan: `(18 / 50) × 18 × 1.5 = 9.7°` — this is the minimum following error headroom to survive the full jerk ramp. In practice 2.5° works because the re-anchor condition requires both criteria (magnitude AND direction opposition), but this illustrates why tight following error is dangerous with low jerk limits.

### Trap 2: `ff_rate_scale_tilt` × `kp_tilt`

**Failure mode:** Low FF scale means kp must correct a permanent rate deficit. Required correction = `(1 - ff_scale) × target_rate / kp`. At high speeds this requires enormous predicted_error, which the system never reaches (because the mount eventually runs away or the divergence detector trips).

**Rule:** `ff_rate_scale` should be ≥ 0.85 for both axes. If you suspect FF is causing instability, lower it cautiously — but always raise kp proportionally to compensate.

### Trap 3: `require_feedback_advance` × `feedback_timeout_ms` × `command_period_sec`

**Failure mode:** If the drive telemetry arrives at a slower rate than `feedback_timeout_ms`, and feedback timestamp is not advancing reliably, the gate blocks every cycle. Combined with short `feedback_timeout_ms`, the system sends commands at `feedback_timeout_ms` intervals rather than `command_period_sec`. At 250 ms timeout this is 4 Hz command rate — insufficient for smooth tracking.

**Rule:** `feedback_timeout_ms` should be at least 3× the nominal drive telemetry period. If nominal telemetry is 50 ms (20 Hz), set `feedback_timeout_ms = 200`. If telemetry is 100 ms, set 350–400 ms.

### Trap 4: `divergence_error_deg` × `beta`

**Failure mode:** Low `beta` means the rate estimate builds slowly. During a fast target manoeuvre, the actual camera error grows faster than the estimator tracks. The divergence detector sees growing error with a command that is undershooting (because FF is based on underestimated rate) and trips the divergence flag — even though the system is not actually diverging, just temporarily undershooting.

**Rule:** If you raise beta (faster rate tracking), divergence is less likely to false-trip on acceleration transients. If you lower beta, widen `divergence_error_deg` or raise `divergence_cycles`.

### Trap 5: `max_usable_camera_error_deg = 0` (disabled)

**Failure mode:** A tracker glitch — a brief mis-detection, target obscuration, or frame drop causing a centroid jump — injects an arbitrarily large camera error into the LOS combiner. At the next cycle, `los_measured = mount_angle + 35°` (for example). The estimator's jump-reject may catch this if the jump exceeds `measurement_jump_reject_deg`, but if the glitch is sustained for two cycles the estimator re-inits to the glitch position and begins commanding the mount toward it at maximum rate.

**This must not be left at zero on a heavy, powerful system.** Set it to the maximum physically possible camera error for your field of view.

---

## 5. Staged Commissioning Procedure

Each stage must be completed and signed off before proceeding to the next. Do not skip stages on a heavy mount.

### Stage 0 — Simulator validation

Run with `simulated_telemetry = true`.

- [ ] Tracking controller engages and reports `TRACKING` state
- [ ] Commanded position advances when a simulated camera error is injected
- [ ] Center-hold engages when error drops to zero; mount holds
- [ ] Divergence detection trips when a persistent large error is injected
- [ ] Track-lost hold activates when tracker signal is withdrawn; re-engages on return
- [ ] No motion when tracker is not active

**Pass criteria:** All of the above observed in diagnostics log. No unexplained freezes or oscillations in simulator.

### Stage 1 — Real system, drives enabled, tracker disabled

Mount moved only by joystick. Purpose: verify drive communication, telemetry health, safety gates.

- [ ] Joystick moves mount smoothly at low speeds
- [ ] Soft limits halt motion correctly
- [ ] EStop brings both axes to stop cleanly
- [ ] Drive telemetry is received at expected rate; `stale_feedback_timeout_sec` not triggering spuriously
- [ ] `feedback_timeout_ms` verified against actual telemetry interval

### Stage 2 — Real system, tracker enabled, static target

Tracker pointed at a fixed, well-lit static target. Camera error should be near zero after acquisition.

Config for this stage (see Section 7):
- `max_pan_rate_deg_s = 8.0`, `max_tilt_rate_deg_s = 6.0`
- `max_pan_jerk_deg_s3 = 25.0`, `max_tilt_jerk_deg_s3 = 12.0`
- `ff_rate_scale_pan = 0.7`, `ff_rate_scale_tilt = 0.7`
- `kp_pan = 0.15`, `kp_tilt = 0.12`

Checks:
- [ ] Tracker engages and mount slews to target — observe diagnostics for `TRACKING` state
- [ ] Center-hold activates once on target; `commanded_rate = 0`
- [ ] Mount does not oscillate around target
- [ ] Manual nudge (joystick bump) — tracker should recover and re-acquire
- [ ] Cover camera — track-lost hold activates; uncover — re-acquires
- [ ] No unexpected large motion on tracker engage/disengage

**If mount will not move at all in this stage:** Check Section 3. Verify `max_following_error_deg ≥ 2.2`, verify `feedback_timeout_ms` ≥ 3× telemetry interval, verify tracker confidence is above `confidence_min` in diagnostics.

### Stage 3 — Real system, slow moving target (1–5 °/s)

Use a moving target (vehicle, gimbal, operator walking) at low speed.

Config: Stage 2 config with `ff_rate_scale = 0.85` on both axes, `beta = 0.10`, rate limits raised to 12 °/s.

Checks:
- [ ] Mount follows target smoothly without large lag
- [ ] Diagnostics show `ff_scale` terms contributing (not just kp)
- [ ] No oscillation
- [ ] Acceleration from rest: note any lag — if lag > ~0.5 s, raise `beta` toward 0.15
- [ ] Deceleration to stop: note any overshoot — if overshoot visible, lower `closing_ff_rate_scale`

### Stage 4 — Real system, operational speed (5–15 °/s)

Config: Final values from Section 7. Increment target speed in steps: 5, 8, 12, 15 °/s. Spend at least 5 minutes at each speed before proceeding.

Checks:
- [ ] Mount tracks at each speed without oscillation
- [ ] Transition between speeds is smooth (no lurch)
- [ ] Divergence detector does not false-trip
- [ ] Pan and tilt latency appear matched (no systematic axis lag difference)
- [ ] At 15 °/s, trajectory saturation flag (`SAT`) in diagnostics is absent or rare

---

## 6. Symptom → Root Cause → Fix Table

| Symptom | Most likely cause | Fix |
|---|---|---|
| **Mount will not move when tracker engages** | `max_following_error_deg` too small; trajectory re-anchors every cycle | Raise `max_following_error_deg` to ≥ 2.0 (original 2.2 is correct) |
| **Mount will not move — secondary cause** | `feedback_timeout_ms` too short; dispatch gate permanently blocked | Raise to ≥ 3× nominal telemetry interval |
| **Mount will not move — tertiary cause** | Center-hold engaged prematurely; `predicted_error` near zero due to re-anchor | Fix re-anchor issue first — center-hold is a consequence |
| **Oscillation at any speed** | `kp` too high | Reduce `kp_pan/tilt` by 20% increments until stable |
| **Oscillation persists after kp reduction** | Insufficient rate damping | Raise `kd` by 20% increments |
| **Steady-state lag at constant speed** | `ff_rate_scale` too low | Raise `ff_rate_scale` toward 1.0 |
| **Steady-state lag after good FF** | `beta` too low; rate estimate lags target speed | Raise `beta` toward 0.15 |
| **Overshoot / rubber-band at reversal** | FF over-compensating at reversal | Lower `reversal_ff_rate_scale` (e.g. 0.45) |
| **Overshoot on deceleration** | FF sustains rate as target decelerates | Lower `closing_ff_rate_scale` (e.g. 0.55) |
| **Tilt lags pan at same target speed** | `ff_rate_scale_tilt` asymmetrically lower than pan | Match `ff_rate_scale_tilt` to pan |
| **Jerky/stepped motion** | `feedback_timeout_ms` causing intermittent command gating | Raise to ≥ 3× telemetry interval |
| **Jerky motion on engage from rest** | Jerk limit too high; full-rate command issued instantly | Lower `max_*_jerk_deg_s3` |
| **Sluggish/slow engage** | Jerk limit too low; velocity ramps too slowly | Raise `max_*_jerk_deg_s3` |
| **Large lurch on tracker re-engage after occlusion** | Estimator accumulated drift during prediction-only phase | Lower `prediction_hold_time_sec`; or raise `lost_rate_decay_time_sec` |
| **Divergence detector false-trips on fast manoeuvre** | `divergence_cycles` too low; `divergence_error_deg` too small | Raise `divergence_cycles` to 8–10; raise `divergence_error_deg` to 3.0 |
| **Divergence detector never trips on real runaway** | `divergence_error_deg` too large | Lower to 2.5–3.0° |
| **Tracker confidence below threshold intermittently** | `confidence_min` too high | Lower to 0.35–0.40; or investigate tracker |
| **Mount drifts when it should center-hold** | `release_deadband` too small; hold releases on noise | Raise `release_deadband_*_deg` by 20–30% |
| **Center-hold chatters on/off** | `engage` and `release` deadband too close | Widen the hysteresis gap between engage and release values |
| **Glitch drives mount to extreme position** | `max_usable_camera_error_deg = 0` (disabled) | Set to your camera FOV maximum (e.g. 15°) |
| **Commands not sent after reacquire** | `require_feedback_advance` stuck; feedback not advancing | Verify drive telemetry health; raise `feedback_timeout_ms` |

---

## 7. Recommended Config Values by Stage

Only tracking-related sections shown. All other sections remain as original.

```ini
; ================================================================
; STAGE 2 — Real system, static target. Conservative entry point.
; ================================================================

[tracking_input]
max_usable_camera_error_deg = 15.0   ; was 0 — MUST be set before real-system use

[tracking_estimator]
alpha_pan  = 0.30
beta_pan   = 0.08    ; was 0.06 — slight increase, stay conservative
gamma_pan  = 0.012
alpha_tilt = 0.30
beta_tilt  = 0.08
gamma_tilt = 0.012
measurement_jump_reject_deg = 2.5    ; was 3.0 — tighter glitch rejection

[tracking_latency]
upstream_tracker_latency_sec   = 0.03
processing_latency_sec         = 0.007
tracker_filter_latency_sec     = 0.005
command_transport_latency_sec  = 0.008
drive_response_latency_sec     = 0.01
min_lead_scale                 = 0.4
full_lead_error_deg            = 1.5
closing_lead_scale             = 0.6

[tracking_outer_loop]
kp_pan  = 0.15    ; reduced from 0.27 — conservative for heavy mount
kd_pan  = 0.06
ki_pan  = 0.0
kp_tilt = 0.12    ; reduced from 0.20
kd_tilt = 0.06
ki_tilt = 0.0
ff_rate_scale_pan          = 0.70   ; conservative FF entry
ff_rate_scale_tilt         = 0.70   ; matched to pan — fixes original asymmetry
closing_ff_rate_scale      = 0.65
reversal_ff_rate_scale     = 0.50
integral_limit_deg         = 1.5
disable_integral_on_saturation = true

[tracking_trajectory]
max_pan_rate_deg_s    = 8.0     ; well below target ceiling for static target test
max_pan_accel_deg_s2  = 20.0
max_pan_jerk_deg_s3   = 25.0   ; halved from original — gentle engage
max_tilt_rate_deg_s   = 6.0
max_tilt_accel_deg_s2 = 15.0
max_tilt_jerk_deg_s3  = 12.0
max_following_error_deg = 2.2  ; KEEP AT ORIGINAL VALUE — do not reduce
command_period_sec    = 0.02

[tracking_loss]
divergence_error_deg  = 3.0    ; was 4.0 — trips sooner
divergence_growth_deg = 0.25
divergence_cycles     = 8      ; was 4 — more confirmation to avoid false trips
prediction_hold_time_sec   = 0.3
lost_rate_decay_time_sec   = 0.6

[tracker_control]
deadband_pan_deg          = 0.138
deadband_tilt_deg         = 0.254
release_deadband_pan_deg  = 0.178
release_deadband_tilt_deg = 0.393
min_command_delta_deg     = 0.008
min_feedback_delta_deg    = 0.06
feedback_timeout_ms       = 350    ; raised — allow time for drive to report
require_feedback_advance  = true


; ================================================================
; STAGE 3 — Real system, slow target 1–5 °/s
; Changes from Stage 2 highlighted.
; ================================================================

[tracking_estimator]
beta_pan   = 0.12   ; RAISED — faster rate tracking for moving target
beta_tilt  = 0.12

[tracking_outer_loop]
ff_rate_scale_pan  = 0.85   ; RAISED — more FF authority
ff_rate_scale_tilt = 0.85

[tracking_trajectory]
max_pan_rate_deg_s   = 12.0  ; RAISED — covers 5 °/s with headroom
max_tilt_rate_deg_s  = 10.0
max_pan_jerk_deg_s3  = 35.0  ; RAISED slightly — faster engage
max_tilt_jerk_deg_s3 = 20.0


; ================================================================
; STAGE 4 — Real system, operational 5–15 °/s
; Changes from Stage 3 highlighted.
; ================================================================

[tracking_outer_loop]
kp_pan  = 0.20    ; cautiously raised back toward original
kp_tilt = 0.15
kd_pan  = 0.07    ; slight increase for inertia damping at higher speeds
ff_rate_scale_pan  = 0.90
ff_rate_scale_tilt = 0.90

[tracking_trajectory]
max_pan_rate_deg_s    = 18.0  ; 20% above 15 °/s ceiling
max_tilt_rate_deg_s   = 15.0
max_pan_accel_deg_s2  = 25.0
max_tilt_accel_deg_s2 = 18.0
max_pan_jerk_deg_s3   = 50.0
max_tilt_jerk_deg_s3  = 25.0


; ================================================================
; STAGE 5 (optional) — Enable friction compensation if needed
; Only after Stage 4 is fully stable.
; ================================================================

[tracking_friction]
enable_friction_compensation   = true
pan_friction_rate_bias_deg_s   = 0.20   ; start at 60% of original — raise if still sticking
tilt_friction_rate_bias_deg_s  = 0.15
friction_enable_threshold_deg_s = 0.45
friction_hysteresis_deg_s       = 0.30
```

---

## 8. Feed-Forward Path — Correctness Analysis

### 8.1 What the FF path does

The feed-forward injects predicted target rate into the commanded rate directly, bypassing the error-based PID path. The intent is that at constant target speed, the mount tracks without any sustained error.

The implementation in `outer_loop.py`:

```python
effective_rate = predicted.rate_deg_s * ff_scale
rate_error = effective_rate - mount.rate_deg_s
commanded_rate = (
    effective_rate               # FF term: predicted rate (scaled)
    + kp * predicted_error       # P term: angle error
    + kd * rate_error            # D term: rate error (vs FF rate, not target rate)
    + ki * integral              # I term
    + friction_bias
)
```

This is a **correct and well-structured implementation** for visual servoing.

### 8.2 The `kd` rate error subtlety

Note that `rate_error = effective_rate - mount.rate_deg_s`, where `effective_rate` is the FF-scaled predicted rate, not the raw target rate. This means kd damps deviations from the FF-predicted rate, not from zero. This is correct — it provides damping relative to the desired motion, not absolute damping.

The consequence: if `ff_scale = 0`, `effective_rate = 0`, and kd then damps all motion toward zero. At low FF scales, kd becomes an active damper that fights the P-term correction. This is another reason to keep `ff_rate_scale ≥ 0.85`.

### 8.3 The accel FF gap

`commanded_accel` in the outer loop includes `effective_accel`:

```python
commanded_accel = effective_accel + (kp * rate_error)
```

However, `commanded_accel` is not summed into `commanded_rate`. It is passed to the trajectory generator, but the trajectory generator does not use the accel command directly — it derives its own accel from the rate-to-rate derivative. So the accel FF provides no direct benefit to the rate command.

**Effect:** During target acceleration transients (target going from 5 to 12 °/s), the rate command lags until the estimator's beta-update catches up. The kp term partially compensates via predicted_error, but the response is slower than it would be with a direct accel FF injection into commanded_rate.

**Impact on your use case:** For a 0–15 °/s target range with moderate accelerations (typical for ground vehicles), this gap is acceptable — the rate response lag is 2–5 cycles (40–100 ms), which is within the tracking latency budget. For high-acceleration targets (aircraft, fast vehicles), adding `+= effective_accel * dt` to `commanded_rate` would improve transient tracking.

### 8.4 The `feedforward_scale` modulation in `controller.py`

The FF scale passed to the outer loop is not just `ff_rate_scale_pan/tilt` — it is modulated by `_feedforward_scale()`:

```python
if closing_on_target and error < 2 × full_lead_error_deg:
    scale *= closing_ff_rate_scale
if reversal_hint and error < 3 × full_lead_error_deg:
    scale *= reversal_ff_rate_scale
```

So the effective FF scale when closing on target at small error is:
```
effective_ff = ff_rate_scale × closing_ff_rate_scale
             = 0.90 × 0.70 = 0.63
```

And at reversal:
```
effective_ff = ff_rate_scale × reversal_ff_rate_scale
             = 0.90 × 0.55 = 0.50
```

This modulation is correct — it prevents the FF from carrying the mount past a decelerating target. But it means the *nominal* FF scale you set in config is not the minimum effective scale. Account for this when reasoning about how much kp must cover.

---

## 9. Safety Architecture

### 9.1 Layers of protection (outer to inner)

1. **Drive hardware limits** — The drive controller enforces its own position, velocity, and current limits. These are the last line of defence and should never be relied upon during normal operation.

2. **Drive limits in config** (`[drive_pan].min_deg/max_deg`, `velocity`, `accel`) — The WCS clamps all commands to these before transmission.

3. **Trajectory rate/accel/jerk limits** — Shapes how fast the command position can advance. The primary software safeguard against violent motion.

4. **`max_usable_camera_error_deg`** — Rejects tracker measurements that imply implausible target positions. Prevents glitches from commanding large slews.

5. **`measurement_jump_reject_deg`** — Prevents single-cycle LOS jumps from driving the estimator to a bad state.

6. **Divergence detector** — Stops tracking if the mount is moving into the error rather than correcting it.

7. **Safety gate** (`safety_gate.py`) — Checks drive enable state, fault status, and lock state before any command is transmitted.

8. **EStop** — Hard-stops both axes immediately, bypasses all tracking logic.

### 9.2 What to do before first real-system power-on with tracking enabled

- [ ] Set `max_usable_camera_error_deg` to a non-zero value appropriate for your FOV
- [ ] Verify drive position limits are tight enough to prevent physical damage at extremes
- [ ] Have EStop physically accessible and tested before enabling tracker
- [ ] Start with Stage 2 config (low rate, low jerk limits)
- [ ] Have a second operator on EStop during first tracking tests
- [ ] Monitor `following_error_deg` in diagnostics during first tests — if this grows continuously, stop immediately

### 9.3 Parameters that must never be set to zero in production

| Parameter | Risk if zero |
|---|---|
| `max_usable_camera_error_deg` | Tracker glitch can drive mount to any position at full speed |
| `divergence_error_deg` | Divergence detection disabled |
| `max_pan_rate_deg_s` / `max_tilt_rate_deg_s` | No velocity ceiling in trajectory |
| `max_pan_jerk_deg_s3` / `max_tilt_jerk_deg_s3` | Instantaneous velocity step commands to drive |
| `feedback_timeout_ms` | Command dispatch permanently blocked if feedback ever stalls |

---

## 10. Diagnostic Logging Reference

The tracking controller logs `TrackingAxisDiagnostics` each cycle. Fields most useful for tuning:

| Field | What it tells you |
|---|---|
| `camera_error_deg` | Raw tracker error — what the system is trying to correct |
| `los_measured_deg` | Reconstructed inertial LOS = mount_angle + camera_error |
| `los_estimated_deg` | Estimator output (smoothed) — should track measured with slight lag |
| `los_rate_estimated_deg_s` | Estimated LOS rate — compare to actual target rate if known |
| `los_predicted_deg` | Lead-compensated LOS — what the outer loop aims at |
| `predicted_error_deg` | = los_predicted - mount_angle — the P-term input |
| `commanded_rate_deg_s` | Outer loop output before trajectory |
| `command_position_deg` | Trajectory output — what is sent to the drive |
| `command_velocity_deg_s` | Drive velocity limit for this command |
| `following_error_deg` | = command_position - mount_angle — trajectory lead distance |
| `actual_mount_rate_deg_s` | Mount rate from feedback — compare to commanded to assess drive response |
| `saturation_flags` | `SAT` = trajectory rate limit was hit; normal at high speed |
| `target_loss_state` | `TRACKING` / `PREDICT_HOLD` / `LOST` / `DIVERGING` |

**Key diagnostic ratios to watch:**

- `los_rate_estimated / target_rate` → should approach 1.0 at steady state. If < 0.8, raise `beta`.
- `commanded_rate / los_rate_estimated` → should equal ~`ff_rate_scale` at steady state. If much lower, FF is being suppressed by `feedforward_scale()` modulation.
- `following_error / max_following_error` → if consistently > 0.8, the trajectory is saturated and close to re-anchoring. Raise `max_following_error_deg` or reduce commanded rate.
- `predicted_error` → should be small at steady tracking (< 0.5°). Persistent large values indicate FF is undercompensating or the estimator is lagging.

