# WCS Control Console V4

PyQt6-based human-machine interface for a two-axis pan/tilt weapon or sensor control station. The application receives drive, tracker, joystick, panel, and IMU telemetry, shows the current system state, and issues motion commands through the configured control path.

## What The System Does

The console sits between the operator and the lower-level control stack. Its main responsibilities are:

- receive drive telemetry over multicast
- receive tracker telemetry and convert it into safe mount slew requests
- receive IMU telemetry for present monitoring and future stabilization
- receive external panel I/O and joystick input
- enforce UI-side and command-path safety checks before motion commands are sent
- present touch-friendly operational pages for `CAM`, `IMU`, `ESI`, `DRV`, and `CTL`

## Runtime Architecture

The main execution flow is:

1. `main.py` creates the Qt application.
2. `wcs_hmi.app.run_app()` loads `config.ini`, logging, and telemetry structure metadata.
3. The application constructs transports, controllers, and the shared `DriveStateModel`.
4. `wcs_hmi.ui.main_window.MainWindow` binds the live model to the operator interface.
5. A heartbeat timer refreshes the model, UI, joystick state, and tracker-based slewing.

Important subsystems:

- `wcs_hmi/config.py`: persistent configuration model and INI serialization
- `wcs_hmi/model/drive_state.py`: live in-memory state of drives, tracker, IMU, and link health
- `wcs_hmi/transport/*`: multicast and TCP transport adapters
- `wcs_hmi/controller/*`: command construction, safety checks, joystick handling, tracker logic
- `wcs_hmi/ui/*`: dialogs, panels, and main operator window
- `wcs_hmi/sim/sim_telemetry.py`: offline simulated telemetry source

## Camera Nomenclature

The standardized camera naming used by the WCS is:

- `Thermal` = `1`
- `Low Light` = `2`
- `Day` = `3`

Legacy upstream schemas may still expose older `day` / `day2` field names on multicast, but the WCS terminology and UI should be read as `Thermal`, `Low Light`, and `Day`.

## Command Queueing Policy

The WCS does not maintain a motion-command backlog ahead of the LCS.

- higher-priority command handling is ordered as `ESTOP`, `HALT`, then `RESET`
- motion commands are not queued on the WCS side as a backlog
- when a new motion command arrives, any older queued motion commands for the same axis are discarded and only the newest motion command for that axis is kept
- queued motion commands for different axes can coexist long enough to be transmitted back-to-back
- higher-priority queued safety commands remain ahead of motion commands and are not discarded by later motion updates

## EStop Axis Scope

The top-right ESTOP remains a combined stop and sends `EStop` for `BOTH` axes.

Per-drive ESTOP buttons are axis-selective:

- `PAN` or `2` targets PAN only
- `TILT` or `1` targets TILT only
- `BOTH` or `3` targets both axes

Example payloads:

```json
{
  "v": 1,
  "id": "123",
  "type": "Request",
  "name": "EStop",
  "body": { "axis": "PAN" }
}
```

```json
{
  "v": 1,
  "id": "124",
  "type": "Request",
  "name": "EStop",
  "body": { "axis": "TILT" }
}
```

```json
{
  "v": 1,
  "id": "125",
  "type": "Request",
  "name": "EStop",
  "body": { "axis": "BOTH" }
}
```

## Lock Solenoids

The WCS does not externally control drive brakes. Drive braking is handled inside the drive controller.

External lock control in WCS refers only to the electromechanical PAN/TILT lock solenoids:

- `PanLock` / `PanUnlock`
- `TiltLock` / `TiltUnlock`

WCS safety behavior continues to use the lock state for motion interlocks, but brake-specific buttons and brake-specific safety gating are not exposed by the UI.

## Internal Integration Note: LCU Telemetry Optimization

The downstream LCU telemetry optimization does not require any WCS command, ACK, framing, or topic changes.

What changed in the LCU:

- duplicate large-block Modbus reads for continuous and periodic telemetry were removed
- continuous telemetry now polls only:
  - configured angle feedback register
  - IO status
  - fault/system status
- periodic fault telemetry now usually publishes cached fault/status from the latest continuous snapshot instead of issuing an additional Modbus read

What did not change for WCS:

- command names and payloads
- TCP framing
- ACK format
- telemetry event names and transport topics

Expected effect:

- lower Modbus load inside the LCU
- reduced telemetry-induced command latency
- improved headroom for `MoveToPositionDeg` command handling

WCS should continue using continuous position feedback as the primary signal for tracking and command gating.

## Tracker Slewing

The tracker module does not control the camera. It only converts tracker image error into safe mount slewing requests.

Current tracker behavior:

- joystick button `6` toggles tracker-based mount slewing on or off
- if tracker slew is disabled, the mount holds the last known position
- if track is lost, the mount holds the last known position
- tracker validity metadata is consumed when present:
  - `tracker_valid=false` blocks tracker motion
  - `tracker_status` values such as `LOST`, `INVALID`, `STALE`, and `CAMERA_SWITCH` block tracker motion
  - `tracker_age_ms` above the configured limit blocks tracker motion
  - older upstream telemetry without those fields still falls back to stale and bounding-box checks
- tracker measurements are not converted directly into `actual + raw_offset` absolute targets
- tracker commands use the live relative offsets reported by tracker telemetry
- WCS converts those offsets to absolute targets with `target = actual + offset`
- PAN targets are wrapped and both axes are clamped to configured drive limits before transmission
- tracker commands use the configured drive motion limits directly
- manual joystick and other explicit operator motion pause tracker slewing until tracking resumes

Tracker slewing now uses the live relative tracker offsets directly. WCS converts those offsets to absolute mount targets with `target = actual + offset`, applies axis wrapping/clamping, and sends the command using the configured drive motion limits.

## Proposed WCS Outbound Multicast Status

The repository now documents a proposed outbound multicast contract for WCS status in `multicast_telemetry_structs.json`. This is a client-facing schema definition for a dedicated `WcsStatus` topic. It is documented before code implementation so listeners can align on field names, enums, and state handling.

Recommended wire identity:

- `topic`: `WcsStatus`
- `topic_id`: `6001`
- `version`: `1`
- publish rate: `5 Hz` plus immediate publish on state transitions

### One-Page Field Dictionary

Top-level objects:

- `header`: identity and sequencing metadata for the status packet
- `system`: top-level health summary for dashboards and alarms
- `links`: freshness/availability state for inbound telemetry and external interfaces
- `control`: active slewing mode, tracker state, and motion interlock summary
- `axes`: per-axis motion, freshness, and fault snapshot for `pan` and `tilt`

Header fields:

- `header.topic`: constant string `WcsStatus`
- `header.topic_id`: fixed numeric topic identifier for routers or gateways
- `header.version`: schema version; increment only for breaking changes
- `header.seq`: monotonic sender sequence; use for gap detection, not time
- `header.timestamp_ms`: sender epoch time in milliseconds
- `header.source`: software sender identity such as `wcs_control_console_v4`
- `header.instance`: deployment/station identifier such as `WCS-01`

System fields:

- `system.condition`: `OK | DEGRADED | FAULT | LOST`
- `system.reason`: primary machine-readable reason for the current condition
- `system.simulated`: true when WCS is running in simulated telemetry mode

Link fields:

- `links.*.state`: `OK | STALE | LOST | DISABLED | UNKNOWN`
- `links.*.last_rx_age_ms`: milliseconds since the last valid update, or `null` if unknown

The documented link objects are:

- `links.drive_telemetry`
- `links.tracker_telemetry`
- `links.camera_telemetry`
- `links.imu_telemetry`
- `links.panel_io`
- `links.joystick`

Control fields:

- `control.slew_source`: `NONE | MANUAL | TRACKER | HOME | PARK | HOLD`
- `control.tracker_mode`: `OFF | WAITING | TRACKING | HOLDING | LOST_TRACK | INVALID | DISABLED`
- `control.tracker_enabled`: tracker slew enable flag
- `control.tracker_reason`: human-readable tracker diagnostic string; do not branch on this in client logic
- `control.motion_permitted`: effective WCS motion permission after safety checks
- `control.estop_active`: true if any active emergency stop state is in effect
- `control.push_button_interlock_ok`: true if required motion interlock input is satisfied

Axis fields:

- `axes.pan` and `axes.tilt` both use the same object shape
- `enabled`: drive enable state as understood by WCS
- `locked`: lock state as understood by WCS
- `stale`: axis telemetry freshness flag
- `fault_state`: `OK | FAULT | CRIT | STALE | UNKNOWN`
- `moving`: WCS-derived motion indicator; clients should not infer this from velocity alone
- `actual_deg`: current measured UI angle, or `null`
- `commanded_deg`: most recent WCS target UI angle, or `null`
- `velocity_deg_s`: current measured UI velocity, or `null`
- `limit_min_active`: minimum travel limit indication, or `null`
- `limit_max_active`: maximum travel limit indication, or `null`
- `last_rx_age_ms`: milliseconds since last valid axis update, or `null`
- `last_topic_id`: most recent accepted transport topic ID, or `null`
- `last_seq`: most recent accepted transport sequence, or `null`

Client rules:

- Use `system.condition` as the primary summary for alarms and operator overlays.
- Use `control.tracker_mode` for tracker logic, not `tracker_reason`.
- Do not infer tracker activity from axis movement alone.
- Do not infer overall health from multicast reception alone; evaluate `system` and `links` separately.
- Keep the payload shape stable. Prefer `null` for unknown measurements instead of omitting fields.

Condition guidance:

- `LOST`: main drive telemetry link is lost
- `FAULT`: critical axis fault or active ESTOP
- `DEGRADED`: stale subsystem link, non-critical fault, or tracker unavailable while enabled
- `OK`: none of the above

For the formal machine-readable schema, see `WcsOutboundStatusTopic.formal_json_schema` in `multicast_telemetry_structs.json`.

## Configuration

All runtime settings live in `config.ini`.

Key sections:

- `[app]`: simulation mode and log path
- `[ui]`: UI font size and theme
- `[transport]`: main drive telemetry multicast settings
- `[topics]`: accepted telemetry topic identifiers
- `[telemetry]`: JSON path mapping for drive state extraction
- `[drive_pan]`, `[drive_tilt]`: axis limits and default motion limits
- `[joystick]`, `[joystick_*]`: joystick backend, mapping, and shaping
- `[panel_io]`: panel I/O multicast settings
- `[tracker_telemetry]`: tracker multicast settings
- `[imu_telemetry]`: IMU multicast settings
- `[wcs_status_multicast]`: outbound WCS status multicast settings

Notes:

- `simulated_telemetry=true` starts the UI without live hardware.
- `[app] console_logging=false` disables terminal/console log output while keeping file logs in `logs/wcs_hmi.log`.
- tracker telemetry and IMU telemetry each have independent staleness timers.

## Quick Start

1. Create and activate a Python virtual environment.
2. Install dependencies:

```bash
pip install -r requirements.txt
```

3. Run the application:

```bash
python main.py
```

If you want to connect to real telemetry, set `[app] simulated_telemetry=false` and configure the relevant multicast sections in `config.ini`.

## Generating Doxygen Documentation

The repository includes a project-level `Doxyfile` and `mainpage.dox`.

Generate documentation from the repository root with:

```bash
doxygen Doxyfile
```

Generated HTML output is written to:

```text
docs/html
```

If Graphviz is installed and available on the system path, Doxygen can also emit call and dependency graphs.

## Current Documentation Scope

This repository now includes Doxygen infrastructure and documentation headers for the main runtime path and recently added tracker/settings modules. A full file-by-file inline documentation sweep across the entire repo should be treated as a follow-on pass if exhaustive internal commentary is still required.
