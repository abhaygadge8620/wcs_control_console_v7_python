# WCS Multicast Telemetry Structures

## Purpose

This document describes the multicast telemetry data that `wcs_control_console_v6` consumes and publishes.

It is intended for:

- simulator development
- compatibility testing
- independent client implementations that need to interoperate with this WCS build

This document is based on the current application code, not only on legacy interface notes. Where the runtime accepts multiple payload variants, that is called out explicitly.

## Scope

Included:

- inbound drive/LCU multicast telemetry
- inbound tracker multicast telemetry
- inbound camera multicast telemetry
- inbound IMU multicast telemetry
- outbound WCS status multicast telemetry
- WCS to LCU TCP command contract
- timing fields, their source, and how the application uses them

Not included:

- joystick multicast
- panel I/O multicast

## Runtime Endpoints

From `config.ini` in this repository:

| Interface | Direction | Group | Port | Wire format |
|---|---|---:|---:|---|
| Drive telemetry | Inbound | `239.255.0.1` | `50100` | 24-byte binary header + UTF-8 JSON payload |
| Tracker telemetry | Inbound | `239.255.2.6` | `50106` | raw UTF-8 JSON payload |
| Camera telemetry | Inbound | `239.255.2.4` | `50104` | raw UTF-8 JSON payload |
| IMU telemetry | Inbound | `239.255.0.20` | `50020` | UMC binary header + topic string + UTF-8 JSON payload |
| WCS status | Outbound | `239.255.2.7` | `50107` | 24-byte binary header + UTF-8 JSON payload |
| Command TCP | Outbound from WCS | `169.254.214.171` | `6001` | 4-byte big-endian length + UTF-8 JSON payload |

Configured multicast interface: `169.254.214.172`

## 1. Shared LCU/WCS UDP Framing

Drive telemetry in and WCS status out both use the same UDP framing.

### 1.1 Binary header

Big-endian/network byte order:

| Offset | Size | Type | Field |
|---|---:|---|---|
| 0 | 4 | `uint32` | `magic` |
| 4 | 2 | `uint16` | `version` |
| 6 | 2 | `uint16` | `topic_id` |
| 8 | 4 | `uint32` | `seq` |
| 12 | 8 | `uint64` | `timestamp_ms` |
| 20 | 4 | `uint32` | `payload_len` |

Current constants:

- `magic = 0x4C435531` (`"LCU1"`)
- `version = 1`
- header length = `24` bytes

`payload_len` must exactly match the following JSON byte count.

### 1.2 Header time field

`timestamp_ms` is sender wall-clock time in Unix epoch milliseconds.

Rationale:

- it lets the receiver estimate transport age
- it lets the receiver estimate sender/receiver clock skew
- it is not used as the authoritative per-sample motion timestamp for axis feedback

Application behavior:

- drive multicast receiver records raw delay as `rx_time_ms - header.timestamp_ms`
- it estimates clock skew from a low percentile of early samples
- it may use skew-corrected age for stale-drop decisions

For simulator work:

- populate this with the sender host wall clock in epoch milliseconds
- do not use a monotonic counter here

## 2. Inbound Drive Telemetry

## 2.1 Acceptance model

The drive receiver does **not** hard-filter by `topic_id`. It first validates the shared UDP header, then dispatches on JSON payload shape.

Configured expected topic IDs are:

- `45114`
- `16262`
- `25217`

These IDs are tracked for diagnostics, but current acceptance is payload-driven.

Accepted drive payload families:

- `Heartbeat` event
- `ConnectionLog` event
- `TelemetryPeriodic`
- `TelemetryDioPeriodic`
- `TelemetryDioContinuous`
- `continuous`
- segmented `continuous` with `segment`
- `Reply` with `drive_state` and/or `feedback_state`

## 2.2 TelemetryPeriodic

Envelope:

```json
{
  "v": 1,
  "id": "periodic",
  "type": "Event",
  "name": "TelemetryPeriodic",
  "src": "middleware",
  "meta": {},
  "body": {
    "axis": 1,
    "drive_connected": true,
    "motor_current": 0.4,
    "dc_bus": 48.2,
    "angle_feedback": 1234,
    "angle_feedback_register": "POS_DEG",
    "speed_feedback_deg_s": 1.2,
    "fault_raw": 0,
    "fault_bits": {
      "short_circuit": false,
      "system_ok": true,
      "rated_current": false,
      "over_temp": false,
      "over_volt": false,
      "under_volt": false,
      "motion_error": false,
      "drive_disable": false,
      "eeprom_error": false,
      "commutation_err": false,
      "lock_rotor": false,
      "emergency_err": false,
      "command_error": false,
      "motion_complete": false
    },
    "lock_status": {},
    "local_time_utc_us": 1784745628797052,
    "lcu_drv_timestamp_us": 216366750000
  }
}
```

Consumed fields:

- `body.axis`
- `body.drive_connected`
- `body.motor_current`
- `body.dc_bus`
- `body.angle_feedback`
- `body.angle_feedback_register`
- `body.speed_feedback_deg_s`
- `body.fault_raw`
- `body.fault_bits.*`
- `body.lock_status`
- `body.local_time_utc_us` or root `local_time_utc_us`
- `body.lcu_drv_timestamp_us` or root `lcu_drv_timestamp_us`

Axis mapping:

- `axis = 2` means `PAN`
- `axis = 1` means `TILT`

### Time fields in TelemetryPeriodic

`local_time_utc_us`

- source: sender wall clock, Unix epoch microseconds
- rationale: used as the preferred basis for feedback sample time on the WCS side
- WCS converts it into local sample time in milliseconds
- if sender and receiver are on the same clock domain within `250000 us`, WCS uses it directly
- otherwise WCS estimates sender-to-receiver clock skew and adds that skew before converting to milliseconds

`lcu_drv_timestamp_us`

- source: sender-side monotonic or drive-domain microsecond counter
- rationale: secondary stabilizer only
- WCS stores it and uses it only when a newly computed feedback time would move backwards; in that case it can reconstruct a forward-only sample time from the delta of this counter
- WCS does **not** use this counter as the primary cross-packet ordering key because it is not guaranteed to be comparable across all message sources

`header.timestamp_ms`

- source: sender wall clock in milliseconds
- rationale: transport freshness and skew estimation
- not used as authoritative motion sample time

## 2.3 Continuous axis telemetry

Single-payload form:

```json
{
  "type": "continuous",
  "axis": 2,
  "angle_feedback": -1987,
  "angle_feedback_register": "POS_DEG",
  "speed_feedback_deg_s": -1.0,
  "io_status": 0,
  "lock_status": {},
  "local_time_utc_us": 1784745628797052,
  "lcu_drv_timestamp_us": 216366750000
}
```

Consumed fields:

- `type` must be `continuous`
- `axis`
- `angle_feedback`
- `angle_feedback_register`
- `speed_feedback_deg_s`
- `lock_status`
- `local_time_utc_us`
- `lcu_drv_timestamp_us`

Optional extra fields are tolerated and may be useful for logging or future use. Common observed fields include:

- `feedback_sequence`
- `feedback_sample_sequence`
- `feedback_publish_sequence`
- `feedback_sample_wallclock_us`
- `feedback_publish_wallclock_us`
- `feedback_sample_monotonic_us`
- `feedback_publish_monotonic_us`
- `feedback_valid`
- `feedback_timestamp_valid`
- `source`
- `vector_command_id`
- `control_cycle_id`

### Time fields in continuous telemetry

Same handling as `TelemetryPeriodic`:

- `local_time_utc_us` is the preferred per-sample timestamp source
- `lcu_drv_timestamp_us` is the monotonic stabilizer/fallback delta source
- UDP header `timestamp_ms` is transport-level only

## 2.4 Segmented continuous telemetry (`schema_version=2` style)

Newer LCU builds may split one logical continuous sample across multiple UDP JSON payloads. The WCS accepts this when each segment includes:

- `type = "continuous"`
- `axis`
- `feedback_sequence`
- `segment_index`
- `segment_count`

The receiver buffers segments by:

- axis
- `feedback_sequence`

It applies the merged payload only after all `segment_count` segments arrive.

After merge, WCS maps:

- `feedback_sample_wallclock_us` -> `local_time_utc_us` if `local_time_utc_us` is absent
- `feedback_sample_monotonic_us` -> `lcu_drv_timestamp_us` if `lcu_drv_timestamp_us` is absent

Simulator guidance:

- if you emit segmented continuous telemetry, keep `feedback_sequence` stable across all segments for one logical sample
- keep `segment_index` unique within that sample
- keep `segment_count` consistent across the set

## 2.5 TelemetryDioPeriodic / TelemetryDioContinuous

Accepted forms:

```json
{
  "v": 1,
  "id": "dio_periodic",
  "type": "Event",
  "name": "TelemetryDioPeriodic",
  "src": "middleware",
  "meta": {},
  "body": {
    "dio_connected": true,
    "di_bits": 0,
    "do_bits": 0,
    "limit_status": {
      "valid": true,
      "pan": { "min": false, "max": false },
      "tilt": { "min": false, "max": false }
    },
    "lock_status": {}
  }
}
```

and

```json
{
  "v": 1,
  "id": "dio_continuous",
  "type": "Event",
  "name": "TelemetryDioContinuous",
  "src": "middleware",
  "meta": {},
  "body": {
    "dio_connected": true,
    "di_bits": 0,
    "do_bits": 0
  }
}
```

Consumed fields:

- `body.dio_connected`
- `body.di_bits`
- `body.do_bits`
- optional `body.limit_status`
- optional `body.lock_status`

No sender-side time field inside `body` is required. Freshness is based on packet receipt time and shared UDP header metadata.

## 2.6 Reply payloads that affect telemetry state

Although command/reply traffic is primarily request-response, multicast compatibility testing should know that WCS also accepts axis feedback embedded in reply-shaped JSON if it arrives on the drive multicast path.

Relevant shape:

```json
{
  "type": "Reply",
  "name": "MoveToPositionDeg",
  "local_time_utc_us": 1784745629023302,
  "lcu_drv_timestamp_us": 216366968000,
  "body": {
    "drive_state": {
      "pan": {
        "has_motion_params": true,
        "velocity": 1.1,
        "accel": 7.0,
        "decel": 7.0,
        "target_deg": -20.77020263671875,
        "target_pos": 0.0,
        "last_update_ms": 216366968
      },
      "tilt": {
        "has_motion_params": false,
        "velocity": 0.0,
        "accel": 0.0,
        "decel": 0.0,
        "target_deg": 0.0,
        "target_pos": 0.0,
        "last_update_ms": 0
      }
    },
    "feedback_state": {
      "pan": {
        "angle_feedback": -2010,
        "angle_feedback_register": "POS_DEG",
        "speed_feedback_deg_s": -1.1,
        "local_time_utc_us": 1784745629023302,
        "lcu_drv_timestamp_us": 216366968000
      },
      "tilt": {
        "angle_feedback": 0,
        "angle_feedback_register": "POS_DEG",
        "speed_feedback_deg_s": 0.0,
        "local_time_utc_us": 1784745629023302,
        "lcu_drv_timestamp_us": 216366968000
      }
    },
    "lock_status": {}
  }
}
```

Consumed fields:

- `body.drive_state.pan|tilt.*`
- `body.feedback_state.pan|tilt.angle_feedback`
- `body.feedback_state.pan|tilt.angle_feedback_register`
- `body.feedback_state.pan|tilt.speed_feedback_deg_s`
- per-axis `local_time_utc_us` and `lcu_drv_timestamp_us` if present
- otherwise root `local_time_utc_us` and root `lcu_drv_timestamp_us`

### Reply time fields

These are handled the same way as continuous telemetry:

- remote UTC microseconds is preferred for actual sample time reconstruction
- drive monotonic microseconds is used to stabilize regressions

## 2.7 Angle and velocity interpretation

For drive feedback:

- `angle_feedback` is decoded as degrees divided by `100.0`
- example: `-1987` means `-19.87 deg`

For target fields:

- `target_deg` and `target_pos` are interpreted as absolute encoder degrees
- if absolute value exceeds `360`, WCS treats them as centi-degrees and divides by `100.0`

This matches observed payloads and current decoder behavior.

## 3. Inbound Tracker Telemetry

Tracker multicast is raw JSON over UDP, with no binary transport header.

Accepted payload condition:

- JSON object
- `type == "tracker_telemetry"`

Minimal accepted example:

```json
{
  "type": "tracker_telemetry",
  "timestamp_ms": 1784745628797
}
```

Fields currently consumed when present:

- `seq`
- `camera_id`
- `mode`
- `version`
- `lrf_range`
- `thermal_ret_x`
- `thermal_ret_y`
- `thermal_fov_code`
- `thermal_fov_deg`
- `thermal_nuc_status`
- `day_ret_x`
- `day_ret_y`
- `day_fov_code`
- `day_fov_deg`
- `low_light_ret_x`
- `low_light_ret_y`
- `low_light_fov_code`
- `low_light_fov_deg`
- `tracker_mode`
- `tracker_enable_mode`
- `tracker_ret_x`
- `tracker_ret_y`
- `tracker_bb_w`
- `tracker_bb_h`
- `tracker_pan_err`
- `tracker_tilt_err`
- `pan_deg`
- `tilt_deg`
- `tracker_pan_offset_deg`
- `tracker_tilt_offset_deg`
- `owl_timestamp_us`
- `camera_timestamp_us`
- `camera_latency_us`
- `tracker_time_us`
- `trk_latency_us`
- `tracker_valid`
- `tracker_confidence`
- `tracker_status`
- `tracker_state`
- `tracker_age_ms`
- `tracker_frame_id`
- `tracker_camera_id`
- `pixel_error_x`
- `pixel_error_y`
- `tracker_hfov_deg`
- `tracker_vfov_deg`
- `track_cam_id`
- `track_mode`
- `track_type`
- `detection_mode`
- `sys_temp`
- `lat`
- `ns_dir`
- `lon`
- `ew_dir`
- `alt_m`
- `sat`
- `gps_qos`
- `pwr_day_on`
- `pwr_thermal_on`
- `pwr_plcb_on`
- `pwr_lrf_on`
- `pwr_overall`

### Tracker time handling

`last_rx_time_ms`

- source: receiver wall clock at packet arrival
- rationale: link freshness and received-frame interval/fps calculation

`tracker_timestamp_ms`

- source selection order:
  1. payload `timestamp_ms`
  2. payload `timestamp`
  3. payload `tracker_timestamp_ms`
  4. fallback to `last_rx_time_ms`
- rationale: a generic tracker-side timestamp used to estimate transport age even when different tracker implementations name the field differently

`tracker_transport_age_ms`

- computed as `max(0, last_rx_time_ms - tracker_timestamp_ms)`
- rationale: estimate of tracker transport/processing age in the receiver clock frame

`owl_timestamp_us`

- source: upstream tracker/payload producer
- rationale in WCS: stored and displayed only; not used for ordering

`camera_timestamp_us`

- source: upstream camera/payload producer
- rationale in WCS: stored and displayed only; not used for ordering

`camera_latency_us`

- source: upstream tracker/payload producer
- rationale in WCS: stored and displayed only; not recomputed

`tracker_time_us`

- source: upstream tracker/payload producer
- rationale in WCS: used by tracking-side consumers as an explicit tracker sample timestamp when available
- WCS does not derive it locally

`trk_latency_us`

- source: upstream tracker/payload producer
- rationale in WCS: stored as provided; not recomputed

## 4. Inbound Camera Telemetry

Camera telemetry uses the same raw-JSON-over-UDP transport as tracker telemetry.

Accepted payload condition:

- JSON object
- `type == "camera_telem"`

Minimal compatibility example:

```json
{
  "type": "camera_telem",
  "camera_id": 1,
  "camera_timestamp_us": 1784745628796043,
  "camera_latency_us": 12000
}
```

The same field list as tracker telemetry is accepted by the shared payload parser. Fields not present simply remain unchanged/unknown.

Special handling:

- when `type == "camera_telem"`, WCS clears GPS-related and thermal NUC fields from the cached camera state:
  - `lat`
  - `ns_dir`
  - `lon`
  - `ew_dir`
  - `alt_m`
  - `sat`
  - `gps_qos`
  - `thermal_nuc_status`

### Camera time handling

Same rules as tracker telemetry for:

- `last_rx_time_ms`
- `tracker_timestamp_ms` fallback chain
- `tracker_transport_age_ms`

In addition:

- `camera_timestamp_us` is upstream-provided camera time, stored as-is
- `camera_latency_us` is upstream-provided latency estimate, stored as-is

## 5. Inbound IMU Multicast

IMU telemetry uses a different binary framing called UMC.

## 5.1 UMC binary header

Big-endian/network byte order:

| Offset | Size | Type | Field |
|---|---:|---|---|
| 0 | 4 | `uint32` | `magic` |
| 4 | 1 | `uint8` | `version` |
| 5 | 1 | `uint8` | `flags` |
| 6 | 2 | `uint16` | `header_len` |
| 8 | 2 | `uint16` | `topic_len` |
| 10 | 2 | `uint16` | `payload_len` |
| 12 | 8 | `uint64` | `unix_ms` |
| 20 | 4 | `uint32` | `seq` |
| 24 | ... | bytes | UTF-8 topic string |
| ... | ... | bytes | UTF-8 JSON payload |

Current constants:

- `magic = 0x554D4331` (`"UMC1"`)
- `version = 1`
- fixed pre-topic header size = `26` bytes

`header_len` must equal `26 + topic_len`.

## 5.2 Topic contract

Configured root topic: `IMU`

The receiver accepts only topics under:

```text
IMU/
```

Recognized leaf topics:

- `NAV_PARA1`
- `NAV_PARA2`
- `SENS_PARA`
- `GPS_PARA`
- `PURE_INS`
- `DEV_INFO`

Examples:

- `IMU/NAV_PARA1`
- `IMU/GPS_PARA`

Payload is arbitrary JSON object and is stored per topic family without schema coercion.

### IMU time handling

`unix_ms`

- source: UMC sender wall clock, Unix epoch milliseconds
- rationale: freshness gate before accepting packet content
- receiver computes `age_ms = now_ms - unix_ms`
- packets older than configured IMU staleness are ignored

`seq`

- source: sender sequence
- rationale: per-topic monotonic acceptance only
- receiver drops packets whose `seq` is not greater than the last accepted sequence for that exact IMU topic

`last_rx_time_ms`

- source: receiver wall clock at successful packet acceptance
- rationale: connection-state freshness after topic and age checks

## 6. Outbound WCS Status Multicast

This interface is published by the WCS for listeners and compatibility tests.

Transport:

- same 24-byte `LCU1` UDP header described in section 1

Configured values:

- group `239.255.2.7`
- port `50107`
- `topic_id = 6001`
- payload `header.topic = "WcsStatus"`
- payload `header.version = 1`

Minimal example:

```json
{
  "header": {
    "topic": "WcsStatus",
    "topic_id": 6001,
    "version": 1,
    "seq": 17,
    "timestamp_ms": 1784745629023,
    "source": "wcs_control_console_v4",
    "instance": "WCS-01"
  },
  "system": {
    "condition": "OK",
    "reason": "NONE",
    "simulated": false
  },
  "links": {
    "drive_telemetry": { "state": "OK", "last_rx_age_ms": 14 },
    "tracker_telemetry": { "state": "OK", "last_rx_age_ms": 20 },
    "camera_telemetry": { "state": "OK", "last_rx_age_ms": 33 },
    "imu_telemetry": { "state": "OK", "last_rx_age_ms": 11 },
    "panel_io": { "state": "OK", "last_rx_age_ms": 30 },
    "joystick": { "state": "OK", "last_rx_age_ms": 18 }
  },
  "control": {
    "slew_source": "NONE",
    "tracker_mode": "OFF",
    "tracker_enabled": false,
    "tracker_reason": "",
    "motion_permitted": true,
    "estop_active": false,
    "push_button_interlock_ok": true
  },
  "axes": {
    "pan": {
      "enabled": true,
      "locked": false,
      "lock_state": "UNLOCKED",
      "stale": false,
      "fault_state": "OK",
      "moving": false,
      "actual_deg": -19.87,
      "commanded_deg": -20.77,
      "velocity_deg_s": -1.0,
      "limit_min_active": false,
      "limit_max_active": false,
      "last_rx_age_ms": 14,
      "last_topic_id": 45114,
      "last_seq": 175871
    },
    "tilt": {
      "enabled": true,
      "locked": false,
      "lock_state": "UNLOCKED",
      "stale": false,
      "fault_state": "OK",
      "moving": false,
      "actual_deg": 0.0,
      "commanded_deg": 0.0,
      "velocity_deg_s": 0.0,
      "limit_min_active": false,
      "limit_max_active": false,
      "last_rx_age_ms": 14,
      "last_topic_id": 45114,
      "last_seq": 175870
    }
  }
}
```

## 6.1 Outbound time fields

Shared UDP header `timestamp_ms`

- source: WCS local wall clock at publish time
- computation: `int(time.time() * 1000)`
- rationale: transport-level timestamp for downstream age/skew calculations

Payload `header.timestamp_ms`

- source: same WCS local wall clock value used for UDP header timestamp
- computation: identical publish-time `now_ms`
- rationale: lets JSON-only consumers use the same publish time without decoding the binary UDP header

Payload `header.seq`

- source: WCS local sequence counter
- computation: incremented per publish, wraps as unsigned 32-bit
- rationale: loss/gap detection only, not timing

Payload `links.*.last_rx_age_ms`

- source: computed on WCS side from cached receiver timestamps
- computation: `max(0, now_ms - last_rx_time_ms)` when `last_rx_time_ms` exists, otherwise `null`
- rationale: consumer-facing freshness metric independent of remote clock domains

Payload `axes.<axis>.last_rx_age_ms`

- source: computed on WCS side from the last accepted axis telemetry receive time
- rationale: per-axis freshness for clients and tests

## 7. WCS to LCU TCP Contract

This application has an active TCP transmit client to the LCU.

Configured endpoint:

- destination IP `169.254.214.171`
- destination port `6001`
- optional source bind IP `169.254.214.172`

Important behavioral point:

- the WCS TCP client in this repository is **transmit-only**
- it connects and sends framed JSON commands
- it does **not** parse TCP replies on this socket
- reply-shaped data that affects WCS state is consumed through multicast telemetry, not through a TCP response reader in this application

### 7.1 TCP framing

Each command frame is:

1. `uint32` payload length, big-endian
2. UTF-8 JSON payload bytes

Binary layout:

| Offset | Size | Type | Field |
|---|---:|---|---|
| 0 | 4 | `uint32` | `payload_len` |
| 4 | `payload_len` | bytes | JSON payload |

There is no delimiter and no checksum in this framing.

### 7.2 Socket expectations

- WCS opens a TCP connection to the configured LCU endpoint
- connect timeout is configured as `1500 ms`
- on successful connect WCS enables `TCP_NODELAY`
- WCS uses a bounded send timeout of `0.5 s`
- on send failure WCS closes the socket, reconnects, and requeues or reissues the unsent command

### 7.3 Command envelope

All commands built by the application use this JSON envelope:

```json
{
  "v": 1,
  "id": "hmi-1784745629021-653",
  "type": "Command",
  "name": "MoveToPositionDeg",
  "src": "wcs",
  "body": {},
  "meta": {}
}
```

Current WCS-side expectations:

- `v` must be present
- `id` must be present and unique enough for correlation
- `type` is sent as `"Command"`
- `name` selects the LCU command parser action
- `src` is sent as `"wcs"`
- `body` must be an object
- `meta` is sent and may contain WCS-local data, but the LCU contract should not depend on private underscore-prefixed fields

### 7.4 Axis encoding

Accepted axis strings used by this codebase and documented in the struct contract:

- `PAN`
- `TILT`
- `BOTH`
- `1`
- `2`
- `3`

WCS itself emits the string forms `PAN`, `TILT`, or `BOTH`.

Observed/assumed LCU axis mapping:

- `PAN` or `2` means pan axis
- `TILT` or `1` means tilt axis
- `BOTH` or `3` means both axes

### 7.5 Command names and bodies

Accepted command names known to this repository:

- `EnableDrive`
- `DisableDrive`
- `ResetDrive`
- `EStop`
- `Halt`
- `SetAngleParams`
- `SetMotionParams`
- `Move`
- `MovePosition`
- `MoveToPositionDeg`
- `JogFwd`
- `JogRev`
- `Jog`
- `ReadDI`
- `ReadDIAll`
- `ReadDO`
- `ReadDOAll`
- `WriteDO`
- `WriteDOAll`
- `PanLock`
- `PanUnlock`
- `TiltLock`
- `TiltUnlock`

#### Enable / disable / reset / stop

Examples:

```json
{ "v": 1, "id": "1", "type": "Command", "name": "EnableDrive", "src": "wcs", "body": { "axis": "PAN" }, "meta": {} }
```

```json
{ "v": 1, "id": "2", "type": "Command", "name": "DisableDrive", "src": "wcs", "body": { "axis": "TILT" }, "meta": {} }
```

```json
{ "v": 1, "id": "3", "type": "Command", "name": "ResetDrive", "src": "wcs", "body": { "axis": "BOTH" }, "meta": {} }
```

```json
{ "v": 1, "id": "4", "type": "Command", "name": "EStop", "src": "wcs", "body": { "axis": "BOTH" }, "meta": {} }
```

```json
{ "v": 1, "id": "5", "type": "Command", "name": "Halt", "src": "wcs", "body": { "axis": "PAN" }, "meta": {} }
```

`Halt` may also include WCS-originated motion metadata fields in `body`, such as `motion_source`, but the LCU compatibility contract should not require them.

#### Position and motion parameter commands

`MoveToPositionDeg`

- required body fields: `axis`, `target_deg`
- optional: `velocity`, `accel`, `decel`

Example:

```json
{
  "v": 1,
  "id": "6",
  "type": "Command",
  "name": "MoveToPositionDeg",
  "src": "wcs",
  "body": {
    "axis": "PAN",
    "target_deg": -20.77,
    "velocity": 1.1,
    "accel": 7.0,
    "decel": 7.0
  },
  "meta": {}
}
```

`SetAngleParams`

- required body fields: `axis`, `velocity`, `accel`, `decel`, `target_deg`

`SetMotionParams`

- required body fields: `axis`, `velocity`, `accel`, `decel`, `target_pos`

`Move` and `MovePosition`

- body requires `axis`

#### Velocity commands

`JogFwd`

- required body fields: `axis`, `velocity`, `accel`, `decel`

`JogRev`

- required body fields: `axis`, `velocity`, `accel`, `decel`

WCS normalizes commanded `velocity`, `accel`, and `decel` to positive values before transmission. Direction is expressed by the command name, not by a signed velocity.

#### Per-axis dual motion body

This WCS can also build a per-axis motion body for commands such as `MoveToPositionDeg`, `SetMotionParams`, `SetAngleParams`, `JogFwd`, `JogRev`, and `Halt`.

Shape:

```json
{
  "v": 1,
  "id": "7",
  "type": "Command",
  "name": "MoveToPositionDeg",
  "src": "wcs",
  "body": {
    "axis": "BOTH",
    "pan": { "target_deg": -20.0, "velocity": 1.1, "accel": 7.0, "decel": 7.0 },
    "tilt": { "target_deg": 12.0, "velocity": 0.8, "accel": 4.0, "decel": 4.0 }
  },
  "meta": {}
}
```

Expectations:

- `body.axis` must be `BOTH` or `3`
- `body.pan` and `body.tilt` are optional individually, but at least one must be present
- each per-axis object may contain only:
  - `target_deg`
  - `target_pos`
  - `velocity`
  - `accel`
  - `decel`
- shared motion fields must not be mixed at the same level with `pan`/`tilt`

Use this only if the target LCU build supports it. The repository documents it as accepted by the current WCS command builder, but LCU-side support should be verified during compatibility test setup.

#### Digital I/O

`WriteDO`

- required body fields: `channel`, `value`

`WriteDOAll`

- required body fields: `mask`, `bits`
- WCS constrains both to unsigned 16-bit values

`ReadDI`

- required body field: `channel`

`ReadDIAll`

- no body fields required

`ReadDO`

- required body field: `channel`

`ReadDOAll`

- no body fields required

#### Lock relay commands

These commands are sent without an axis field:

- `PanLock`
- `PanUnlock`
- `TiltLock`
- `TiltUnlock`

Example:

```json
{ "v": 1, "id": "8", "type": "Command", "name": "PanLock", "src": "wcs", "body": {}, "meta": {} }
```

### 7.6 Value expectations

From the current WCS implementation:

- command angles are sent in engineering degrees
- velocity, accel, and decel are sent as positive engineering values
- `MoveToPositionDeg.target_deg` is sent in UI/engineering degrees, not wrapped into `0..360`
- `WriteDO.value` is normalized to `0` or `1`
- `WriteDOAll.mask` and `WriteDOAll.bits` are masked to `uint16`

Repository-specific practical assumption for compatibility testing:

- drive velocity and acceleration commands should be treated as effectively integer-oriented by the LCU/mount stack unless the target firmware behavior is known otherwise

### 7.7 Ordering and delivery expectations

The WCS transmit client applies local prioritization before sending:

- `EStop` highest priority
- `Halt`
- `ResetDrive`
- `DisableDrive`
- motion commands
- lock commands
- other commands

Motion command behavior:

- motion commands are latest-wins on the WCS side
- queued older motion for overlapping axes may be cancelled before send
- this is a local transmitter behavior, not an on-wire protocol field

Compatibility implication:

- an LCU simulator should not assume every UI-originated motion intent will appear on the wire
- it should assume the most recent motion command for an axis is the one that matters

### 7.8 Reply expectations

This WCS build does not require a TCP reply frame to continue operating.

Instead, the effective acknowledgement path is multicast:

- drive state snapshots may appear in `Reply`-shaped multicast JSON
- motion feedback normally arrives via multicast `continuous` and `TelemetryPeriodic`
- lock and DIO state may arrive via multicast DIO and lock-status payloads

For simulator authors, the practical expectation is:

- accept framed TCP commands on port `6001`
- reflect command results and feedback on the multicast channels documented above
- do not rely on this WCS to read a direct TCP reply socket stream

## 8. Practical Compatibility Rules

- Drive telemetry senders should emit valid `LCU1` headers with exact payload lengths.
- For drive feedback timing, provide both `local_time_utc_us` and `lcu_drv_timestamp_us` when possible.
- Treat `local_time_utc_us` as the primary sample-time source.
- Treat `lcu_drv_timestamp_us` as a monotonic stabilizer, not as the sole absolute clock.
- Tracker and camera senders only need raw JSON UDP, but `type` must match exactly:
  - `tracker_telemetry`
  - `camera_telem`
- IMU senders must keep `unix_ms` close to wall time or packets will be dropped as stale.
- If simulating continuous drive telemetry, centi-degree `angle_feedback` values are the safest compatible choice.
- If simulating segmented continuous telemetry, ensure all segments for one logical sample share `axis` and `feedback_sequence`.

## 9. Recommended Minimum Simulator Payloads

For broad compatibility with this WCS build, the smallest useful payload sets are:

Drive continuous:

```json
{
  "type": "continuous",
  "axis": 2,
  "angle_feedback": 0,
  "angle_feedback_register": "POS_DEG",
  "speed_feedback_deg_s": 0.0,
  "local_time_utc_us": 1784745628797052,
  "lcu_drv_timestamp_us": 216366750000
}
```

Drive periodic:

```json
{
  "v": 1,
  "type": "Event",
  "name": "TelemetryPeriodic",
  "body": {
    "axis": 2,
    "drive_connected": true,
    "angle_feedback": 0,
    "angle_feedback_register": "POS_DEG",
    "fault_bits": {
      "short_circuit": false,
      "system_ok": true,
      "rated_current": false,
      "over_temp": false,
      "over_volt": false,
      "under_volt": false,
      "motion_error": false,
      "drive_disable": false,
      "eeprom_error": false,
      "commutation_err": false,
      "lock_rotor": false,
      "emergency_err": false,
      "command_error": false,
      "motion_complete": false
    },
    "local_time_utc_us": 1784745628797052,
    "lcu_drv_timestamp_us": 216366750000
  }
}
```

Tracker:

```json
{
  "type": "tracker_telemetry",
  "timestamp_ms": 1784745628797,
  "tracker_valid": true,
  "tracker_pan_err": 0.0,
  "tracker_tilt_err": 0.0,
  "tracker_time_us": 1784745628797000
}
```

Camera:

```json
{
  "type": "camera_telem",
  "camera_id": 1,
  "camera_timestamp_us": 1784745628796043,
  "camera_latency_us": 12000
}
```

IMU:

Topic:

```text
IMU/PURE_INS
```

Payload:

```json
{
  "roll": 0.0,
  "pitch": 0.0,
  "yaw": 0.0
}
```

with a valid UMC header carrying current `unix_ms` and increasing `seq`.
