# Main_display_Spacex

## Tracker Output

The tracker telemetry path supports two publish modes:

- `publish_mode = free_run`
  Sends tracker telemetry immediately when a new tracker measurement is available. This is the default. It is not rate-limited to a fixed publish cadence.
- `publish_mode = cadence`
  Sends tracker telemetry on an independent fixed-rate loop using `publish_cadence_hz`. In this mode only `tracker_pan_offset_deg` and `tracker_tilt_offset_deg` are interpolated between measurements. Mount `pan_deg` and `tilt_deg` remain tied to real mount telemetry.

Relevant `config.ini` settings:

```ini
[tracker_output]
jitter_reduction_mode = none
publish_mode = free_run
publish_cadence_hz = 50.0
publish_period_ms = 33
```

Notes:

- `jitter_reduction_mode = none` is the default. This bypasses tracker-output filtering and publishes raw angular offsets derived from tracker geometry.
- `publish_mode = free_run` is recommended when WCS should consume each new measurement as soon as it arrives.
- `publish_mode = cadence` is useful when WCS should receive a steady-rate tracker offset stream such as `50 Hz`.
- In cadenced mode, interpolation does not modify mount state. It only resamples the tracker offset command stream.
- `publish_period_ms` is retained for compatibility with older shaping logic, but free-run behavior is no longer bound to it.

## WCS Interaction

`wcs_control_console_v6` consumes:

- `tracker_pan_offset_deg`
- `tracker_tilt_offset_deg`

as the tracker error sample stream for control.

It does not rely on this application to synthesize mount motion. Mount feedback remains separate, so the cadenced interpolation layer here is intentionally limited to tracker offsets and does not fabricate `pan_deg` or `tilt_deg`.

## Practical Use

For the lowest latency:

```ini
[tracker_output]
jitter_reduction_mode = none
publish_mode = free_run
```

For an independent fixed-rate output stream:

```ini
[tracker_output]
jitter_reduction_mode = none
publish_mode = cadence
publish_cadence_hz = 50.0
```
