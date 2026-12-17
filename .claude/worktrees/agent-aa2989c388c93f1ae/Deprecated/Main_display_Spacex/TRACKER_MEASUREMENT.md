# Tracker Measurement Pipeline

`Main_display_Spacex` now publishes tracker measurements for WCS, not drive commands.

Pipeline:

1. Tracker box centre minus reticle centre gives pixel error.
2. Pixel deadband suppresses 1-4 px centre jitter.
3. Pixel hold-band prevents chattering when the box hovers near centre.
4. Camera HFOV/VFOV convert pixel error into angular error.
5. Angular deadband suppresses tiny residual corrections.
6. Single-frame jump clamp limits implausible measurement spikes.
7. Light low-pass smoothing stabilizes the published measurement stream.
8. Final pan/tilt outputs are clamped before multicast publish.
9. Publish cadence is rate-limited and stale/lost targets are zeroed with metadata.

Sign convention:

- Positive pixel `dx` means the target is right of image centre.
- Positive published `tracker_pan_offset_deg` means the mount should pan right.
- Positive pixel `dy` means the target is below image centre in image coordinates.
- Positive published `tracker_tilt_offset_deg` means the mount should tilt up.

Config:

- `[tracker_output] publish_period_ms = 50`
- `[tracker_output] pixel_deadband_px = 4`
- `[tracker_output] pixel_hold_band_px = 8`
- `[tracker_output] angular_deadband_deg = 0.03`
- `[tracker_output] measurement_lowpass_alpha = 0.25` to `0.40`
- `[tracker_output] max_measurement_jump_deg = 0.5` to `1.0`
- `[tracker_output] max_pan_error_deg = 3` to `5`
- `[tracker_output] max_tilt_error_deg = 3` to `5`

Interaction with WCS:

- This application publishes `tracker_pan_offset_deg` and `tracker_tilt_offset_deg`.
- WCS remains responsible for deadband shaping, target integration, and mount command generation.
- When tracker metadata is enabled, the payload may also include `tracker_valid`, `tracker_status`, `tracker_age_ms`, `tracker_frame_id`, camera/FOV fields, and raw pixel/angular debug values.

Developer check:

Run `python modules/tracker_measurement.py` to print a small shaping demo for the sequence:

`0, 1, 2, 3, 5, 8, 12, 8, 4, 2, -2, -5, -10, 0`

Expected behaviour:

- `1-3 px` jitter stays at zero.
- Output does not chatter around zero.
- Large single-frame steps are clamped.
- Lost targets publish zero offsets with invalid status instead of stale non-zero corrections.
