# Tracker Measurement Pipeline

`Main_display_Spacex` now publishes tracker measurements for WCS, not drive commands.

Pipeline:

1. Tracker box centre minus reticle centre gives pixel error.
2. Camera HFOV/VFOV convert pixel error into angular error.
3. Jitter reduction runs in one of three selectable modes:
4. `none`: bypass tracker-output shaping and publish raw angular offsets directly from tracker geometry.
5. `clamp_lpf`: pixel deadband, pixel hold-band, angular deadband, jump clamp, low-pass smoothing, final angular clamp.
6. `one_euro`: pixel deadband, pixel hold-band, angle conversion, independent One Euro filters for pan and tilt using real inter-sample `dt`, then final safety clamp.
7. Publish cadence is rate-limited and stale/lost targets are zeroed with metadata.

Sign convention:

- Positive pixel `dx` means the target is right of image centre.
- Positive published `tracker_pan_offset_deg` means the mount should pan right.
- Positive pixel `dy` means the target is below image centre in image coordinates.
- Positive published `tracker_tilt_offset_deg` means the mount should tilt up.

Config:

- `[tracker_output] jitter_reduction_mode = none`, `clamp_lpf`, or `one_euro`
- `[tracker_output] publish_period_ms = 50`
- `[tracker_output] pixel_deadband_px = 4`
- `[tracker_output] pixel_hold_band_px = 8`
- `[tracker_output] angular_deadband_deg = 0.03`
- `[tracker_output] measurement_lowpass_alpha = 0.25` to `0.40`
- `[tracker_output] max_measurement_jump_deg = 0.5` to `1.0`
- `[tracker_output] max_pan_error_deg = 3` to `5`
- `[tracker_output] max_tilt_error_deg = 3` to `5`
- `[tracker_output] one_euro_min_cutoff_hz = 1.0`
- `[tracker_output] one_euro_beta = 0.0` to `0.5`
- `[tracker_output] one_euro_derivative_cutoff_hz = 1.0`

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
