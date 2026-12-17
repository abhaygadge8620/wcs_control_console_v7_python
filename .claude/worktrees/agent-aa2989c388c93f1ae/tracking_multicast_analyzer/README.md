# Tracking Multicast Analyzer

Standalone live-capture tool for correlating:

- `Main_display_Spacex` tracker publish stream
- `wcs_control_console_v4` WCS status multicast stream

It plots, per axis:

- tracker offset from main display
- WCS commanded drive angle
- actual drive angle
- slip angle (`commanded - actual`)

It also derives instantaneous kinematics from sampled angle-vs-time data instead of trusting any multicast velocity/acceleration fields.

## Assumptions

- `tracker_pan_offset_deg` / `tracker_tilt_offset_deg` from main display are the tracker measurement/error series to plot.
- `axes.<axis>.commanded_deg` from WCS status is the command series.
- `axes.<axis>.actual_deg` from WCS status is the actual drive position series.
- "Slip angle" is interpreted as `commanded_deg - actual_deg`.

## Usage

```powershell
python .\tracking_multicast_analyzer\analyze_tracking_multicast.py --duration-s 30
```

Optional arguments:

```powershell
python .\tracking_multicast_analyzer\analyze_tracking_multicast.py `
  --duration-s 45 `
  --iface 169.254.214.172 `
  --outdir .\tracking_multicast_analyzer\out
```

Outputs:

- self-contained HTML plot
- CSV with aligned time-series
- JSON summary with min/max derived kinematics

## Real-Time Mode

Run a live monitor that serves an updating browser view:

```powershell
python .\tracking_multicast_analyzer\analyze_tracking_multicast.py --live
```

Optional:

```powershell
python .\tracking_multicast_analyzer\analyze_tracking_multicast.py `
  --live `
  --window-s 60 `
  --http-port 8787 `
  --iface 169.254.214.172
```

Then open:

```text
http://127.0.0.1:8787/
```

## Notes

- Velocity is reported in `deg/s`.
- Acceleration and deceleration are reported in `deg/s^2`.
- Deceleration summary is derived from negative acceleration segments and reported as a positive magnitude.
- Plot output is HTML so the tool does not depend on a working local `matplotlib` install.
