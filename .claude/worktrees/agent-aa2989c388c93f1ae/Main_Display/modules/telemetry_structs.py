from dataclasses import dataclass
from typing import Literal

@dataclass
class TelemetryData:
    telemetry_version: int

    lrf_range_m: int

    thermal_reticle_x: int
    thermal_reticle_y: int
    thermal_fov_index: int
    thermal_fov_deg: float
    thermal_nuc_cap: bool

    low_light_reticle_x: int
    low_light_reticle_y: int
    low_light_fov_index: int
    low_light_fov_deg: float

    day_reticle_x: int
    day_reticle_y: int
    day_fov_index: int
    day_fov_deg: float

    tracker_enabled: bool
    tracker_x: int
    tracker_y: int
    tracker_width: int
    tracker_height: int
    tracker_pan_error: int
    tracker_tilt_error: int
    pan_deg: float
    tilt_deg: float
    tracker_pan_offset_deg: float
    tracker_tilt_offset_deg: float

    system_temp_c: float

    gps_latitude: float
    gps_lat_dir: Literal["N", "S"]
    gps_longitude: float
    gps_long_dir: Literal["E", "W"]
    gps_altitude_m: float
    gps_satellites: int
    gps_quality: int

    power_low_light_cam: Literal["ON", "OFF"]
    power_day_cam: Literal["ON", "OFF"]
    power_thermal_cam: Literal["ON", "OFF"]
    power_plcb: Literal["ON", "OFF"]
    power_lrf: Literal["ON", "OFF"]
    total_power_w: int

    def as_dict(self):
        """ Convert to JSON-serializable dictionary. """
        return self.__dict__
