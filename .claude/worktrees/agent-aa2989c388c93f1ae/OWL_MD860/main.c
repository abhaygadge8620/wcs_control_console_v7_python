#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "platform_compat.h"
#include "api2_mcast_win.h"
#include "app_log.h"
#include "button_led_rx.h"
#include "camera_iface.h"
#include "command_event_log.h"
#include "camera_params.h"
#include "external_track_rx.h"
#include "ini_parser.h"
#include "joystick_rx.h"

static volatile sig_atomic_t g_owl_main_running = 1;

#define OWL_MAIN_CAMERA_CONNECT_RETRY_WINDOW_MS  (10u * 60u * 1000u)
#define OWL_MAIN_CAMERA_CONNECT_RETRY_DELAY_MS   5000u
#define OWL_MAIN_CAMERA_HEALTH_PERIOD_MS         2000u
#define OWL_MAIN_CAMERA_RECONNECT_PERIOD_MS      5000u

static int owl_main_wait_for_camera_ready(owl_cam_t *cam, const char *camera_ip, uint16_t camera_port)
{
    const uint64_t start_ms = platform_monotonic_ms();
    unsigned int attempt = 0u;

    if ((cam == NULL) || (camera_ip == NULL)) {
        return OWL_ERR_ARG;
    }

    while (g_owl_main_running != 0) {
        bool alive = false;
        uint64_t now_ms;
        uint64_t elapsed_ms;
        uint64_t remaining_ms;
        int rc;

        attempt++;
        rc = owl_cam_open(cam, camera_ip, camera_port);
        if (rc == OWL_OK) {
            rc = owl_cam_liveliness(cam, &alive);
            if ((rc == OWL_OK) && (alive != false)) {
                now_ms = platform_monotonic_ms();
                elapsed_ms = (now_ms >= start_ms) ? (now_ms - start_ms) : 0u;
                APP_LOG_INFO("[owl_main] camera ready after %llu ms (%u attempt%s)",
                             (unsigned long long)elapsed_ms,
                             attempt,
                             (attempt == 1u) ? "" : "s");
                return OWL_OK;
            }

            APP_LOG_WARN("[owl_main] camera liveliness failed rc=%d alive=%d attempt=%u",
                         rc, alive ? 1 : 0, attempt);
            owl_cam_close(cam);
        } else {
            APP_LOG_WARN("[owl_main] owl_cam_open failed ip=%s port=%u rc=%d attempt=%u",
                         camera_ip, (unsigned)camera_port, rc, attempt);
        }

        now_ms = platform_monotonic_ms();
        elapsed_ms = (now_ms >= start_ms) ? (now_ms - start_ms) : 0u;
        if (elapsed_ms >= OWL_MAIN_CAMERA_CONNECT_RETRY_WINDOW_MS) {
            APP_LOG_ERROR("[owl_main] camera connect retry window expired after %llu ms",
                          (unsigned long long)elapsed_ms);
            return OWL_ERR_IO;
        }

        remaining_ms = OWL_MAIN_CAMERA_CONNECT_RETRY_WINDOW_MS - elapsed_ms;
        {
            const unsigned int sleep_ms =
                (remaining_ms < (uint64_t)OWL_MAIN_CAMERA_CONNECT_RETRY_DELAY_MS)
                    ? (unsigned int)remaining_ms
                    : (unsigned int)OWL_MAIN_CAMERA_CONNECT_RETRY_DELAY_MS;

            APP_LOG_INFO("[owl_main] retrying camera connect in %u ms (remaining %llu ms)",
                         sleep_ms,
                         (unsigned long long)remaining_ms);
            platform_sleep_ms(sleep_ms);
        }
    }

    return OWL_ERR_IO;
}

static int owl_main_check_or_reconnect_camera(owl_cam_t *cam,
                                              pthread_mutex_t *cam_lock,
                                              const char *camera_ip,
                                              uint16_t camera_port,
                                              bool telemetry_enable,
                                              uint64_t now_ms,
                                              uint64_t *last_attempt_ms,
                                              int *connected_state)
{
    bool alive = false;
    int rc;
    const int was_connected = ((connected_state != NULL) && (*connected_state != 0)) ? 1 : 0;

    if ((cam == NULL) || (cam_lock == NULL) || (camera_ip == NULL) || (last_attempt_ms == NULL)) {
        return OWL_ERR_ARG;
    }

    if ((now_ms - *last_attempt_ms) < ((was_connected != 0) ? OWL_MAIN_CAMERA_HEALTH_PERIOD_MS
                                                            : OWL_MAIN_CAMERA_RECONNECT_PERIOD_MS)) {
        return (was_connected != 0) ? OWL_OK : OWL_ERR_IO;
    }
    *last_attempt_ms = now_ms;

    if (pthread_mutex_lock(cam_lock) != 0) {
        return OWL_ERR_IO;
    }

    if (cam->tcp_fd >= 0) {
        rc = owl_cam_liveliness(cam, &alive);
        if ((rc == OWL_OK) && (alive != false)) {
            if ((connected_state != NULL) && (*connected_state == 0)) {
                APP_LOG_INFO("[owl_main] camera TCP link restored");
            }
            if (connected_state != NULL) {
                *connected_state = 1;
            }
            (void)pthread_mutex_unlock(cam_lock);
            return OWL_OK;
        }

        APP_LOG_WARN("[owl_main] camera TCP health check failed rc=%d alive=%d; reconnecting",
                     rc, alive ? 1 : 0);
        owl_cam_close(cam);
    }

    rc = owl_cam_open(cam, camera_ip, camera_port);
    if (rc == OWL_OK) {
        rc = owl_cam_liveliness(cam, &alive);
        if ((rc == OWL_OK) && (alive != false)) {
            const int telem_rc = owl_cam_set_telemetry(cam, telemetry_enable);
            if (telem_rc != OWL_OK) {
                APP_LOG_WARN("[owl_main] owl_cam_set_telemetry after reconnect failed rc=%d", telem_rc);
            }
            if (connected_state != NULL) {
                *connected_state = 1;
            }
            APP_LOG_INFO("[owl_main] camera TCP reconnect ok ip=%s port=%u",
                         camera_ip, (unsigned)camera_port);
            (void)pthread_mutex_unlock(cam_lock);
            return OWL_OK;
        }
        APP_LOG_WARN("[owl_main] camera TCP reconnect liveliness failed rc=%d alive=%d",
                     rc, alive ? 1 : 0);
        owl_cam_close(cam);
    } else {
        APP_LOG_WARN("[owl_main] camera TCP reconnect failed ip=%s port=%u rc=%d",
                     camera_ip, (unsigned)camera_port, rc);
    }

    if (connected_state != NULL) {
        *connected_state = 0;
    }
    (void)pthread_mutex_unlock(cam_lock);
    return OWL_ERR_IO;
}

static const char *owl_main_resolve_config_path(char *path_buf, size_t path_buf_len)
{
    static const char local_name[] = "config.ini";
    static const char repo_relative_name[] = "OWL_MD860/config.ini";
    FILE *file = NULL;

    if ((path_buf == NULL) || (path_buf_len == 0U)) {
        return local_name;
    }

    file = fopen(local_name, "r");
    if (file != NULL) {
        fclose(file);
        (void)snprintf(path_buf, path_buf_len, "%s", local_name);
        return path_buf;
    }

    file = fopen(repo_relative_name, "r");
    if (file != NULL) {
        fclose(file);
        (void)snprintf(path_buf, path_buf_len, "%s", repo_relative_name);
        return path_buf;
    }

    (void)snprintf(path_buf, path_buf_len, "%s", local_name);
    return path_buf;
}

static int owl_main_parse_u16_string(const char *s, uint16_t *out)
{
    char *endp = NULL;
    unsigned long v;

    if ((s == NULL) || (out == NULL)) {
        return -1;
    }

    v = strtoul(s, &endp, 10);
    if ((endp == s) || (*endp != '\0') || (v > 65535UL)) {
        return -1;
    }

    *out = (uint16_t)v;
    return 0;
}

static int owl_main_parse_bool_string(const char *s, bool *out)
{
    if ((s == NULL) || (out == NULL)) {
        return -1;
    }

    if ((strcmp(s, "1") == 0) ||
        (platform_strcasecmp(s, "true") == 0) ||
        (platform_strcasecmp(s, "yes") == 0) ||
        (platform_strcasecmp(s, "on") == 0)) {
        *out = true;
        return 0;
    }
    if ((strcmp(s, "0") == 0) ||
        (platform_strcasecmp(s, "false") == 0) ||
        (platform_strcasecmp(s, "no") == 0) ||
        (platform_strcasecmp(s, "off") == 0)) {
        *out = false;
        return 0;
    }

    return -1;
}

static uint8_t owl_main_load_button_led_id(const char *path, const char *name, uint8_t default_id)
{
    char value[64];
    uint16_t parsed = 0u;

    if ((path == NULL) || (name == NULL)) {
        return default_id;
    }

    if (ini_get_value(path, "BUTTON_LED_IDS", name, value, sizeof(value)) != 0) {
        return default_id;
    }
    if (owl_main_parse_u16_string(value, &parsed) != 0) {
        return default_id;
    }

    return (uint8_t)parsed;
}

static void owl_main_publish_button_led(uint32_t *seq_counter,
                                        uint8_t led_id,
                                        const char *name,
                                        uint8_t value)
{
    if ((seq_counter == NULL) || (name == NULL)) {
        return;
    }

    (void)api2_send_button_led_state_json((*seq_counter)++,
                                          led_id,
                                          name,
                                          value,
                                          "tx",
                                          "camera_telem");
}

static int owl_main_parse_camera_datetime_us(const char *date_time,
                                             uint64_t *camera_timestamp_us_out)
{
    int year;
    int month;
    int day;
    int hour;
    int minute;
    int second;
    int millis;
    struct tm tm_value;
    time_t seconds_since_epoch;

    if ((date_time == NULL) || (camera_timestamp_us_out == NULL) || (date_time[0] == '\0')) {
        return -1;
    }

    if (sscanf(date_time,
               "%d-%d-%d %d:%d:%d.%d",
               &year,
               &month,
               &day,
               &hour,
               &minute,
               &second,
               &millis) != 7) {
        return -1;
    }

    (void)memset(&tm_value, 0, sizeof(tm_value));
    tm_value.tm_year = year - 1900;
    tm_value.tm_mon = month - 1;
    tm_value.tm_mday = day;
    tm_value.tm_hour = hour;
    tm_value.tm_min = minute;
    tm_value.tm_sec = second;
    tm_value.tm_isdst = -1;

    seconds_since_epoch = mktime(&tm_value);
    if (seconds_since_epoch < (time_t)0) {
        return -1;
    }

    *camera_timestamp_us_out = ((uint64_t)seconds_since_epoch * 1000000ULL) +
                               ((uint64_t)millis * 1000ULL);
    return 0;
}

static int owl_main_publish_camera_telem_full(uint32_t *seq_counter,
                                              uint8_t camera_id,
                                              uint64_t owl_timestamp_us,
                                              const owl_telem_frame_t *fr)
{
    api2_cam1_status_t st;
    uint64_t camera_timestamp_us = 0u;

    if ((seq_counter == NULL) || (fr == NULL)) {
        return -1;
    }

    (void)memset(&st, 0, sizeof(st));

    st.owl_timestamp_us = owl_timestamp_us;
    if (owl_main_parse_camera_datetime_us(fr->date_time, &camera_timestamp_us) == 0) {
        st.camera_timestamp_us = camera_timestamp_us;
        st.camera_latency_us = (owl_timestamp_us >= camera_timestamp_us)
                                   ? (int64_t)(owl_timestamp_us - camera_timestamp_us)
                                   : -(int64_t)(camera_timestamp_us - owl_timestamp_us);
    }
    /* No direct "mode" field exists in owl_telem_frame_t, so leave it at 0. */
    st.mode = 0u;
    st.tracker_mode = fr->tracker_mode;
    st.thermal_nuc_status = fr->thermal_nuc_status;
    st.lrf_range = fr->lrf_range;
    st.low_light_ret_x = fr->low_light_ret_x;
    st.low_light_ret_y = fr->low_light_ret_y;
    st.thermal_ret_x = fr->thermal_ret_x;
    st.thermal_ret_y = fr->thermal_ret_y;
    st.tracker_ret_x = fr->tracker_ret_x;
    st.tracker_ret_y = fr->tracker_ret_y;
    st.tracker_bb_w = fr->tracker_bb_w;
    st.tracker_bb_h = fr->tracker_bb_h;
    st.sys_temp = fr->sys_temp;
    st.alt_m = fr->alt;
    st.sat = fr->sat;
    st.gps_qos = fr->gpsQOS;
    st.pwr_day_on = fr->pwr_day_on;
    st.pwr_thermal_on = fr->pwr_thermal_on;
    st.pwr_plcb_on = fr->pwr_plcb_on;
    st.pwr_lrf_on = fr->pwr_lrf_on;
    st.pwr_overall = fr->pwr_overall;

    return api2_send_cam1((*seq_counter)++, camera_id, owl_timestamp_us, &st);
}

static int owl_main_publish_tracker_telem(uint32_t *seq_counter,
                                          uint8_t camera_id,
                                          uint64_t owl_timestamp_us,
                                          const owl_telem_frame_t *fr)
{
    api2_tracker_telem_t st;
    uint64_t camera_timestamp_us = 0u;

    if ((seq_counter == NULL) || (fr == NULL)) {
        return -1;
    }

    (void)memset(&st, 0, sizeof(st));

    st.owl_timestamp_us = owl_timestamp_us;
    if (owl_main_parse_camera_datetime_us(fr->date_time, &camera_timestamp_us) == 0) {
        st.camera_timestamp_us = camera_timestamp_us;
        st.camera_latency_us = (owl_timestamp_us >= camera_timestamp_us)
                                   ? (int64_t)(owl_timestamp_us - camera_timestamp_us)
                                   : -(int64_t)(camera_timestamp_us - owl_timestamp_us);
    }
    st.version = fr->version;
    (void)memcpy(st.pt_reserved, fr->pt_reserved, sizeof(st.pt_reserved));
    st.lrf_range = fr->lrf_range;
    (void)memcpy(st.lrf_reserved, fr->lrf_reserved, sizeof(st.lrf_reserved));
    st.thermal_ret_x = fr->thermal_ret_x;
    st.thermal_ret_y = fr->thermal_ret_y;
    st.thermal_fov_code = fr->thermal_fov_code;
    st.thermal_fov_deg = fr->thermal_fov_deg;
    st.thermal_nuc_status = fr->thermal_nuc_status;
    (void)memcpy(st.thermal_reserved, fr->thermal_reserved, sizeof(st.thermal_reserved));
    st.low_light_ret_x = fr->low_light_ret_x;
    st.low_light_ret_y = fr->low_light_ret_y;
    st.low_light_fov_code = fr->low_light_fov_code;
    st.low_light_fov_deg = fr->low_light_fov_deg;
    (void)memcpy(st.low_light_reserved, fr->low_light_reserved, sizeof(st.low_light_reserved));
    st.day_ret_x = fr->day_ret_x;
    st.day_ret_y = fr->day_ret_y;
    st.day_fov_code = fr->day_fov_code;
    st.day_fov_deg = fr->day_fov_deg;
    (void)memcpy(st.day_reserved, fr->day_reserved, sizeof(st.day_reserved));
    st.tracker_enable_mode = fr->tracker_mode;
    st.tracker_ret_x = fr->tracker_ret_x;
    st.tracker_ret_y = fr->tracker_ret_y;
    st.tracker_bb_w = fr->tracker_bb_w;
    st.tracker_bb_h = fr->tracker_bb_h;
    st.tracker_pan_err = fr->tracker_pan_err;
    st.tracker_tilt_err = fr->tracker_tilt_err;
    st.track_cam_id = fr->tracker_cam_id;
    st.track_mode = fr->tracker_track_mode;
    st.track_type = fr->tracker_track_type;
    st.detection_mode = fr->tracker_detection_mode;
    (void)memcpy(st.tracker_reserved, fr->tracker_reserved, sizeof(st.tracker_reserved));
    (void)memcpy(st.factory_reserved, fr->factory_reserved, sizeof(st.factory_reserved));
    st.sys_temp = fr->sys_temp;
    st.lat = fr->lat;
    st.ns_dir = fr->NSdir;
    st.lon = fr->lon;
    st.ew_dir = fr->EWdir;
    st.alt_m = fr->alt;
    st.sat = fr->sat;
    st.gps_qos = fr->gpsQOS;
    (void)memcpy(st.gps_reserved, fr->gps_reserved, sizeof(st.gps_reserved));
    st.pwr_day_on = fr->pwr_day_on;
    st.pwr_thermal_on = fr->pwr_thermal_on;
    st.pwr_plcb_on = fr->pwr_plcb_on;
    st.pwr_lrf_on = fr->pwr_lrf_on;
    st.pwr_overall = fr->pwr_overall;

    return api2_send_tracker_telem((*seq_counter)++, camera_id, owl_timestamp_us, &st);
}

static uint8_t owl_main_resolve_outbound_camera_id(const owl_telem_frame_t *fr,
                                                   uint8_t fallback_camera_id)
{
    uint8_t camera_id;

    if (fr == NULL) {
        return fallback_camera_id;
    }

    camera_id = fr->tracker_cam_id;
    if ((camera_id == OWL_TRACK_CAM_THERMAL) ||
        (camera_id == OWL_TRACK_CAM_LOW_LIGHT) ||
        (camera_id == OWL_TRACK_CAM_DAY)) {
        return camera_id;
    }

    return fallback_camera_id;
}

static void owl_main_publish_shutdown_leds_off(uint32_t *seq_counter, const char *config_path)
{
    const uint8_t lrf_reset_led_id =
        owl_main_load_button_led_id(config_path, "LRF_RESET_LED", 62u);
    const uint8_t optics_reset_led_id =
        owl_main_load_button_led_id(config_path, "OPTICS_RESET_LED", 61u);
    const uint8_t lrf_led_id =
        owl_main_load_button_led_id(config_path, "LRF_LED", 76u);
    const uint8_t sw_lrf_status_led_id =
        owl_main_load_button_led_id(config_path, "SW_LRF_Status_LED", 81u);

    owl_main_publish_button_led(seq_counter, lrf_reset_led_id, "LRF_RESET_LED", 0u);
    owl_main_publish_button_led(seq_counter, optics_reset_led_id, "OPTICS_RESET_LED", 0u);
    owl_main_publish_button_led(seq_counter, lrf_led_id, "LRF_LED", 0u);
    owl_main_publish_button_led(seq_counter, sw_lrf_status_led_id, "SW_LRF_Status_LED", 0u);
}

static int owl_main_load_camera_settings(const char *path,
                                         camera_params_t *params,
                                         uint16_t *tcp_port_out,
                                         bool *telemetry_enable_out)
{
    char value[64];

    if ((path == NULL) || (params == NULL) || (tcp_port_out == NULL) || (telemetry_enable_out == NULL)) {
        return -1;
    }

    (void)memset(params, 0, sizeof(*params));
    *tcp_port_out = OWL_TCP_PORT;
    *telemetry_enable_out = false;

    if (ini_get_value(path, "camera", "name", value, sizeof(value)) == 0) {
        (void)strncpy(params->name, value, sizeof(params->name) - 1u);
        params->name[sizeof(params->name) - 1u] = '\0';
    }
    if (ini_get_value(path, "camera", "ip", value, sizeof(value)) == 0) {
        (void)strncpy(params->camera_ip, value, sizeof(params->camera_ip) - 1u);
        params->camera_ip[sizeof(params->camera_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "camera", "tcp_port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, tcp_port_out);
    }
    if ((ini_get_value(path, "mcast_camera", "enabled", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "enabled", value, sizeof(value)) == 0)) {
        (void)owl_main_parse_bool_string(value, &params->udp_mcast_enabled);
    }
    if ((ini_get_value(path, "mcast_camera", "group_ip", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "group_ip", value, sizeof(value)) == 0)) {
        (void)strncpy(params->udp_mcast_group_ip, value, sizeof(params->udp_mcast_group_ip) - 1u);
        params->udp_mcast_group_ip[sizeof(params->udp_mcast_group_ip) - 1u] = '\0';
    }
    if ((ini_get_value(path, "mcast_camera", "port", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "port", value, sizeof(value)) == 0)) {
        (void)owl_main_parse_u16_string(value, &params->udp_mcast_port);
    }
    if ((ini_get_value(path, "mcast_common", "iface_ip", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "iface_ip", value, sizeof(value)) == 0)) {
        (void)strncpy(params->udp_mcast_iface_ip, value, sizeof(params->udp_mcast_iface_ip) - 1u);
        params->udp_mcast_iface_ip[sizeof(params->udp_mcast_iface_ip) - 1u] = '\0';
    }
    if ((ini_get_value(path, "mcast_common", "ttl", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "ttl", value, sizeof(value)) == 0)) {
        uint16_t parsed = 0u;
        if (owl_main_parse_u16_string(value, &parsed) == 0) {
            params->udp_mcast_ttl = (uint8_t)parsed;
        }
    }
    if ((ini_get_value(path, "mcast_common", "loopback", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "loopback", value, sizeof(value)) == 0)) {
        bool loopback = false;
        if (owl_main_parse_bool_string(value, &loopback) == 0) {
            params->udp_mcast_loopback = loopback ? 1u : 0u;
        }
    }
    if ((ini_get_value(path, "mcast_common", "camera_id", value, sizeof(value)) == 0) ||
        (ini_get_value(path, "udp_multicast", "camera_id", value, sizeof(value)) == 0)) {
        uint16_t parsed = 0u;
        if (owl_main_parse_u16_string(value, &parsed) == 0) {
            params->udp_camera_id = (uint8_t)parsed;
        }
    }
    if (ini_get_value(path, "camera", "telemetry_enabled", value, sizeof(value)) == 0) {
        (void)owl_main_parse_bool_string(value, telemetry_enable_out);
    } else if ((ini_get_value(path, "mcast_camera", "enabled", value, sizeof(value)) == 0) ||
               (ini_get_value(path, "udp_multicast", "enabled", value, sizeof(value)) == 0)) {
        (void)owl_main_parse_bool_string(value, telemetry_enable_out);
    }
    if (ini_get_value(path, "telemetry", "bind_ip", value, sizeof(value)) == 0) {
        (void)strncpy(params->telemetry_bind_ip, value, sizeof(params->telemetry_bind_ip) - 1u);
        params->telemetry_bind_ip[sizeof(params->telemetry_bind_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "telemetry", "port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, &params->telemetry_port);
    }

    return camera_params_validate(params) ? 0 : -1;
}

static int owl_main_load_api2_settings(const char *path, api2_cfg_t *cfg)
{
    char value[64];

    if ((path == NULL) || (cfg == NULL)) {
        return -1;
    }

    api2_cfg_set_defaults(cfg);

    if (ini_get_value(path, "mcast_common", "iface_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->iface_ip, value, sizeof(cfg->iface_ip) - 1u);
        cfg->iface_ip[sizeof(cfg->iface_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_common", "ttl", value, sizeof(value)) == 0) {
        uint16_t parsed = 0u;
        if (owl_main_parse_u16_string(value, &parsed) == 0) {
            cfg->ttl = (uint8_t)parsed;
        }
    }
    if (ini_get_value(path, "mcast_common", "loopback", value, sizeof(value)) == 0) {
        bool loopback = false;
        if (owl_main_parse_bool_string(value, &loopback) == 0) {
            cfg->loopback = loopback ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_common", "camera_id", value, sizeof(value)) == 0) {
        uint16_t parsed = 0u;
        if (owl_main_parse_u16_string(value, &parsed) == 0) {
            cfg->camera_id = (uint8_t)parsed;
        }
    }

    if (ini_get_value(path, "mcast_camera", "enabled", value, sizeof(value)) == 0) {
        bool enabled = false;
        if (owl_main_parse_bool_string(value, &enabled) == 0) {
            cfg->camera.enabled = enabled ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_camera", "group_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->camera.group_ip, value, sizeof(cfg->camera.group_ip) - 1u);
        cfg->camera.group_ip[sizeof(cfg->camera.group_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_camera", "port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, &cfg->camera.port);
    }

    if (ini_get_value(path, "mcast_joystick", "enabled", value, sizeof(value)) == 0) {
        bool enabled = false;
        if (owl_main_parse_bool_string(value, &enabled) == 0) {
            cfg->joystick.enabled = enabled ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_joystick", "group_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->joystick.group_ip, value, sizeof(cfg->joystick.group_ip) - 1u);
        cfg->joystick.group_ip[sizeof(cfg->joystick.group_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_joystick", "port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, &cfg->joystick.port);
    }

    if (ini_get_value(path, "mcast_button_led", "enabled", value, sizeof(value)) == 0) {
        bool enabled = false;
        if (owl_main_parse_bool_string(value, &enabled) == 0) {
            cfg->button_led.enabled = enabled ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_button_led", "group_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->button_led.group_ip, value, sizeof(cfg->button_led.group_ip) - 1u);
        cfg->button_led.group_ip[sizeof(cfg->button_led.group_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_button_led", "port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, &cfg->button_led.port);
    }

    if (ini_get_value(path, "mcast_tracker_telemetry", "enabled", value, sizeof(value)) == 0) {
        bool enabled = false;
        if (owl_main_parse_bool_string(value, &enabled) == 0) {
            cfg->tracker_telem.enabled = enabled ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_tracker_telemetry", "group_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->tracker_telem.group_ip, value, sizeof(cfg->tracker_telem.group_ip) - 1u);
        cfg->tracker_telem.group_ip[sizeof(cfg->tracker_telem.group_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_tracker_telemetry", "port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, &cfg->tracker_telem.port);
    }

    if (ini_get_value(path, "mcast_external_track", "enabled", value, sizeof(value)) == 0) {
        bool enabled = false;
        if (owl_main_parse_bool_string(value, &enabled) == 0) {
            cfg->external_track.enabled = enabled ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_external_track", "group_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->external_track.group_ip, value, sizeof(cfg->external_track.group_ip) - 1u);
        cfg->external_track.group_ip[sizeof(cfg->external_track.group_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_external_track", "port", value, sizeof(value)) == 0) {
        (void)owl_main_parse_u16_string(value, &cfg->external_track.port);
    }

    return 0;
}

int main(void)
{
    camera_params_t cam_cfg;
    api2_cfg_t api2_cfg;
    char config_path[128];
    owl_cam_t cam;
    owl_telem_t telem;
    pthread_mutex_t cam_cmd_lock = PTHREAD_MUTEX_INITIALIZER;
    uint16_t cam_tcp_port = OWL_TCP_PORT;
    bool telemetry_enable = false;
    uint8_t selected_cam = OWL_TRACK_CAM_THERMAL;
    uint8_t sw_lrf_status_led_id = 81u;
    uint32_t udp_mcast_seq = 1u;
    int api2_open = 0;
    int button_led_open = 0;
    int external_track_open = 0;
    int joystick_open = 0;
    int telem_open = 0;
    int camera_connected = 1;
    uint64_t last_camera_health_ms = 0u;
    unsigned int telem_rx_log_count = 0u;
    int rc;

    (void)memset(&cam_cfg, 0, sizeof(cam_cfg));
    (void)memset(&api2_cfg, 0, sizeof(api2_cfg));
    (void)memset(&cam, 0, sizeof(cam));
    (void)memset(&telem, 0, sizeof(telem));
    (void)platform_install_signal_handlers(&g_owl_main_running);
    app_log_init("owl_md860_mcast");
    (void)owl_main_resolve_config_path(config_path, sizeof(config_path));

    rc = owl_main_load_camera_settings(config_path, &cam_cfg, &cam_tcp_port, &telemetry_enable);
    if (rc != 0) {
        APP_LOG_ERROR("[owl_main] failed to load camera settings from %s", config_path);
        app_log_shutdown();
        return 1;
    }

    rc = owl_main_load_api2_settings(config_path, &api2_cfg);
    if (rc != 0) {
        APP_LOG_ERROR("[owl_main] failed to load multicast settings from %s", config_path);
        app_log_shutdown();
        return 1;
    }
    sw_lrf_status_led_id = owl_main_load_button_led_id(config_path, "SW_LRF_Status_LED", 81u);

    APP_LOG_INFO("[owl_main] joystick mcast enabled=%u group=%s port=%u iface=%s ttl=%u loopback=%u",
                 (unsigned)api2_cfg.joystick.enabled,
                 api2_cfg.joystick.group_ip,
                 (unsigned)api2_cfg.joystick.port,
                 api2_cfg.iface_ip,
                 (unsigned)api2_cfg.ttl,
                 (unsigned)api2_cfg.loopback);

    rc = owl_main_wait_for_camera_ready(&cam, cam_cfg.camera_ip, cam_tcp_port);
    if (rc != OWL_OK) {
        owl_cam_close(&cam);
        app_log_shutdown();
        return 1;
    }

    rc = api2_init(&api2_cfg);
    if (rc != 0) {
        APP_LOG_ERROR("[owl_main] api2_init failed rc=%d", rc);
        owl_cam_close(&cam);
        app_log_shutdown();
        return 1;
    }
    api2_open = 1;
    if (command_event_log_init() != 0) {
        APP_LOG_WARN("[owl_main] failed to initialize command event log");
    }
    camera_iface_set_udp_mcast(cam_cfg.udp_mcast_enabled, api2_cfg.camera_id, &udp_mcast_seq);
    owl_main_publish_button_led(&udp_mcast_seq,
                                sw_lrf_status_led_id,
                                "SW_LRF_Status_LED",
                                1u);

    rc = owl_cam_set_telemetry(&cam, telemetry_enable);
    if (rc != OWL_OK) {
        APP_LOG_WARN("[owl_main] owl_cam_set_telemetry failed rc=%d", rc);
    }
    if (telemetry_enable) {
        const char *bind_ip = ((cam_cfg.telemetry_bind_ip[0] != '\0') &&
                               (strcmp(cam_cfg.telemetry_bind_ip, "0.0.0.0") != 0))
                                  ? cam_cfg.telemetry_bind_ip
                                  : NULL;

        rc = camera_telem_open(&telem, bind_ip, cam_cfg.telemetry_port);
        if (rc == OWL_OK) {
            telem_open = 1;
            APP_LOG_INFO("[owl_main] camera telemetry receive enabled udp_port=%u bind_ip=%s",
                         (unsigned)telem.port,
                         (bind_ip != NULL) ? bind_ip : "0.0.0.0");
        } else {
            APP_LOG_ERROR("[owl_main] camera_telem_open failed bind_ip=%s rc=%d",
                          (bind_ip != NULL) ? bind_ip : "0.0.0.0", rc);
        }
    }

    rc = button_led_rx_start(&cam, &cam_cmd_lock, &selected_cam);
    if (rc == 0) {
        button_led_open = 1;
    } else {
        APP_LOG_ERROR("[owl_main] button_led_rx_start failed rc=%d", rc);
    }

    rc = joystick_rx_start(&cam, &cam_cmd_lock, &selected_cam);
    if (rc == 0) {
        joystick_open = 1;
    } else {
        APP_LOG_ERROR("[owl_main] joystick_rx_start failed rc=%d", rc);
    }

    rc = external_track_rx_start(&cam, &cam_cmd_lock, &selected_cam);
    if (rc == 0) {
        external_track_open = 1;
    } else {
        APP_LOG_ERROR("[owl_main] external_track_rx_start failed rc=%d", rc);
    }

    while (g_owl_main_running != 0) {
        const uint64_t now_ms = platform_monotonic_ms();
        (void)owl_main_check_or_reconnect_camera(&cam,
                                                 &cam_cmd_lock,
                                                 cam_cfg.camera_ip,
                                                 cam_tcp_port,
                                                 telemetry_enable,
                                                 now_ms,
                                                 &last_camera_health_ms,
                                                 &camera_connected);

        if (telem_open != 0) {
            owl_telem_frame_t fr;
            uint8_t outbound_camera_id = api2_cfg.camera_id;
            const int telem_rc = camera_telem_recv(&telem, &fr, 50);
            //printf("telemetry=%d",telem_rc);

            if (telem_rc > 0) {
                const uint64_t owl_timestamp_us = platform_monotonic_us();
                outbound_camera_id = owl_main_resolve_outbound_camera_id(&fr, api2_cfg.camera_id);
                camera_iface_set_udp_mcast(cam_cfg.udp_mcast_enabled, outbound_camera_id, &udp_mcast_seq);
                button_led_rx_sync_telemetry(&fr);
                const int cam_mcast_rc =
                    owl_main_publish_camera_telem_full(&udp_mcast_seq,
                                                       outbound_camera_id,
                                                       owl_timestamp_us,
                                                       &fr);
                const int tracker_mcast_rc =
                    owl_main_publish_tracker_telem(&udp_mcast_seq,
                                                   outbound_camera_id,
                                                   owl_timestamp_us,
                                                   &fr);

                camera_telem_publish(&cam_cfg, &fr);
                if ((telem_rx_log_count < 10u) || ((telem_rx_log_count % 20u) == 0u)) {
                    APP_LOG_INFO("[owl_main] telemetry rx ok cam_id=%u lrf=%u tracker=(%u,%u) cam_mcast_rc=%d tracker_mcast_rc=%d",
                                 (unsigned)outbound_camera_id,
                                 (unsigned)fr.lrf_range,
                                 (unsigned)fr.tracker_ret_x,
                                 (unsigned)fr.tracker_ret_y,
                                 cam_mcast_rc,
                                 tracker_mcast_rc);
                }
                telem_rx_log_count++;
                continue;
            }
            if ((telem_rc < 0) && (telem_rc != -4) && (telem_rc != -5)) {
                APP_LOG_ERROR("[owl_main] camera_telem_recv failed rc=%d", telem_rc);
            }
        } else {
            platform_sleep_ms(50u);
        }
    }

    if (joystick_open != 0) {
        joystick_rx_stop();
    }
    if (external_track_open != 0) {
        external_track_rx_stop();
    }
    if (button_led_open != 0) {
        button_led_rx_stop();
    }
    if (api2_open != 0) {
        owl_main_publish_shutdown_leds_off(&udp_mcast_seq, config_path);
    }
    command_event_log_shutdown();
    if (api2_open != 0) {
        api2_shutdown();
    }
    if (telem_open != 0) {
        camera_telem_close(&telem);
    }

    owl_cam_close(&cam);
    app_log_shutdown();
    return 0;
}
