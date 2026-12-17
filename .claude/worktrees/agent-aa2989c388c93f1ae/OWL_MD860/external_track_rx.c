#include "external_track_rx.h"

#include "api2_mcast_win.h"
#include "app_log.h"
#include "command_event_log.h"
#include "tracker.h"
#include "platform_compat.h"

#if defined(__has_include)
#if __has_include("cJSON.h")
#include "cJSON.h"
#elif __has_include(<cjson/cJSON.h>)
#include <cjson/cJSON.h>
#else
#error "cJSON headers not found. Install libcjson-dev or provide cJSON.h."
#endif
#else
#include "cJSON.h"
#endif

#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define EXT_TRACK_DAY_MAX_X       (1919u)
#define EXT_TRACK_DAY_MAX_Y       (1079u)
#define EXT_TRACK_THERMAL_MAX_X   (1279u)
#define EXT_TRACK_THERMAL_MAX_Y   (719u)

typedef struct
{
    uint8_t cam_id;
    uint16_t x;
    uint16_t y;
    uint8_t start;
    uint8_t has_coords;
} external_track_command_t;

static pthread_t g_external_track_rx_thread;
static int g_external_track_rx_thread_started = 0;
static volatile int g_external_track_rx_running = 0;
static owl_cam_t *g_external_track_rx_cam = NULL;
static pthread_mutex_t *g_external_track_rx_cam_lock = NULL;
static uint8_t *g_external_track_selected_cam_ptr = NULL;

static int external_track_is_valid_cam(uint8_t cam_id)
{
    return (cam_id == OWL_TRACK_CAM_THERMAL) ||
           (cam_id == OWL_TRACK_CAM_LOW_LIGHT) ||
           (cam_id == OWL_TRACK_CAM_DAY);
}

static void external_track_get_limits(uint8_t cam_id, uint16_t *max_x_out, uint16_t *max_y_out)
{
    uint16_t max_x = EXT_TRACK_DAY_MAX_X;
    uint16_t max_y = EXT_TRACK_DAY_MAX_Y;

    if ((max_x_out == NULL) || (max_y_out == NULL)) {
        return;
    }

    if (cam_id == OWL_TRACK_CAM_THERMAL) {
        max_x = EXT_TRACK_THERMAL_MAX_X;
        max_y = EXT_TRACK_THERMAL_MAX_Y;
    }

    *max_x_out = max_x;
    *max_y_out = max_y;
}

static void external_track_get_center(uint8_t cam_id, uint16_t *x_out, uint16_t *y_out)
{
    uint16_t x = 960u;
    uint16_t y = 540u;

    if ((x_out == NULL) || (y_out == NULL)) {
        return;
    }

    if (cam_id == OWL_TRACK_CAM_THERMAL) {
        x = 640u;
        y = 360u;
    }

    *x_out = x;
    *y_out = y;
}

static int external_track_parse_bool_command(const cJSON *root, uint8_t *start_out)
{
    const cJSON *item = NULL;

    if ((root == NULL) || (start_out == NULL)) {
        return -1;
    }

    item = cJSON_GetObjectItemCaseSensitive(root, "start");
    if (cJSON_IsBool(item)) {
        *start_out = cJSON_IsTrue(item) ? 1u : 0u;
        return 0;
    }
    if (cJSON_IsNumber(item)) {
        *start_out = (item->valuedouble != 0.0) ? 1u : 0u;
        return 0;
    }

    item = cJSON_GetObjectItemCaseSensitive(root, "command");
    if (cJSON_IsString(item) && (item->valuestring != NULL)) {
        if (strcmp(item->valuestring, "start") == 0) {
            *start_out = 1u;
            return 0;
        }
        if ((strcmp(item->valuestring, "stop") == 0) ||
            (strcmp(item->valuestring, "drop") == 0)) {
            *start_out = 0u;
            return 0;
        }
    }

    item = cJSON_GetObjectItemCaseSensitive(root, "action");
    if (cJSON_IsString(item) && (item->valuestring != NULL)) {
        if (strcmp(item->valuestring, "start") == 0) {
            *start_out = 1u;
            return 0;
        }
        if ((strcmp(item->valuestring, "stop") == 0) ||
            (strcmp(item->valuestring, "drop") == 0)) {
            *start_out = 0u;
            return 0;
        }
    }

    return -1;
}

static int external_track_parse_command(const char *json_str, external_track_command_t *cmd_out)
{
    cJSON *root = NULL;
    const cJSON *type = NULL;
    const cJSON *cam_id = NULL;
    const cJSON *x = NULL;
    const cJSON *y = NULL;
    int require_coords = 1;
    int rc = -1;

    if ((json_str == NULL) || (cmd_out == NULL)) {
        return -1;
    }

    root = cJSON_Parse(json_str);
    if (root == NULL) {
        return -1;
    }

    type = cJSON_GetObjectItemCaseSensitive(root, "type");
    if (!cJSON_IsString(type) || (type->valuestring == NULL)) {
        goto done;
    }
    if ((strcmp(type->valuestring, "external_track") != 0) &&
        (strcmp(type->valuestring, "external_track_drop") != 0)) {
        goto done;
    }
    if (strcmp(type->valuestring, "external_track_drop") == 0) {
        require_coords = 0;
    }

    cam_id = cJSON_GetObjectItemCaseSensitive(root, "cam_id");
    x = cJSON_GetObjectItemCaseSensitive(root, "x");
    y = cJSON_GetObjectItemCaseSensitive(root, "y");
    if (!cJSON_IsNumber(cam_id)) {
        goto done;
    }

    cmd_out->cam_id = (uint8_t)cJSON_GetNumberValue(cam_id);
    if (external_track_parse_bool_command(root, &cmd_out->start) != 0) {
        if (require_coords != 0) {
            goto done;
        }
        cmd_out->start = 0u;
    }

    cmd_out->has_coords = (cJSON_IsNumber(x) && cJSON_IsNumber(y)) ? 1u : 0u;
    if (cmd_out->has_coords != 0u) {
        cmd_out->x = (uint16_t)cJSON_GetNumberValue(x);
        cmd_out->y = (uint16_t)cJSON_GetNumberValue(y);
    } else if (cmd_out->start != 0u) {
        goto done;
    } else {
        external_track_get_center(cmd_out->cam_id, &cmd_out->x, &cmd_out->y);
    }

    rc = 0;

done:
    cJSON_Delete(root);
    return rc;
}

static int external_track_apply_command(const external_track_command_t *cmd)
{
    int rc = OWL_OK;
    uint16_t max_x = 0u;
    uint16_t max_y = 0u;
    char detail[160];

    if ((cmd == NULL) ||
        (g_external_track_rx_cam == NULL) ||
        (g_external_track_rx_cam_lock == NULL) ||
        (external_track_is_valid_cam(cmd->cam_id) == 0)) {
        return -1;
    }

    external_track_get_limits(cmd->cam_id, &max_x, &max_y);
    if ((cmd->x > max_x) || (cmd->y > max_y)) {
        return OWL_ERR_ARG;
    }

    if (pthread_mutex_lock(g_external_track_rx_cam_lock) != 0) {
        return -1;
    }

    rc = owl_cam_tracker_switch_camera(g_external_track_rx_cam, cmd->cam_id);
    if ((rc == OWL_OK) && (g_external_track_selected_cam_ptr != NULL)) {
        *g_external_track_selected_cam_ptr = cmd->cam_id;
    }
    if (rc == OWL_OK) {
        rc = cmd->start != 0u
                 ? owl_tracker_mode_on(cmd->cam_id, cmd->x, cmd->y)
                 : owl_tracker_mode_off(cmd->cam_id, cmd->x, cmd->y);
    }

    (void)pthread_mutex_unlock(g_external_track_rx_cam_lock);
    (void)snprintf(detail,
                   sizeof(detail),
                   "cam_id=%u start=%u x=%u y=%u rc=%d",
                   (unsigned)cmd->cam_id,
                   (unsigned)cmd->start,
                   (unsigned)cmd->x,
                   (unsigned)cmd->y,
                   rc);
    command_event_log_write("external_track_rx", "camera_track_command", detail);
    return rc;
}

static void *external_track_rx_thread_main(void *arg)
{
    (void)arg;

    while (g_external_track_rx_running != 0) {
        char json_buf[API2_MAX_JSON];
        external_track_command_t cmd;
        int rc;

        rc = api2_poll_external_track_json(json_buf, sizeof(json_buf));
        if (rc < 0) {
            platform_sleep_ms(20u);
            continue;
        }
        if (rc == 0) {
            platform_sleep_ms(10u);
            continue;
        }

        if (external_track_parse_command(json_buf, &cmd) != 0) {
            APP_LOG_WARN("[external_track_rx] parse failed json=%s", json_buf);
            continue;
        }

        rc = external_track_apply_command(&cmd);
        if (rc == OWL_OK) {
            APP_LOG_INFO("[external_track_rx] command=%s cam=%u x=%u y=%u has_coords=%u rc=%d",
                         (cmd.start != 0u) ? "start" : "stop",
                         (unsigned)cmd.cam_id,
                         (unsigned)cmd.x,
                         (unsigned)cmd.y,
                         (unsigned)cmd.has_coords,
                         rc);
        } else {
            APP_LOG_ERROR("[external_track_rx] command=%s cam=%u x=%u y=%u has_coords=%u rc=%d",
                          (cmd.start != 0u) ? "start" : "stop",
                          (unsigned)cmd.cam_id,
                          (unsigned)cmd.x,
                          (unsigned)cmd.y,
                          (unsigned)cmd.has_coords,
                          rc);
        }
    }

    return NULL;
}

int external_track_rx_start(owl_cam_t *cam, pthread_mutex_t *cam_lock, uint8_t *selected_cam_ptr)
{
    if ((cam == NULL) || (cam_lock == NULL) || (selected_cam_ptr == NULL)) {
        return -1;
    }
    if (g_external_track_rx_thread_started != 0) {
        return 0;
    }

    g_external_track_rx_cam = cam;
    g_external_track_rx_cam_lock = cam_lock;
    g_external_track_selected_cam_ptr = selected_cam_ptr;
    g_external_track_rx_running = 1;

    if (pthread_create(&g_external_track_rx_thread, NULL, external_track_rx_thread_main, NULL) != 0) {
        g_external_track_rx_running = 0;
        g_external_track_rx_cam = NULL;
        g_external_track_rx_cam_lock = NULL;
        g_external_track_selected_cam_ptr = NULL;
        return -1;
    }

    g_external_track_rx_thread_started = 1;
    return 0;
}

void external_track_rx_stop(void)
{
    if (g_external_track_rx_thread_started == 0) {
        g_external_track_rx_running = 0;
        g_external_track_rx_cam = NULL;
        g_external_track_rx_cam_lock = NULL;
        g_external_track_selected_cam_ptr = NULL;
        return;
    }

    g_external_track_rx_running = 0;
    (void)pthread_join(g_external_track_rx_thread, NULL);
    g_external_track_rx_thread_started = 0;
    g_external_track_rx_cam = NULL;
    g_external_track_rx_cam_lock = NULL;
    g_external_track_selected_cam_ptr = NULL;
}
