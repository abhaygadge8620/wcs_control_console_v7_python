#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "api2_mcast_win.h"
#include "app_log.h"
#include "platform_compat.h"
#include "button_mcast.h"
#include "config_ini.h"
#include "ini_parser.h"
#include "uart_protocol.h"
#include "uart_win.h"

static volatile sig_atomic_t g_uart_app_running = 1;

static const char *uart_app_find_config_path(void)
{
    static const char *const candidates[] = {
        "config.ini",
        "UART API/config.ini",
        "./UART API/config.ini",
        "../UART API/config.ini"
    };
    size_t i;

    for (i = 0; i < (sizeof(candidates) / sizeof(candidates[0])); ++i) {
        if (access(candidates[i], R_OK) == 0) {
            return candidates[i];
        }
    }

    return "config.ini";
}

typedef struct
{
    const Config *cfg;
    uart_t *uart;
    pthread_t thread;
    pthread_mutex_t lock;
    volatile int running;
    int started;
    uint8_t led_seen[256];
    uint8_t led_values[256];
    uint8_t led_source[256];
} uart_led_rx_ctx_t;

typedef struct
{
    uint8_t seen[256];
    uint8_t value[256];
    uint8_t source[256];
} state_snapshot_t;

static const char *dashboard_find_name_in_entries(const id_entry_t *entries,
                                                  size_t count,
                                                  uint8_t id)
{
    size_t i;

    if (entries == NULL) {
        return NULL;
    }

    for (i = 0u; i < count; ++i) {
        if ((entries[i].valid != 0u) && (entries[i].id == id)) {
            return entries[i].name;
        }
    }

    return NULL;
}

enum
{
    DASH_SRC_NONE = 0,
    DASH_SRC_UART = 1,
    DASH_SRC_MCAST = 2
};

static int uart_app_parse_u16_string(const char *s, uint16_t *out)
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

static int uart_app_parse_bool_string(const char *s, bool *out)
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

static int uart_app_load_api2_settings(const char *path, api2_cfg_t *cfg)
{
    char value[64];

    if ((path == NULL) || (cfg == NULL)) {
        return -1;
    }

    api2_cfg_set_defaults(cfg);
    cfg->camera.enabled = 0u;
    cfg->joystick.enabled = 0u;

    if (ini_get_value(path, "mcast_common", "iface_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->iface_ip, value, sizeof(cfg->iface_ip) - 1u);
        cfg->iface_ip[sizeof(cfg->iface_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_common", "ttl", value, sizeof(value)) == 0) {
        uint16_t parsed = 0u;
        if (uart_app_parse_u16_string(value, &parsed) == 0) {
            cfg->ttl = (uint8_t)parsed;
        }
    }
    if (ini_get_value(path, "mcast_common", "loopback", value, sizeof(value)) == 0) {
        bool loopback = false;
        if (uart_app_parse_bool_string(value, &loopback) == 0) {
            cfg->loopback = loopback ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_button_led", "enabled", value, sizeof(value)) == 0) {
        bool enabled = false;
        if (uart_app_parse_bool_string(value, &enabled) == 0) {
            cfg->button_led.enabled = enabled ? 1u : 0u;
        }
    }
    if (ini_get_value(path, "mcast_button_led", "group_ip", value, sizeof(value)) == 0) {
        (void)strncpy(cfg->button_led.group_ip, value, sizeof(cfg->button_led.group_ip) - 1u);
        cfg->button_led.group_ip[sizeof(cfg->button_led.group_ip) - 1u] = '\0';
    }
    if (ini_get_value(path, "mcast_button_led", "port", value, sizeof(value)) == 0) {
        (void)uart_app_parse_u16_string(value, &cfg->button_led.port);
    }

    return 0;
}

static const char *uart_led_find_key_value(const char *json_str, const char *key)
{
    char pattern[64];
    const char *match;
    int n;

    if ((json_str == NULL) || (key == NULL)) {
        return NULL;
    }

    n = snprintf(pattern, sizeof(pattern), "\"%s\":", key);
    if ((n < 0) || ((size_t)n >= sizeof(pattern))) {
        return NULL;
    }

    match = strstr(json_str, pattern);
    if (match == NULL) {
        return NULL;
    }

    return match + (size_t)n;
}

static int uart_led_copy_string_value(const char *json_str, const char *key, char *out, size_t out_sz)
{
    const char *value_str;
    const char *end_quote;
    size_t len;

    if ((json_str == NULL) || (key == NULL) || (out == NULL) || (out_sz < 2u)) {
        return -1;
    }

    value_str = uart_led_find_key_value(json_str, key);
    if ((value_str == NULL) || (*value_str != '"')) {
        return -1;
    }

    value_str++;
    end_quote = strchr(value_str, '"');
    if (end_quote == NULL) {
        return -1;
    }

    len = (size_t)(end_quote - value_str);
    if (len >= out_sz) {
        len = out_sz - 1u;
    }

    (void)memcpy(out, value_str, len);
    out[len] = '\0';
    return 0;
}

static int uart_led_find_named_object(const char *json_str,
                                      const char *key,
                                      const char **obj_start_out,
                                      const char **obj_end_out)
{
    char pattern[64];
    const char *match;
    const char *start;
    const char *p;
    int depth = 0;
    int n;

    if ((json_str == NULL) || (key == NULL) || (obj_start_out == NULL) || (obj_end_out == NULL)) {
        return -1;
    }

    n = snprintf(pattern, sizeof(pattern), "\"%s\":{", key);
    if ((n < 0) || ((size_t)n >= sizeof(pattern))) {
        return -1;
    }

    match = strstr(json_str, pattern);
    if (match == NULL) {
        return -1;
    }

    start = match + (size_t)n - 1u;
    for (p = start; *p != '\0'; ++p) {
        if (*p == '{') {
            depth++;
        } else if (*p == '}') {
            depth--;
            if (depth == 0) {
                *obj_start_out = start;
                *obj_end_out = p;
                return 0;
            }
        }
    }

    return -1;
}

static int uart_led_parse_u8_in_range(const char *start, const char *end, const char *key, uint8_t *out_value)
{
    char pattern[32];
    const char *match;
    char *endptr = NULL;
    long parsed;
    int n;

    if ((start == NULL) || (end == NULL) || (key == NULL) || (out_value == NULL) || (start > end)) {
        return -1;
    }

    n = snprintf(pattern, sizeof(pattern), "\"%s\":", key);
    if ((n < 0) || ((size_t)n >= sizeof(pattern))) {
        return -1;
    }

    match = strstr(start, pattern);
    if ((match == NULL) || (match > end)) {
        return -1;
    }

    match += (size_t)n;
    parsed = strtol(match, &endptr, 10);
    if ((endptr == match) || (endptr > (end + 1))) {
        return -1;
    }
    if (parsed < 0L) {
        parsed = 0L;
    }
    if (parsed > 255L) {
        parsed = 255L;
    }

    *out_value = (uint8_t)parsed;
    return 0;
}

static int uart_led_resolve_output_id(const Config *cfg, const char *name, uint8_t *id_out)
{
    if ((cfg == NULL) || (name == NULL) || (id_out == NULL)) {
        return -1;
    }

    if (config_get_button_led_id(cfg, name, id_out) == 0) {
        return 0;
    }
    if (config_get_led_id(cfg, name, id_out) == 0) {
        return 0;
    }

    return -1;
}

static int uart_led_should_force_refresh(const char *name)
{
    if (name == NULL) {
        return 0;
    }
    return (strcmp(name, "TRN_LOCK") == 0) ||
           (strcmp(name, "TRN_UNLOCK") == 0) ||
           (strcmp(name, "ELV_LOCK") == 0) ||
           (strcmp(name, "ELV_UNLOCK") == 0);
}

static int uart_led_apply_value(uart_led_rx_ctx_t *ctx, const char *name, uint8_t value)
{
    uint8_t output_id = 0u;
    uint8_t normalized = (value != 0u) ? 1u : 0u;
    int force_refresh = 0;
    int rc;

    if ((ctx == NULL) || (ctx->cfg == NULL) || (ctx->uart == NULL) || (name == NULL)) {
        APP_LOG_ERROR("[uart_led_rx] apply_value invalid args name=%s", (name != NULL) ? name : "(null)");
        return -1;
    }

    if (uart_led_resolve_output_id(ctx->cfg, name, &output_id) != 0) {
        APP_LOG_WARN("[uart_led_rx] unresolved led mapping name=%s value=%u", name, (unsigned)normalized);
        return 0;
    }

    force_refresh = uart_led_should_force_refresh(name);
    APP_LOG_INFO("[uart_led_rx] RX led name=%s output_id=%u value=%u force_refresh=%d",
                 name,
                 (unsigned)output_id,
                 (unsigned)normalized,
                 force_refresh);

    if (pthread_mutex_lock(&ctx->lock) != 0) {
        APP_LOG_ERROR("[uart_led_rx] mutex lock failed name=%s output_id=%u", name, (unsigned)output_id);
        return -1;
    }

    if ((force_refresh == 0) &&
        (ctx->led_seen[output_id] != 0u) &&
        (ctx->led_values[output_id] == normalized)) {
        (void)pthread_mutex_unlock(&ctx->lock);
        APP_LOG_INFO("[uart_led_rx] skip duplicate name=%s output_id=%u value=%u",
                     name,
                     (unsigned)output_id,
                     (unsigned)normalized);
        return 0;
    }

    ctx->led_seen[output_id] = 1u;
    ctx->led_values[output_id] = normalized;
    ctx->led_source[output_id] = DASH_SRC_MCAST;
    (void)pthread_mutex_unlock(&ctx->lock);

    rc = uart_send_control(ctx->uart, output_id, normalized);
    APP_LOG_INFO("[uart_led_rx] uart_send_control name=%s output_id=%u value=%u rc=%d",
                 name,
                 (unsigned)output_id,
                 (unsigned)normalized,
                 rc);
    return rc;
}

static void dashboard_clear_screen(void)
{
    (void)printf("\033[2J\033[H");
}

static const char *dashboard_source_name(uint8_t source)
{
    switch (source) {
    case DASH_SRC_UART:
        return "uart";
    case DASH_SRC_MCAST:
        return "mcast";
    default:
        return "-";
    }
}

static void dashboard_print_separator(int name_width)
{
    int i;

    (void)printf("+----+");
    for (i = 0; i < name_width + 2; ++i) {
        (void)printf("-");
    }
    (void)printf("+-----+-------+--------+\n");
}

static const char *dashboard_find_signal_name(const Config *cfg, uint8_t id)
{
    const char *name;

    if (cfg == NULL) {
        return NULL;
    }

    name = dashboard_find_name_in_entries(cfg->button_ids, BUTTON_COUNT, id);
    if (name != NULL) {
        return name;
    }

    name = dashboard_find_name_in_entries(cfg->button_led_ids, BUTTON_LED_COUNT, id);
    if (name != NULL) {
        return name;
    }

    name = dashboard_find_name_in_entries(cfg->switch_ids, SWITCH_COUNT, id);
    if (name != NULL) {
        return name;
    }

    name = dashboard_find_name_in_entries(cfg->led_ids, LED_COUNT, id);
    if (name != NULL) {
        return name;
    }

    return dashboard_find_name_in_entries(cfg->knob_ids, KNOB_COUNT, id);
}

static void dashboard_print_uart_line(const char *label,
                                      uint8_t valid,
                                      uint8_t id,
                                      uint8_t value,
                                      const uint8_t frame[UART_FRAME_LEN],
                                      int status,
                                      int parse_error,
                                      uint64_t seq,
                                      const Config *cfg)
{
    const char *name = dashboard_find_signal_name(cfg, id);

    (void)printf("%s: ", label);
    if (valid == 0u) {
        if ((status != 0) || (parse_error != 0)) {
            (void)printf("no valid frame status=%d", status);
            if (parse_error != 0) {
                (void)printf(" parse_err=%d", parse_error);
            }
            (void)printf("\n");
        } else {
            (void)printf("none\n");
        }
        return;
    }

    (void)printf("seq=%llu id=%3u", (unsigned long long)seq, (unsigned)id);
    if (name != NULL) {
        (void)printf(" (%s)", name);
    }
    (void)printf(" value=%3u frame=%02X %02X %02X %02X %02X status=%d",
                 (unsigned)value,
                 (unsigned)frame[0],
                 (unsigned)frame[1],
                 (unsigned)frame[2],
                 (unsigned)frame[3],
                 (unsigned)frame[4],
                 status);
    if (parse_error != 0) {
        (void)printf(" parse_err=%d", parse_error);
    }
    (void)printf("\n");
}

static void dashboard_print_uart_debug(const Config *cfg)
{
    uart_debug_snapshot_t dbg;

    (void)memset(&dbg, 0, sizeof(dbg));
    uart_get_debug_snapshot(&dbg);

    (void)printf("UART Activity\n");
    (void)printf("-------------\n");
    dashboard_print_uart_line("RX",
                              dbg.rx_valid,
                              dbg.rx_id,
                              dbg.rx_value,
                              dbg.rx_frame,
                              dbg.rx_status,
                              dbg.rx_parse_error,
                              dbg.rx_seq,
                              cfg);
    dashboard_print_uart_line("TX",
                              dbg.tx_valid,
                              dbg.tx_id,
                              dbg.tx_value,
                              dbg.tx_frame,
                              dbg.tx_status,
                              0,
                              dbg.tx_seq,
                              cfg);
    (void)printf("\n");
}

static void dashboard_print_section(const char *title,
                                    const id_entry_t *entries,
                                    size_t count,
                                    const state_snapshot_t *state)
{
    size_t i;
    int name_width = 0;

    if ((title == NULL) || (entries == NULL) || (state == NULL)) {
        return;
    }

    for (i = 0u; i < count; ++i) {
        int name_len;

        if (entries[i].valid == 0u) {
            continue;
        }

        name_len = (int)strlen(entries[i].name);
        if (name_len > name_width) {
            name_width = name_len;
        }
    }

    if (name_width < 4) {
        name_width = 4;
    }

    (void)printf("%s\n", title);
    dashboard_print_separator(name_width);
    (void)printf("| ID | %-*s | Val | Seen  | Src    |\n", name_width, "Name");
    dashboard_print_separator(name_width);

    for (i = 0u; i < count; ++i) {
        const uint8_t id = entries[i].id;

        if (entries[i].valid == 0u) {
            continue;
        }

        (void)printf("| %2u | %-*s | %3u | %-5s | %-6s |\n",
                     (unsigned)id,
                     name_width,
                     entries[i].name,
                     (unsigned)state->value[id],
                     (state->seen[id] != 0u) ? "yes" : "no",
                     dashboard_source_name(state->source[id]));
    }

    dashboard_print_separator(name_width);
    (void)printf("\n");
}

static int dashboard_name_in_list(const char *name, const char *const *names, size_t name_count)
{
    size_t i;

    if ((name == NULL) || (names == NULL)) {
        return 0;
    }

    for (i = 0u; i < name_count; ++i) {
        if ((names[i] != NULL) && (strcmp(name, names[i]) == 0)) {
            return 1;
        }
    }

    return 0;
}

static void dashboard_print_filtered_section(const char *title,
                                             const id_entry_t *entries,
                                             size_t count,
                                             const state_snapshot_t *state,
                                             const char *const *names,
                                             size_t name_count)
{
    id_entry_t filtered[BUTTON_LED_COUNT];
    size_t i;
    size_t filtered_count = 0u;

    if ((entries == NULL) || (state == NULL) || (names == NULL)) {
        return;
    }

    for (i = 0u; i < count; ++i) {
        if ((entries[i].valid == 0u) ||
            (dashboard_name_in_list(entries[i].name, names, name_count) == 0)) {
            continue;
        }

        filtered[filtered_count++] = entries[i];
    }

    dashboard_print_section(title, filtered, filtered_count, state);
}

static void dashboard_snapshot_outputs(const uart_led_rx_ctx_t *ctx, state_snapshot_t *out)
{
    if ((ctx == NULL) || (out == NULL)) {
        return;
    }

    (void)memset(out, 0, sizeof(*out));
    if (pthread_mutex_lock((pthread_mutex_t *)&ctx->lock) != 0) {
        return;
    }

    (void)memcpy(out->seen, ctx->led_seen, sizeof(out->seen));
    (void)memcpy(out->value, ctx->led_values, sizeof(out->value));
    (void)memcpy(out->source, ctx->led_source, sizeof(out->source));
    (void)pthread_mutex_unlock((pthread_mutex_t *)&ctx->lock);
}

static void dashboard_render(const Config *cfg,
                             const state_snapshot_t *inputs,
                             const state_snapshot_t *outputs)
{
    static const char *const k_camera_lrf_buttons[] = {
        "DAY",
        "LOW_LIGHT",
        "THERMAL",
        "LRF"
    };
    static const char *const k_camera_lrf_leds[] = {
        "DAY_LED",
        "LOW_LIGHT_LED",
        "THERMAL_LED",
        "LRF_LED",
        "SW_LRF_LED"
    };

    if ((cfg == NULL) || (inputs == NULL) || (outputs == NULL)) {
        return;
    }

    dashboard_clear_screen();
    (void)printf("UART WCS Camera/LRF Dashboard\n");
    (void)printf("Refresh: full screen redraw\n\n");
    dashboard_print_uart_debug(cfg);

    dashboard_print_filtered_section("Buttons",
                                     cfg->button_ids,
                                     BUTTON_COUNT,
                                     inputs,
                                     k_camera_lrf_buttons,
                                     sizeof(k_camera_lrf_buttons) / sizeof(k_camera_lrf_buttons[0]));
    dashboard_print_filtered_section("Button LEDs",
                                     cfg->button_led_ids,
                                     BUTTON_LED_COUNT,
                                     outputs,
                                     k_camera_lrf_leds,
                                     sizeof(k_camera_lrf_leds) / sizeof(k_camera_lrf_leds[0]));
    (void)fflush(stdout);
}

static int uart_led_parse_single_json(uart_led_rx_ctx_t *ctx, const char *json_str)
{
    char type[32];
    char name[64];
    const char *value_str;
    char *endptr = NULL;
    long parsed;

    if ((ctx == NULL) || (json_str == NULL)) {
        APP_LOG_ERROR("[uart_led_rx] parse_single invalid args");
        return -1;
    }

    if (uart_led_copy_string_value(json_str, "type", type, sizeof(type)) != 0) {
        APP_LOG_WARN("[uart_led_rx] parse_single missing type json=%s", json_str);
        return -1;
    }
    if ((strcmp(type, "button_led") != 0) && (strcmp(type, "button_led_state") != 0)) {
        APP_LOG_INFO("[uart_led_rx] parse_single ignored type=%s", type);
        return -1;
    }
    if (uart_led_copy_string_value(json_str, "name", name, sizeof(name)) != 0) {
        APP_LOG_WARN("[uart_led_rx] parse_single missing name type=%s json=%s", type, json_str);
        return -1;
    }

    value_str = uart_led_find_key_value(json_str, "value");
    if (value_str == NULL) {
        APP_LOG_WARN("[uart_led_rx] parse_single missing value name=%s json=%s", name, json_str);
        return -1;
    }

    parsed = strtol(value_str, &endptr, 10);
    if (endptr == value_str) {
        APP_LOG_WARN("[uart_led_rx] parse_single bad value name=%s raw=%s", name, value_str);
        return -1;
    }

    APP_LOG_INFO("[uart_led_rx] parse_single received type=%s name=%s value=%ld", type, name, parsed);

    return uart_led_apply_value(ctx, name, (parsed != 0L) ? 1u : 0u);
}

static int uart_led_parse_snapshot_section(uart_led_rx_ctx_t *ctx, const char *json_str, const char *section_name)
{
    const char *section_start;
    const char *section_end;
    const char *p;
    int parsed_any = 0;

    if ((ctx == NULL) || (json_str == NULL) || (section_name == NULL)) {
        return -1;
    }

    if (uart_led_find_named_object(json_str, section_name, &section_start, &section_end) != 0) {
        return -1;
    }

    p = section_start + 1;
    while ((p != NULL) && (p < section_end)) {
        const char *name_start;
        const char *name_end;
        const char *entry_obj_start;
        const char *entry_obj_end;
        char name[64];
        uint8_t value = 0u;
        size_t name_len;

        name_start = strchr(p, '"');
        if ((name_start == NULL) || (name_start >= section_end)) {
            break;
        }
        name_end = strchr(name_start + 1, '"');
        if ((name_end == NULL) || (name_end >= section_end)) {
            break;
        }

        name_len = (size_t)(name_end - (name_start + 1));
        if (name_len >= sizeof(name)) {
            name_len = sizeof(name) - 1u;
        }
        (void)memcpy(name, name_start + 1, name_len);
        name[name_len] = '\0';

        entry_obj_start = strchr(name_end, '{');
        if ((entry_obj_start == NULL) || (entry_obj_start >= section_end)) {
            break;
        }

        {
            const char *q;
            int depth = 0;
            entry_obj_end = NULL;
            for (q = entry_obj_start; q <= section_end; ++q) {
                if (*q == '{') {
                    depth++;
                } else if (*q == '}') {
                    depth--;
                    if (depth == 0) {
                        entry_obj_end = q;
                        break;
                    }
                }
            }
        }
        if (entry_obj_end == NULL) {
            break;
        }

        if (uart_led_parse_u8_in_range(entry_obj_start, entry_obj_end, "value", &value) == 0) {
            (void)uart_led_apply_value(ctx, name, value);
            parsed_any = 1;
        }

        p = entry_obj_end + 1;
    }

    return (parsed_any != 0) ? 0 : -1;
}

static int uart_led_parse_snapshot_json(uart_led_rx_ctx_t *ctx, const char *json_str)
{
    char type[32];
    int parsed = 0;

    if ((ctx == NULL) || (json_str == NULL)) {
        APP_LOG_ERROR("[uart_led_rx] parse_snapshot invalid args");
        return -1;
    }

    if (uart_led_copy_string_value(json_str, "type", type, sizeof(type)) != 0) {
        APP_LOG_WARN("[uart_led_rx] parse_snapshot missing type json=%s", json_str);
        return -1;
    }
    if (strcmp(type, "button_led_snapshot") != 0) {
        APP_LOG_INFO("[uart_led_rx] parse_snapshot ignored type=%s", type);
        return -1;
    }

    APP_LOG_INFO("[uart_led_rx] parse_snapshot received");

    if (uart_led_parse_snapshot_section(ctx, json_str, "leds") == 0) {
        parsed = 1;
    }

    if (parsed == 0) {
        APP_LOG_WARN("[uart_led_rx] parse_snapshot no leds section parsed");
    }
    return (parsed != 0) ? 0 : -1;
}

static void *uart_led_rx_thread_main(void *arg)
{
    uart_led_rx_ctx_t *ctx = (uart_led_rx_ctx_t *)arg;

    while ((ctx != NULL) && (ctx->running != 0)) {
        char json_buf[API2_MAX_JSON];
        int rc;

        rc = api2_poll_button_led_json(json_buf, sizeof(json_buf));
        if (rc < 0) {
            APP_LOG_WARN("[uart_led_rx] api2_poll_button_led_json rc=%d", rc);
            platform_sleep_ms(20u);
            continue;
        }
        if (rc == 0) {
            platform_sleep_ms(10u);
            continue;
        }

        APP_LOG_INFO("[uart_led_rx] multicast json=%s", json_buf);

        if (uart_led_parse_snapshot_json(ctx, json_buf) == 0) {
            continue;
        }

        if (uart_led_parse_single_json(ctx, json_buf) != 0) {
            APP_LOG_WARN("[uart_led_rx] packet not executed json=%s", json_buf);
        }
    }

    return NULL;
}

static int uart_led_rx_start(uart_led_rx_ctx_t *ctx, const Config *cfg, uart_t *uart)
{
    if ((ctx == NULL) || (cfg == NULL) || (uart == NULL)) {
        return -1;
    }

    (void)memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = cfg;
    ctx->uart = uart;
    ctx->running = 1;
    if (pthread_mutex_init(&ctx->lock, NULL) != 0) {
        ctx->running = 0;
        return -1;
    }

    if (pthread_create(&ctx->thread, NULL, uart_led_rx_thread_main, ctx) != 0) {
        (void)pthread_mutex_destroy(&ctx->lock);
        ctx->running = 0;
        return -1;
    }

    ctx->started = 1;
    return 0;
}

static void uart_led_rx_stop(uart_led_rx_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    ctx->running = 0;
    if (ctx->started != 0) {
        (void)pthread_join(ctx->thread, NULL);
        ctx->started = 0;
    }
    (void)pthread_mutex_destroy(&ctx->lock);
}

int main(void)
{
    Config uart_cfg;
    api2_cfg_t api2_cfg;
    uart_t uart;
    uart_led_rx_ctx_t led_rx_ctx;
    state_snapshot_t input_state;
    state_snapshot_t output_state;
    uint8_t id = 0u;
    uint8_t value = 0u;
    int api2_open = 0;
    int rc;
    const char *config_path;
    uint64_t last_render_ms = 0u;
    uint64_t last_api2_retry_ms = 0u;

    (void)memset(&uart_cfg, 0, sizeof(uart_cfg));
    (void)memset(&api2_cfg, 0, sizeof(api2_cfg));
    (void)memset(&uart, 0, sizeof(uart));
    (void)memset(&led_rx_ctx, 0, sizeof(led_rx_ctx));
    (void)memset(&input_state, 0, sizeof(input_state));
    (void)memset(&output_state, 0, sizeof(output_state));
    (void)platform_install_signal_handlers(&g_uart_app_running);
    app_log_init("uart_panel_bridge");

    config_path = uart_app_find_config_path();

    rc = config_load(config_path, &uart_cfg);
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] config_load(%s) failed rc=%d", config_path, rc);
        app_log_shutdown();
        return 1;
    }

    rc = uart_log_init(uart_cfg.uart_log_enabled, uart_cfg.uart_log_path);
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] uart_log_init failed path=%s rc=%d", uart_cfg.uart_log_path, rc);
        app_log_shutdown();
        return 1;
    }

    rc = uart_app_load_api2_settings(config_path, &api2_cfg);
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] failed to load multicast settings from %s", config_path);
        uart_log_shutdown();
        app_log_shutdown();
        return 1;
    }

    rc = api2_init(&api2_cfg);
    if (rc != 0) {
        APP_LOG_WARN("[uart_main] api2_init failed rc=%d; continuing without multicast bridge", rc);
    } else {
        api2_open = 1;
    }

    rc = uart_open(&uart, uart_cfg.uart_device, uart_cfg.uart_baud, uart_cfg.uart_read_timeout_ms);
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] uart_open failed device=%s rc=%d", uart_cfg.uart_device, rc);
        uart_log_shutdown();
        api2_shutdown();
        app_log_shutdown();
        return 1;
    }

    rc = button_mcast_init(&uart_cfg, 250u);
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] button_mcast_init failed rc=%d", rc);
        uart_close(&uart);
        uart_log_shutdown();
        api2_shutdown();
        app_log_shutdown();
        return 1;
    }

    rc = button_mcast_start();
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] button_mcast_start failed rc=%d", rc);
        button_mcast_shutdown();
        uart_close(&uart);
        uart_log_shutdown();
        api2_shutdown();
        app_log_shutdown();
        return 1;
    }

    rc = uart_led_rx_start(&led_rx_ctx, &uart_cfg, &uart);
    if (rc != 0) {
        APP_LOG_ERROR("[uart_main] uart_led_rx_start failed rc=%d", rc);
        button_mcast_shutdown();
        uart_close(&uart);
        uart_log_shutdown();
        api2_shutdown();
        app_log_shutdown();
        return 1;
    }

    dashboard_render(&uart_cfg, &input_state, &output_state);

    while (g_uart_app_running != 0) {
        const uint64_t now_ms = platform_monotonic_ms();

        rc = uart_read_and_parse(&uart, &id, &value);
        if (rc == 1) {
            input_state.seen[id] = 1u;
            input_state.value[id] = value;
            input_state.source[id] = DASH_SRC_UART;
            button_mcast_update(id, value);
        } else if (rc < 0) {
            platform_sleep_ms(10u);
        }

        if ((api2_open == 0) &&
            ((last_api2_retry_ms == 0u) || ((now_ms - last_api2_retry_ms) >= 2000u))) {
            rc = api2_init(&api2_cfg);
            last_api2_retry_ms = now_ms;
            if (rc == 0) {
                api2_open = 1;
                APP_LOG_INFO("[uart_main] multicast bridge recovered");
            } else {
                APP_LOG_WARN("[uart_main] api2 retry failed rc=%d", rc);
            }
        }

        if ((last_render_ms == 0u) || ((now_ms - last_render_ms) >= 200u)) {
            dashboard_snapshot_outputs(&led_rx_ctx, &output_state);
            dashboard_render(&uart_cfg, &input_state, &output_state);
            last_render_ms = now_ms;
        }
    }

    uart_led_rx_stop(&led_rx_ctx);
    button_mcast_shutdown();
    uart_close(&uart);
    uart_log_shutdown();
    if (api2_open != 0) {
        api2_shutdown();
    }
    app_log_shutdown();

    return 0;
}
