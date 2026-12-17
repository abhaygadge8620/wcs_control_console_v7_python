#ifndef APP_H
#define APP_H

#include "can_backend.h"
#include "joystick_state.h"
#include "multicast.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct app_config {
    const char *multicast_addr;
    int port;
    const char *backend_name;
    const char *channel;
    int bitrate;
    double poll_timeout_seconds;
    double heartbeat_interval_seconds;
    double disconnect_timeout_seconds;
    int loop_sleep_ms;
    int gui_refresh_ms;
    joystick_config_t joystick;
} app_config_t;

typedef struct app_context {
    app_config_t config;
    joystick_state_t state;
    joystick_state_t last_state;
    multicast_sender_t sender;
    can_backend_t backend;
    double heartbeat_timer;
} app_context_t;

int app_run(app_context_t *app);

#ifdef __cplusplus
}
#endif

#endif
