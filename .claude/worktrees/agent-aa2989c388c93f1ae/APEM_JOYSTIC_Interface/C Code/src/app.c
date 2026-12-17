#include "app.h"

#include <signal.h>
#include <stdio.h>
#include <string.h>

#include "decoder.h"
#include "platform.h"

static volatile sig_atomic_t g_should_stop = 0;

static void handle_signal(int sig) {
    (void)sig;
    g_should_stop = 1;
}

static void install_signal_handlers(void) {
    signal(SIGINT, handle_signal);
#ifndef _WIN32
    signal(SIGTERM, handle_signal);
#endif
}

int app_run(app_context_t *app) {
    can_frame_data_t frame;
    double now;

    joystick_state_init(&app->state);
    joystick_state_init(&app->last_state);

    if (platform_network_init() != 0) {
        fprintf(stderr, "Failed to initialize networking\n");
        return 1;
    }

    if (multicast_sender_init(&app->sender, app->config.multicast_addr, app->config.port) != 0) {
        fprintf(stderr, "Failed to initialize multicast sender\n");
        platform_network_cleanup();
        return 1;
    }

    if (can_backend_init(&app->backend, app->config.backend_name, app->config.channel, app->config.bitrate) != 0) {
        fprintf(stderr, "Failed to initialize CAN backend\n");
        multicast_sender_close(&app->sender);
        platform_network_cleanup();
        return 1;
    }

    if (can_backend_open(&app->backend) != 0) {
        fprintf(
            stderr,
            "Failed to open CAN backend '%s' on interface '%s'. Check that the interface exists and is up.\n",
            app->config.backend_name,
            app->config.channel
        );
        can_backend_shutdown(&app->backend);
        multicast_sender_close(&app->sender);
        platform_network_cleanup();
        return 1;
    }

    install_signal_handlers();
    app->heartbeat_timer = platform_now_seconds();

    printf(
        "Starting joystick interface: backend=%s channel=%s multicast=%s:%d\n",
        app->config.backend_name,
        app->config.channel,
        app->config.multicast_addr,
        app->config.port
    );

    while (!g_should_stop) {
        now = platform_now_seconds();

        memset(&frame, 0, sizeof(frame));
        if ((can_backend_recv_frame(&app->backend, &frame, app->config.poll_timeout_seconds) > 0) && (frame.is_extended_id)) {
            decode_can_frame(
                &app->state,
                &app->config.joystick,
                frame.arbitration_id,
                frame.data,
                frame.data_len,
                now
            );
        }

        now = platform_now_seconds();
        if (!can_backend_is_connected(&app->backend) &&
            app->state.connected &&
            (now - app->state.last_update_time) >= app->config.disconnect_timeout_seconds) {
            joystick_state_apply_disconnect(&app->state);
        }

        if (!joystick_state_equals(&app->state, &app->last_state) ||
            (now - app->heartbeat_timer) >= app->config.heartbeat_interval_seconds) {
            if (multicast_sender_send_state(&app->sender, &app->state, now) == 0) {
                joystick_state_copy(&app->last_state, &app->state);
                app->heartbeat_timer = now;
            }
        }

        platform_sleep_ms((uint32_t)app->config.loop_sleep_ms);
    }

    can_backend_shutdown(&app->backend);
    multicast_sender_close(&app->sender);
    platform_network_cleanup();
    return 0;
}
