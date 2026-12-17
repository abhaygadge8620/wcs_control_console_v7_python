#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "app.h"
#include "gui_app.h"

static void print_usage(const char *program_name) {
    std::printf("Usage: %s [options]\n", program_name);
    std::printf("  --multicast <addr>\n");
    std::printf("  --port <port>\n");
    std::printf("  --backend <socketcan|mock>\n");
    std::printf("  --channel <name>\n");
    std::printf("  --bitrate <bps>\n");
    std::printf("  --poll-timeout-ms <ms>\n");
    std::printf("  --heartbeat-ms <ms>\n");
    std::printf("  --disconnect-ms <ms>\n");
    std::printf("  --loop-sleep-ms <ms>\n");
    std::printf("  --gui-refresh-ms <ms>\n");
    std::printf("  --use-redundant-axes\n");
    std::printf("  --invert-x --invert-y --invert-a --invert-b --invert-c\n");
    std::printf("  --deadband <value>\n");
    std::printf("  --gui\n");
    std::printf("  --help\n");
}

static int require_value(int argc, char **argv, int *index, const char **value) {
    if ((*index + 1) >= argc) {
        return -1;
    }
    *value = argv[++(*index)];
    return 0;
}

int main(int argc, char **argv) {
    app_context_t app;
    int i;
    int gui_enabled = 0;

    std::memset(&app, 0, sizeof(app));
    app.config.multicast_addr = "239.255.2.2";
    app.config.port = 50101;
#ifdef _WIN32
    app.config.backend_name = "mock";
#else
    app.config.backend_name = "socketcan";
#endif
    app.config.channel = "can0";
    app.config.bitrate = 250000;
    app.config.poll_timeout_seconds = 0.02;
    app.config.heartbeat_interval_seconds = 1.0;
    app.config.disconnect_timeout_seconds = 5.0;
    app.config.loop_sleep_ms = 10;
    app.config.gui_refresh_ms = 50;

    for (i = 1; i < argc; ++i) {
        const char *value = 0;

        if (std::strcmp(argv[i], "--multicast") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.multicast_addr = value;
        } else if (std::strcmp(argv[i], "--port") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.port = std::atoi(value);
        } else if (std::strcmp(argv[i], "--backend") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.backend_name = value;
        } else if (std::strcmp(argv[i], "--channel") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.channel = value;
        } else if (std::strcmp(argv[i], "--bitrate") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.bitrate = std::atoi(value);
        } else if (std::strcmp(argv[i], "--poll-timeout-ms") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.poll_timeout_seconds = std::atof(value) / 1000.0;
        } else if (std::strcmp(argv[i], "--heartbeat-ms") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.heartbeat_interval_seconds = std::atof(value) / 1000.0;
        } else if (std::strcmp(argv[i], "--disconnect-ms") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.disconnect_timeout_seconds = std::atof(value) / 1000.0;
        } else if (std::strcmp(argv[i], "--loop-sleep-ms") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.loop_sleep_ms = std::atoi(value);
        } else if (std::strcmp(argv[i], "--gui-refresh-ms") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.gui_refresh_ms = std::atoi(value);
        } else if (std::strcmp(argv[i], "--deadband") == 0) {
            if (require_value(argc, argv, &i, &value) != 0) {
                return 1;
            }
            app.config.joystick.deadband = std::atof(value);
        } else if (std::strcmp(argv[i], "--use-redundant-axes") == 0) {
            app.config.joystick.use_redundant_axes = 1;
        } else if (std::strcmp(argv[i], "--invert-x") == 0) {
            app.config.joystick.invert_x = 1;
        } else if (std::strcmp(argv[i], "--invert-y") == 0) {
            app.config.joystick.invert_y = 1;
        } else if (std::strcmp(argv[i], "--invert-a") == 0) {
            app.config.joystick.invert_a = 1;
        } else if (std::strcmp(argv[i], "--invert-b") == 0) {
            app.config.joystick.invert_b = 1;
        } else if (std::strcmp(argv[i], "--invert-c") == 0) {
            app.config.joystick.invert_c = 1;
        } else if (std::strcmp(argv[i], "--gui") == 0) {
            gui_enabled = 1;
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    if (gui_enabled) {
        return run_gui_app(argc, argv, &app.config);
    }

    return app_run(&app);
}
