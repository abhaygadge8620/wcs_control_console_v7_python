#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif

#include "app_log.h"

#include <stdarg.h>
#include <stdio.h>
#include <syslog.h>

static int g_app_log_open = 0;

void app_log_init(const char *ident)
{
    if (g_app_log_open != 0) {
        closelog();
    }

    openlog((ident != 0) ? ident : "owl_md860_mcast", LOG_CONS | LOG_PID, LOG_DAEMON);
    g_app_log_open = 1;
}

void app_log_shutdown(void)
{
    if (g_app_log_open != 0) {
        closelog();
        g_app_log_open = 0;
    }
}

static const char *app_log_level_name(int priority)
{
    switch (priority) {
    case LOG_ERR:
        return "ERROR";
    case LOG_WARNING:
        return "WARN";
    default:
        return "INFO";
    }
}

static void app_log_vmessage(int priority, const char *fmt, va_list ap)
{
    char message[1024];

    if (g_app_log_open == 0) {
        app_log_init("owl_md860_mcast");
    }

    (void)vsnprintf(message, sizeof(message), fmt, ap);
    syslog(priority, "[%s] %s", app_log_level_name(priority), message);
}

void app_log_info(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    app_log_vmessage(LOG_INFO, fmt, ap);
    va_end(ap);
}

void app_log_warn(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    app_log_vmessage(LOG_WARNING, fmt, ap);
    va_end(ap);
}

void app_log_error(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    app_log_vmessage(LOG_ERR, fmt, ap);
    va_end(ap);
}
