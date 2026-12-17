#include "command_event_log.h"

#include "app_log.h"

#include <pthread.h>
#include <stddef.h>

static pthread_mutex_t g_command_event_log_lock = PTHREAD_MUTEX_INITIALIZER;

int command_event_log_init(void)
{
    return 0;
}

void command_event_log_shutdown(void)
{
    /* Syslog lifecycle is owned by app_log_init/app_log_shutdown. */
}

void command_event_log_write(const char *source, const char *event_name, const char *detail)
{
    if (pthread_mutex_lock(&g_command_event_log_lock) != 0) {
        return;
    }

    APP_LOG_INFO("[command_event] source=%s event=%s%s%s",
                 (source != NULL) ? source : "unknown",
                 (event_name != NULL) ? event_name : "unknown",
                 ((detail != NULL) && (detail[0] != '\0')) ? " detail=" : "",
                 ((detail != NULL) && (detail[0] != '\0')) ? detail : "");

    (void)pthread_mutex_unlock(&g_command_event_log_lock);
}
