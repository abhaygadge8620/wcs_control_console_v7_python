#ifndef COMMAND_EVENT_LOG_H
#define COMMAND_EVENT_LOG_H

int command_event_log_init(void);
void command_event_log_shutdown(void);
void command_event_log_write(const char *source, const char *event_name, const char *detail);

#endif /* COMMAND_EVENT_LOG_H */
