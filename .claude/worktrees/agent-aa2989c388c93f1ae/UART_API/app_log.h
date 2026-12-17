#ifndef APP_LOG_H
#define APP_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

void app_log_init(const char *ident);
void app_log_shutdown(void);
void app_log_info(const char *fmt, ...);
void app_log_warn(const char *fmt, ...);
void app_log_error(const char *fmt, ...);

#define APP_LOG_INFO(...) app_log_info(__VA_ARGS__)
#define APP_LOG_WARN(...) app_log_warn(__VA_ARGS__)
#define APP_LOG_ERROR(...) app_log_error(__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* APP_LOG_H */
