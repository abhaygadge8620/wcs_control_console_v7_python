#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
typedef SOCKET socket_handle_t;
#define CLOSE_SOCKET closesocket
#define SLEEP_MS(ms) Sleep((DWORD)(ms))
#else
#include <time.h>
#include <unistd.h>
typedef int socket_handle_t;
#define INVALID_SOCKET (-1)
#define SOCKET_ERROR (-1)
#define CLOSE_SOCKET close
#endif

#ifdef __cplusplus
extern "C" {
#endif

double platform_now_seconds(void);
void platform_sleep_ms(uint32_t milliseconds);
int platform_network_init(void);
void platform_network_cleanup(void);

#ifdef __cplusplus
}
#endif

#endif
