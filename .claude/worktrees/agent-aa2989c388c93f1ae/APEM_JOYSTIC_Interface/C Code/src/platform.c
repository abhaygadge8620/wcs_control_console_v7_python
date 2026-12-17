#include "platform.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/select.h>
#include <sys/time.h>
#endif

double platform_now_seconds(void) {
#ifdef _WIN32
    static LARGE_INTEGER frequency;
    LARGE_INTEGER counter;

    if (frequency.QuadPart == 0) {
        QueryPerformanceFrequency(&frequency);
    }

    QueryPerformanceCounter(&counter);
    return (double)counter.QuadPart / (double)frequency.QuadPart;
#else
    struct timeval tv;
    gettimeofday(&tv, 0);
    return (double)tv.tv_sec + ((double)tv.tv_usec / 1000000.0);
#endif
}

void platform_sleep_ms(uint32_t milliseconds) {
#ifdef _WIN32
    SLEEP_MS(milliseconds);
#else
    struct timeval tv;
    tv.tv_sec = (long)(milliseconds / 1000u);
    tv.tv_usec = (long)((milliseconds % 1000u) * 1000u);
    select(0, 0, 0, 0, &tv);
#endif
}

int platform_network_init(void) {
#ifdef _WIN32
    WSADATA wsa_data;
    return (WSAStartup(MAKEWORD(2, 2), &wsa_data) == 0) ? 0 : -1;
#else
    return 0;
#endif
}

void platform_network_cleanup(void) {
#ifdef _WIN32
    WSACleanup();
#endif
}
