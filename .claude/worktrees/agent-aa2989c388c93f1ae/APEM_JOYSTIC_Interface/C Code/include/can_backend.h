#ifndef CAN_BACKEND_H
#define CAN_BACKEND_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct can_frame_data {
    uint32_t arbitration_id;
    uint8_t data[8];
    size_t data_len;
    int is_extended_id;
} can_frame_data_t;

typedef struct can_backend can_backend_t;

typedef struct can_backend_vtable {
    int (*open)(can_backend_t *backend);
    void (*close)(can_backend_t *backend);
    int (*recv_frame)(can_backend_t *backend, can_frame_data_t *frame, double timeout_seconds);
    int (*is_connected)(const can_backend_t *backend);
} can_backend_vtable_t;

struct can_backend {
    const can_backend_vtable_t *vtable;
    const char *backend_name;
    const char *channel;
    int bitrate;
    int connected;
    void *impl;
};

int can_backend_init(can_backend_t *backend, const char *backend_name, const char *channel, int bitrate);
int can_backend_open(can_backend_t *backend);
void can_backend_shutdown(can_backend_t *backend);
int can_backend_recv_frame(can_backend_t *backend, can_frame_data_t *frame, double timeout_seconds);
int can_backend_is_connected(const can_backend_t *backend);

#ifdef __cplusplus
}
#endif

#endif
