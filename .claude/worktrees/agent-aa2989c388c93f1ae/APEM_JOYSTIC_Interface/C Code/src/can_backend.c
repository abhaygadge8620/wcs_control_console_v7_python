#include "can_backend.h"
#include "platform.h"

#include <stdio.h>
#include <string.h>
#include <limits.h>

/* Magic number constants */
#define MOCK_PHASE_MODULO 3
#define MAGNITUDE_MAX_VALUE 1024
#define MAGNITUDE_DIVISOR 73
#define MAGNITUDE_OFFSET_1 200
#define MAGNITUDE_OFFSET_2 400
#define BITSHIFT_6 6
#define BITSHIFT_2 2
#define BITMASK_2BIT 0x03U
#define FLAG_VALUE_0x10 0x10U
#define FLAG_VALUE_0x04 0x04U
#define FLAG_VALUE_0x14 0x14U
#define MOCK_CAN_ID_0 0x0CFDD610U
#define MOCK_CAN_ID_1 0x0CFDD710U
#define MOCK_CAN_ID_2 0x0CFDD910U
#define CAN_FRAME_SIZE_0 8U
#define CAN_FRAME_SIZE_1 4U
#define CAN_FRAME_SIZE_2 6U
#define TIMEOUT_PRECISION_FACTOR 1000000.0
#define DATA_ARRAY_SIZE 8U

#ifdef __linux__
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

typedef struct socketcan_impl {
    int fd;
} socketcan_impl_t;

static int socketcan_open(can_backend_t *backend) {
    struct sockaddr_can addr;
    socketcan_impl_t *impl = (socketcan_impl_t *)backend->impl;
    unsigned int if_index;

    if (impl->fd >= 0) {
        return 0;
    }

    impl->fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (impl->fd < 0) {
        return -1;
    }

    if_index = if_nametoindex(backend->channel);
    if (if_index == 0U) {
        close(impl->fd);
        impl->fd = -1;
        return -1;
    }

    if (if_index > (unsigned int)INT_MAX) {
        close(impl->fd);
        impl->fd = -1;
        return -1;
    }

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = (int)if_index;

    if (bind(impl->fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(impl->fd);
        impl->fd = -1;
        return -1;
    }

    backend->connected = 1;
    return 0;
}

static void socketcan_close(can_backend_t *backend) {
    socketcan_impl_t *impl = (socketcan_impl_t *)backend->impl;
    if ((impl != NULL) && (impl->fd >= 0)) {
        close(impl->fd);
        impl->fd = -1;
    }
    backend->connected = 0;
}

static int socketcan_recv_frame(can_backend_t *backend, can_frame_data_t *frame, double timeout_seconds) {
    socketcan_impl_t *impl = (socketcan_impl_t *)backend->impl;
    fd_set readfds;
    struct timeval tv;
    struct can_frame raw_frame;
    int rv;

    if ((impl == NULL) || (impl->fd < 0)) {
        return -1;
    }

    FD_ZERO(&readfds);
    FD_SET(impl->fd, &readfds);
    tv.tv_sec = (long)timeout_seconds;
    tv.tv_usec = (long)((timeout_seconds - (double)tv.tv_sec) * TIMEOUT_PRECISION_FACTOR);

    rv = select(impl->fd + 1, &readfds, 0, 0, &tv);
    if (rv == 0) {
        return 0;
    }
    if (rv < 0) {
        backend->connected = 0;
        return -1;
    }

    ssize_t read_result = read(impl->fd, &raw_frame, sizeof(raw_frame));
    if (read_result < 0) {
        backend->connected = 0;
        return -1;
    }
    if ((size_t)read_result < sizeof(raw_frame)) {
        return 0;
    }
    rv = (int)read_result;

    frame->arbitration_id = raw_frame.can_id & CAN_EFF_MASK;
    frame->is_extended_id = (raw_frame.can_id & CAN_EFF_FLAG) != 0;
    frame->data_len = (raw_frame.can_dlc > 8) ? 8u : (size_t)raw_frame.can_dlc;
    memcpy(frame->data, raw_frame.data, frame->data_len);
    return 1;
}

static int socketcan_is_connected(const can_backend_t *backend) {
    if (backend == NULL) {
        return 0;
    }
    return backend->connected;
}

static socketcan_impl_t g_socketcan_impl = {-1};
static const can_backend_vtable_t SOCKETCAN_VTABLE = {
    socketcan_open,
    socketcan_close,
    socketcan_recv_frame,
    socketcan_is_connected
};
#endif

typedef struct mock_impl {
    double last_emit;
    int sequence;
} mock_impl_t;

static int mock_open(can_backend_t *backend) {
    mock_impl_t *impl = (mock_impl_t *)backend->impl;
    impl->last_emit = 0.0;
    impl->sequence = 0;
    backend->connected = 1;
    return 0;
}

static void mock_close(can_backend_t *backend) {
    backend->connected = 0;
}

static int mock_recv_frame(can_backend_t *backend, can_frame_data_t *frame, double timeout_seconds) {
    mock_impl_t *impl = (mock_impl_t *)backend->impl;
    double now = platform_now_seconds();
    int mag;
    int phase;

    if ((now - impl->last_emit) < timeout_seconds) {
        return 0;
    }

    impl->last_emit = now;
    phase = impl->sequence % MOCK_PHASE_MODULO;
    impl->sequence++;
    mag = (impl->sequence * MAGNITUDE_DIVISOR) % MAGNITUDE_MAX_VALUE;

    memset(frame, 0, sizeof(*frame));
    frame->is_extended_id = 1;

    if (phase == 0) {
        frame->arbitration_id = MOCK_CAN_ID_0;
        frame->data_len = CAN_FRAME_SIZE_0;
        frame->data[0] = (uint8_t)((mag & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x10;
        frame->data[1] = (uint8_t)(mag >> BITSHIFT_2);
        frame->data[2] = (uint8_t)((((MAGNITUDE_MAX_VALUE - 1U) - (unsigned int)mag) & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x04;
        frame->data[3] = (uint8_t)(((MAGNITUDE_MAX_VALUE - 1U) - (unsigned int)mag) >> BITSHIFT_2);
        frame->data[4] = 0x00U;
        frame->data[5] = (impl->sequence & 1) ? FLAG_VALUE_0x04 : 0x00U;
        frame->data[6] = (impl->sequence & 2) ? FLAG_VALUE_0x14 : 0x00U;
        frame->data[7] = (impl->sequence & 4) ? FLAG_VALUE_0x10 : 0x00U;
    } else if (phase == 1) {
        frame->arbitration_id = MOCK_CAN_ID_1;
        frame->data_len = CAN_FRAME_SIZE_1;
        frame->data[0] = (uint8_t)((mag & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x10;
        frame->data[1] = (uint8_t)(mag >> BITSHIFT_2);
        frame->data[2] = (uint8_t)(((mag / 2) & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x10;
        frame->data[3] = (uint8_t)((mag / 2) >> BITSHIFT_2);
        frame->data[4] = 0x00U;
        frame->data[5] = 0x00U;
        frame->data[6] = 0x00U;
        frame->data[7] = 0x00U;
    } else {
        unsigned int mag_offset_1 = ((unsigned int)mag + MAGNITUDE_OFFSET_1) % MAGNITUDE_MAX_VALUE;
        unsigned int mag_offset_2 = ((unsigned int)mag + MAGNITUDE_OFFSET_2) % MAGNITUDE_MAX_VALUE;
        frame->arbitration_id = MOCK_CAN_ID_2;
        frame->data_len = CAN_FRAME_SIZE_2;
        frame->data[0] = (uint8_t)((mag & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x10;
        frame->data[1] = (uint8_t)(mag >> BITSHIFT_2);
        frame->data[2] = (uint8_t)((mag_offset_1 & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x10;
        frame->data[3] = (uint8_t)(mag_offset_1 >> BITSHIFT_2);
        frame->data[4] = (uint8_t)((mag_offset_2 & BITMASK_2BIT) << BITSHIFT_6) | FLAG_VALUE_0x10;
        frame->data[5] = (uint8_t)(mag_offset_2 >> BITSHIFT_2);
        frame->data[6] = 0x00U;
        frame->data[7] = 0x00U;
    }

    return 1;
}

static int mock_is_connected(const can_backend_t *backend) {
    if (backend == NULL) {
        return 0;
    }
    return backend->connected;
}

static mock_impl_t g_mock_impl;
static const can_backend_vtable_t MOCK_VTABLE = {
    mock_open,
    mock_close,
    mock_recv_frame,
    mock_is_connected
};

int can_backend_init(can_backend_t *backend, const char *backend_name, const char *channel, int bitrate) {
    if ((backend == NULL) || (backend_name == NULL)) {
        return -1;
    }
    memset(backend, 0, sizeof(*backend));
    backend->backend_name = backend_name;
    backend->channel = channel;
    backend->bitrate = bitrate;

#ifdef __linux__
    if (strcmp(backend_name, "socketcan") == 0) {
        backend->vtable = &SOCKETCAN_VTABLE;
        backend->impl = &g_socketcan_impl;
        return 0;
    }
#endif

    if (strcmp(backend_name, "mock") == 0) {
        backend->vtable = &MOCK_VTABLE;
        backend->impl = &g_mock_impl;
        return 0;
    }

    fprintf(stderr, "Unsupported backend: %s\n", backend_name);
    return -1;
}

int can_backend_open(can_backend_t *backend) {
    if ((backend == NULL) || (backend->vtable == NULL) || (backend->vtable->open == NULL)) {
        return -1;
    }
    return backend->vtable->open(backend);
}

void can_backend_shutdown(can_backend_t *backend) {
    if ((backend != NULL) && (backend->vtable != NULL) && (backend->vtable->close != NULL)) {
        backend->vtable->close(backend);
    }
}

int can_backend_recv_frame(can_backend_t *backend, can_frame_data_t *frame, double timeout_seconds) {
    if ((backend == NULL) || (backend->vtable == NULL)) {
        return -1;
    }

    if (!backend->connected && backend->vtable->open(backend) != 0) {
        return -1;
    }

    return backend->vtable->recv_frame(backend, frame, timeout_seconds);
}

int can_backend_is_connected(const can_backend_t *backend) {
    if ((backend == NULL) || (backend->vtable == NULL) || (backend->vtable->is_connected == NULL)) {
        return 0;
    }
    return backend->vtable->is_connected(backend);
}
