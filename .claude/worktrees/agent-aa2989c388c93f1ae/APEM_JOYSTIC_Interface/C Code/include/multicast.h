#ifndef MULTICAST_H
#define MULTICAST_H

#include "joystick_state.h"
#include "platform.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct multicast_sender {
    socket_handle_t socket_fd;
    char multicast_addr[64];
    int port;
} multicast_sender_t;

int multicast_sender_init(multicast_sender_t *sender, const char *multicast_addr, int port);
void multicast_sender_close(multicast_sender_t *sender);
int multicast_sender_send_state(multicast_sender_t *sender, const joystick_state_t *state, double heartbeat);

#ifdef __cplusplus
}
#endif

#endif
