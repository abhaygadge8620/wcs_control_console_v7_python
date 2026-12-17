#ifndef EXTERNAL_TRACK_RX_H
#define EXTERNAL_TRACK_RX_H

#include <pthread.h>
#include <stdint.h>

#include "camera_iface.h"

#ifdef __cplusplus
extern "C" {
#endif

int external_track_rx_start(owl_cam_t *cam, pthread_mutex_t *cam_lock, uint8_t *selected_cam_ptr);
void external_track_rx_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* EXTERNAL_TRACK_RX_H */
