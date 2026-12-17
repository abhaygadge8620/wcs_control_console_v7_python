#ifndef DECODER_H
#define DECODER_H

#include <stddef.h>
#include <stdint.h>

#include "joystick_state.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ID_BJM1 0x0CFDD610u
#define ID_EJM1 0x0CFDD710u
#define ID_EJM2 0x0CFDD910u

void decode_can_frame(
    joystick_state_t *state,
    const joystick_config_t *config,
    uint32_t arbitration_id,
    const uint8_t *data,
    size_t data_len,
    double now_seconds
);

#ifdef __cplusplus
}
#endif

#endif
