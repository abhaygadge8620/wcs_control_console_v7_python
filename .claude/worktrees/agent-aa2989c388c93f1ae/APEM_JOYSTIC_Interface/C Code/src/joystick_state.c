#include "joystick_state.h"

#include <math.h>
#include <string.h>

void joystick_state_init(joystick_state_t *state) {
    memset(state, 0, sizeof(*state));
}

void joystick_state_copy(joystick_state_t *dst, const joystick_state_t *src) {
    memcpy(dst, src, sizeof(*dst));
}

static int axis_state_equals(const axis_state_t *lhs, const axis_state_t *rhs) {
    return lhs->raw_mag == rhs->raw_mag &&
           lhs->signed_value == rhs->signed_value &&
           fabs(lhs->normalized - rhs->normalized) < 1e-9;
}

int joystick_state_equals(const joystick_state_t *lhs, const joystick_state_t *rhs) {
    int i;

    if (lhs->connected != rhs->connected) {
        return 0;
    }

    for (i = 0; i < JOYSTICK_AXIS_COUNT; ++i) {
        if (!axis_state_equals(&lhs->axes[i], &rhs->axes[i])) {
            return 0;
        }
    }

    for (i = 0; i < JOYSTICK_BUTTON_COUNT; ++i) {
        if (lhs->buttons[i] != rhs->buttons[i]) {
            return 0;
        }
    }

    for (i = 0; i < JOYSTICK_HAT_COUNT; ++i) {
        if (lhs->hats[i].x != rhs->hats[i].x || lhs->hats[i].y != rhs->hats[i].y) {
            return 0;
        }
    }

    return 1;
}

void joystick_state_apply_disconnect(joystick_state_t *state) {
    state->connected = 0;
}
