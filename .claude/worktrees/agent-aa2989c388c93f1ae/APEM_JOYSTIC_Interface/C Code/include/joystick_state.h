#ifndef JOYSTICK_STATE_H
#define JOYSTICK_STATE_H

#ifdef __cplusplus
extern "C" {
#endif

#define JOYSTICK_AXIS_COUNT 5
#define JOYSTICK_BUTTON_COUNT 11
#define JOYSTICK_HAT_COUNT 1

enum joystick_axis_id {
    AXIS_X = 0,
    AXIS_Y = 1,
    AXIS_A = 2,
    AXIS_B = 3,
    AXIS_C = 4
};

typedef struct axis_state {
    int raw_mag;
    int signed_value;
    double normalized;
} axis_state_t;

typedef struct hat_state {
    int x;
    int y;
} hat_state_t;

typedef struct joystick_state {
    axis_state_t axes[JOYSTICK_AXIS_COUNT];
    int buttons[JOYSTICK_BUTTON_COUNT];
    hat_state_t hats[JOYSTICK_HAT_COUNT];
    axis_state_t redundant_xy[2];
    int connected;
    double last_update_time;
} joystick_state_t;

typedef struct joystick_config {
    int use_redundant_axes;
    int invert_x;
    int invert_y;
    int invert_a;
    int invert_b;
    int invert_c;
    double deadband;
} joystick_config_t;

void joystick_state_init(joystick_state_t *state);
void joystick_state_copy(joystick_state_t *dst, const joystick_state_t *src);
int joystick_state_equals(const joystick_state_t *lhs, const joystick_state_t *rhs);
void joystick_state_apply_disconnect(joystick_state_t *state);

#ifdef __cplusplus
}
#endif

#endif
