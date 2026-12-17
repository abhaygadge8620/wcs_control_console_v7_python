#include "decoder.h"

static int axis10(uint8_t byte_lo, uint8_t byte_hi) {
    return ((byte_lo >> 6) & 0x03) | ((int)byte_hi << 2);
}

static int status2(uint8_t value, int shift) {
    return (value >> shift) & 0x03;
}

static int signed_from_magnitude(int mag, int neg_active, int pos_active) {
    if (neg_active && !pos_active) {
        return -mag;
    }
    if (pos_active && !neg_active) {
        return mag;
    }
    return 0;
}

static double clamp_double(double value, double low, double high) {
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static double norm10_signed(int value) {
    return clamp_double((double)value / 1023.0, -1.0, 1.0);
}

static double apply_deadband(double value, double deadband) {
    if (value < 0.0) {
        return (-value < deadband) ? 0.0 : value;
    }
    return (value < deadband) ? 0.0 : value;
}

static void set_axis(axis_state_t *axis, int signed_value, int raw_mag, int invert, double deadband) {
    double normalized = norm10_signed(signed_value);

    if (invert) {
        normalized = -normalized;
        signed_value = -signed_value;
    }

    axis->raw_mag = raw_mag;
    axis->signed_value = signed_value;
    axis->normalized = apply_deadband(normalized, deadband);
}

static void decode_bjm1(joystick_state_t *state, const joystick_config_t *config, const uint8_t *data) {
    int x_left = status2(data[0], 2);
    int x_right = status2(data[0], 4);
    int x_mag = axis10(data[0], data[1]);
    int y_down = status2(data[2], 2);
    int y_up = status2(data[2], 4);
    int y_mag = axis10(data[2], data[3]);

    int x_signed = signed_from_magnitude(x_mag, x_left != 0, x_right != 0);
    int y_signed = signed_from_magnitude(y_mag, y_down != 0, y_up != 0);

    state->buttons[0] = (data[5] & 0x04) ? 1 : 0;
    state->buttons[1] = (data[5] & 0x01) ? 1 : 0;
    state->buttons[2] = (data[6] & 0x40) ? 1 : 0;
    state->buttons[3] = (data[5] & 0x40) ? 1 : 0;
    state->buttons[4] = (data[5] & 0x10) ? 1 : 0;
    state->buttons[5] = (data[7] & 0x10) ? 1 : 0;
    state->buttons[6] = (data[7] & 0x04) ? 1 : 0;
    state->buttons[7] = (data[7] & 0x01) ? 1 : 0;
    state->buttons[8] = 0;
    state->buttons[9] = 0;
    state->buttons[10] = 0;

    state->hats[0].x = ((data[6] & 0x01) ? -1 : 0) + ((data[6] & 0x10) ? 1 : 0);
    state->hats[0].y = ((data[7] & 0x40) ? -1 : 0) + ((data[6] & 0x04) ? 1 : 0);

    if (!config->use_redundant_axes) {
        set_axis(&state->axes[AXIS_X], x_signed, x_mag, config->invert_x, config->deadband);
        set_axis(&state->axes[AXIS_Y], y_signed, y_mag, config->invert_y, config->deadband);
    }
}

static void decode_ejm1(joystick_state_t *state, const joystick_config_t *config, const uint8_t *data) {
    int x_left = status2(data[0], 2);
    int x_right = status2(data[0], 4);
    int x_mag = axis10(data[0], data[1]);
    int y_down = status2(data[2], 2);
    int y_up = status2(data[2], 4);
    int y_mag = axis10(data[2], data[3]);

    int x_signed = signed_from_magnitude(x_mag, x_left != 0, x_right != 0);
    int y_signed = signed_from_magnitude(y_mag, y_down != 0, y_up != 0);

    set_axis(&state->redundant_xy[0], x_signed, x_mag, config->invert_x, config->deadband);
    set_axis(&state->redundant_xy[1], y_signed, y_mag, config->invert_y, config->deadband);

    if (config->use_redundant_axes) {
        state->axes[AXIS_X] = state->redundant_xy[0];
        state->axes[AXIS_Y] = state->redundant_xy[1];
    }
}

static void decode_ejm2(joystick_state_t *state, const joystick_config_t *config, const uint8_t *data) {
    int a_left = status2(data[0], 2);
    int a_right = status2(data[0], 4);
    int a_mag = axis10(data[0], data[1]);
    int b_left = status2(data[2], 2);
    int b_right = status2(data[2], 4);
    int b_mag = axis10(data[2], data[3]);
    int c_left = status2(data[4], 2);
    int c_right = status2(data[4], 4);
    int c_mag = axis10(data[4], data[5]);

    int a_signed = signed_from_magnitude(a_mag, a_left != 0, a_right != 0);
    int b_signed = signed_from_magnitude(b_mag, b_left != 0, b_right != 0);
    int c_signed = signed_from_magnitude(c_mag, c_left != 0, c_right != 0);

    set_axis(&state->axes[AXIS_A], a_signed, a_mag, config->invert_a, config->deadband);
    set_axis(&state->axes[AXIS_B], b_signed, b_mag, config->invert_b, config->deadband);
    set_axis(&state->axes[AXIS_C], c_signed, c_mag, config->invert_c, config->deadband);
}

void decode_can_frame(
    joystick_state_t *state,
    const joystick_config_t *config,
    uint32_t arbitration_id,
    const uint8_t *data,
    size_t data_len,
    double now_seconds
) {
    if (arbitration_id == ID_BJM1 && data_len >= 8u) {
        decode_bjm1(state, config, data);
    } else if (arbitration_id == ID_EJM1 && data_len >= 4u) {
        decode_ejm1(state, config, data);
    } else if (arbitration_id == ID_EJM2 && data_len >= 6u) {
        decode_ejm2(state, config, data);
    } else {
        return;
    }

    state->connected = 1;
    state->last_update_time = now_seconds;
}
