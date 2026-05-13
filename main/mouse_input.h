#ifndef MOUSE_INPUT_H
#define MOUSE_INPUT_H

#include "Accelerometer.h"
#include <stdint.h>

typedef struct {
    uint16_t x;
    uint16_t y;
} mouse_abs_pos_t;

void mouse_input_get_position(const accel_data_t *accel, mouse_abs_pos_t *out);

#endif
