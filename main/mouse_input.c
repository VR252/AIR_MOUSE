#include "mouse_input.h"
#include <stdint.h>

// Axis mapping: tilt left/right → X, tilt forward/back → Y
// Sensor measures ±1g across the full tilt range at ±2g config

#define HID_ABS_MAX     32767   // INT16_MAX — matches HID report descriptor logical max

static float clamp_f(float v, float min, float max)
{
    if (v < min) return min;
    if (v > max) return max;
    return v;
}

void mouse_input_get_position(const accel_data_t *accel, mouse_abs_pos_t *out)
{
    float x = clamp_f(accel->ax, -1.0f, 1.0f);
    float y = clamp_f(accel->ay, -1.0f, 1.0f);

    // Map -1..1 g to 0..HID_ABS_MAX
    out->x = (uint16_t)(((x + 1.0f) / 2.0f) * HID_ABS_MAX);
    out->y = (uint16_t)(((y + 1.0f) / 2.0f) * HID_ABS_MAX);
}
