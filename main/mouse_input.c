#include "mouse_input.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

// Complementary filter: trust gyro 98%, correct drift with accel 2% each tick
#define ALPHA           0.98f
#define DT              0.020f      // must match MOUSE_POLL_INTERVAL_MS in main.c

// ±POINTING_RANGE degrees maps to the full 0..HID_ABS_MAX cursor range
#define POINTING_RANGE  30.0f
#define HID_ABS_MAX     32767

static float s_pitch     = 0.0f;
static float s_roll      = 0.0f;
static bool  s_init_done = false;

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void mouse_input_get_position(const accel_data_t *accel, mouse_abs_pos_t *out)
{
    // Gravity-based tilt angles from accelerometer (degrees)
    float roll_accel  = atan2f(accel->ay, accel->az) * (180.0f / (float)M_PI);
    float pitch_accel = atan2f(-accel->ax,
                               sqrtf(accel->ay * accel->ay + accel->az * accel->az))
                        * (180.0f / (float)M_PI);

    if (!s_init_done) {
        // Seed filter from accel so the cursor doesn't jump on first frame
        s_roll     = roll_accel;
        s_pitch    = pitch_accel;
        s_init_done = true;
    } else {
        // Integrate gyro, then correct long-term drift with accel angle
        s_roll  = ALPHA * (s_roll  + accel->gx * DT) + (1.0f - ALPHA) * roll_accel;
        s_pitch = ALPHA * (s_pitch + accel->gy * DT) + (1.0f - ALPHA) * pitch_accel;
    }

    // Chip is rotated 90° relative to expected: swap angles and negate pitch to align axes
    float nx = clamp_f((-s_pitch + POINTING_RANGE) / (2.0f * POINTING_RANGE), 0.0f, 1.0f);
    float ny = clamp_f(( s_roll  + POINTING_RANGE) / (2.0f * POINTING_RANGE), 0.0f, 1.0f);

    out->x = (uint16_t)(nx * HID_ABS_MAX);
    out->y = (uint16_t)(ny * HID_ABS_MAX);
}
