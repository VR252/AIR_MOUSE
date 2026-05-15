#include "mouse_input.h"
#include "mahony.h"
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

#define DT              0.020f   // must match MOUSE_POLL_INTERVAL_MS in main.c
#define CALIB_SAMPLES   50       // 50 * 20 ms = 1 second convergence window

// ±FOV_DEG degrees of rotation maps to the full cursor range.
// Decrease for a narrow/sensitive window (close monitor); increase for a wide sweep.
#define FOV_DEG         20.0f

// Rotations smaller than this (in degrees) are treated as noise and held at zero.
#define DEAD_ZONE_DEG   0.5f

#define HID_ABS_MAX     32767
#define DEG_TO_RAD      ((float)M_PI / 180.0f)

static mahony_t s_filter;
static int      s_sample_count;

// Stored as conjugate (= inverse for unit quaternion) so multiplication is cheaper
static float s_qref0, s_qref1, s_qref2, s_qref3;

static float s_gbias_x, s_gbias_y, s_gbias_z;
static float s_gyro_sum_x, s_gyro_sum_y, s_gyro_sum_z;

static float clamp_f(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void mouse_input_init(void)
{
    mahony_init(&s_filter);
    s_sample_count = 0;
    s_gbias_x = 0.0f; s_gbias_y = 0.0f; s_gbias_z = 0.0f;
    s_gyro_sum_x = 0.0f; s_gyro_sum_y = 0.0f; s_gyro_sum_z = 0.0f;
}

/**
 * Feed one sensor sample. Returns true (and fills *out) once the 1-second
 * calibration window is complete; returns false while still warming up.
 * @param accel_data_t imu data
 * @param out updated mouse position struct
 * @returns true - success false - failure
 */
bool mouse_input_update(const accel_data_t *accel, mouse_abs_pos_t *out)
{
    s_gyro_sum_x += accel->gx;
    s_gyro_sum_y += accel->gy;
    s_gyro_sum_z += accel->gz;

    mahony_update(&s_filter,
                  (-accel->gx - s_gbias_x) * DEG_TO_RAD,
                  (accel->gy  - s_gbias_y) * DEG_TO_RAD,
                  (accel->gz  - s_gbias_z) * DEG_TO_RAD,
                  accel->ax, -accel->ay, accel->az,
                  DT);

    s_sample_count++;

    if (s_sample_count == CALIB_SAMPLES) {
        s_gbias_x = s_gyro_sum_x / CALIB_SAMPLES;
        s_gbias_y = s_gyro_sum_y / CALIB_SAMPLES;
        s_gbias_z = s_gyro_sum_z / CALIB_SAMPLES;

        // Latch the conjugate of the current orientation as the pointing reference.
        // Hold the remote at the screen centre during this boot window.
        s_qref0 =  s_filter.q0;
        s_qref1 = -s_filter.q1;
        s_qref2 = -s_filter.q2;
        s_qref3 = -s_filter.q3;
    }

    if (s_sample_count < CALIB_SAMPLES) {
        return false;
    }

    // Delta quaternion: rotation from reference to current orientation
    // q_rel = q_ref_inv ⊗ q_current
    float cq0 = s_filter.q0, cq1 = s_filter.q1,
          cq2 = s_filter.q2, cq3 = s_filter.q3;

    float dq0 = s_qref0*cq0 - s_qref1*cq1 - s_qref2*cq2 - s_qref3*cq3;
    float dq1 = s_qref0*cq1 + s_qref1*cq0 + s_qref2*cq3 - s_qref3*cq2;
    float dq2 = s_qref0*cq2 - s_qref1*cq3 + s_qref2*cq0 + s_qref3*cq1;
    float dq3 = s_qref0*cq3 + s_qref1*cq2 - s_qref2*cq1 + s_qref3*cq0;

    // ZYX Euler decomposition of the delta quaternion.
    // yaw  = rotation around world Z (vertical) → left/right pan  → cursor X
    // roll = rotation around world X (chip X axis) → up/down angle → cursor Y
    // pitch (around world Y = chip barrel axis) is the spin we deliberately ignore
    float yaw  = atan2f(2.0f*(dq0*dq3 + dq1*dq2),
                        1.0f - 2.0f*(dq2*dq2 + dq3*dq3));
    float roll = atan2f(2.0f*(dq2*dq3 + dq0*dq1),
                        1.0f - 2.0f*(dq1*dq1 + dq2*dq2));

    if (fabsf(yaw)  < DEAD_ZONE_DEG * DEG_TO_RAD) yaw  = 0.0f;
    if (fabsf(roll) < DEAD_ZONE_DEG * DEG_TO_RAD) roll = 0.0f;

    float fov_rad = FOV_DEG * DEG_TO_RAD;
    float nx = clamp_f((-yaw  / fov_rad) * 0.5f + 0.5f, 0.0f, 1.0f);
    float ny = clamp_f(( roll / fov_rad) * 0.5f + 0.5f, 0.0f, 1.0f);

    out->x = (uint16_t)(nx * HID_ABS_MAX);
    out->y = (uint16_t)(ny * HID_ABS_MAX);
    return true;
}
