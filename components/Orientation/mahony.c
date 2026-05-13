#include "mahony.h"
#include <math.h>

// Kp: how aggressively the accel corrects gyro tilt error each step
// Ki: how aggressively gyro bias is estimated and cancelled over time
#define Kp  2.0f
#define Ki  0.005f

void mahony_init(mahony_t *m)
{
    m->q0 = 1.0f; m->q1 = 0.0f; m->q2 = 0.0f; m->q3 = 0.0f;
    m->ix = 0.0f; m->iy = 0.0f; m->iz = 0.0f;
}

void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt)
{
    // Snapshot quaternion so all integration uses the same base values
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;

    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm > 1e-6f) {
        float rn = 1.0f / norm;
        ax *= rn; ay *= rn; az *= rn;

        // Gravity direction estimated from current quaternion (body frame)
        float vx = 2.0f * (q1*q3 - q0*q2);
        float vy = 2.0f * (q0*q1 + q2*q3);
        float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

        // Error: cross product of measured vs estimated gravity
        // Only pitch and roll components are observable — yaw error is zero here,
        // so yaw is left to integrate freely from the gyro.
        float ex = ay*vz - az*vy;
        float ey = az*vx - ax*vz;
        float ez = ax*vy - ay*vx;

        // Integral term slowly cancels gyro bias, reducing yaw drift over time
        m->ix += Ki * ex * dt;
        m->iy += Ki * ey * dt;
        m->iz += Ki * ez * dt;

        gx += Kp * ex + m->ix;
        gy += Kp * ey + m->iy;
        gz += Kp * ez + m->iz;
    }

    // Quaternion derivative: dq/dt = 0.5 * q ⊗ [0, gx, gy, gz]
    float hdt = 0.5f * dt;
    m->q0 += (-q1*gx - q2*gy - q3*gz) * hdt;
    m->q1 += ( q0*gx + q2*gz - q3*gy) * hdt;
    m->q2 += ( q0*gy - q1*gz + q3*gx) * hdt;
    m->q3 += ( q0*gz + q1*gy - q2*gx) * hdt;

    float rn = 1.0f / sqrtf(m->q0*m->q0 + m->q1*m->q1 + m->q2*m->q2 + m->q3*m->q3);
    m->q0 *= rn; m->q1 *= rn; m->q2 *= rn; m->q3 *= rn;
}
