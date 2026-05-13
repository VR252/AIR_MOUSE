#ifndef MAHONY_H
#define MAHONY_H

typedef struct {
    float q0, q1, q2, q3;  // unit quaternion (w, x, y, z)
    float ix, iy, iz;       // integral error accumulator for gyro bias estimation
} mahony_t;

void mahony_init(mahony_t *m);

// gx/gy/gz in rad/s, ax/ay/az in g (any consistent unit — gets normalised internally)
void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt);

#endif
