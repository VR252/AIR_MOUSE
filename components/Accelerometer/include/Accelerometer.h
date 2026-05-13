#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include "esp_err.h"

typedef struct {
    float ax;
    float ay;
    float az;
} accel_data_t;

typedef struct {
    int dx;
    int dy;
} mouse_motion_t;

typedef struct {
    int x;
    int y;
} mouse_pos_t;


void accelerometer_init(void);
void accelerometer_read(accel_data_t *out);
void accelerometer_get_motion(mouse_motion_t *motion);
void accelerometer_get_position(mouse_pos_t *motion);

#endif

