#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include "esp_err.h"

typedef struct {
    float ax, ay, az;  // g
    float gx, gy, gz;  // deg/s
    float mx, my, mz;  // µT (after sensitivity adjustment)
} accel_data_t;

esp_err_t accelerometer_init(void);
esp_err_t accelerometer_read(accel_data_t *out);

#endif
