#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include "esp_err.h"

typedef struct {
    float ax;   // g
    float ay;   // g
    float az;   // g
    float gx;   // deg/s
    float gy;   // deg/s
    float gz;   // deg/s
} accel_data_t;

esp_err_t accelerometer_init(void);
esp_err_t accelerometer_read(accel_data_t *out);

#endif
