#include "Accelerometer.h"
#include <stdio.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h" 
#include "freertos/task.h"

#define I2C_PORT         I2C_NUM_0
#define SDA_PIN          21
#define SCL_PIN          22
#define I2C_FREQ_HZ      400000 
#define MPU_ADDR         0x69   // NOTE: Usually 0x68, change to 0x69 if AD0 is HIGH

#define REG_PWR_MGMT_1   0x6B
#define REG_ACCEL_XOUT_H 0x3B

#define REG_ACCEL_CONFIG 0x1C

static const char *TAG = "IMU_DRV";
static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_handle;
static bool accelerometer_initialized = false;

/* Initialization function called by app_main */
void accelerometer_init(void)
{
    esp_err_t ret;
    
    // 1. Setup I2C Bus
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ret = i2c_new_master_bus(&bus_cfg, &bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C bus: 0x%x", ret);
        return;
    }

    // 2. Add MPU6050 to the bus
    i2c_device_config_t dev_cfg = {
        .device_address = MPU_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ret = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device: 0x%x", ret);
        return;
    }

    // 3. Wake up MPU6050 (Write 0 to PWR_MGMT_1)
    uint8_t wake_cmd[2] = { REG_PWR_MGMT_1, 0x00 };
    ret = i2c_master_transmit(dev_handle, wake_cmd, 2, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake MPU6050: 0x%x", ret);
        return;
    }
    
    ESP_LOGI(TAG, "MPU6050 initialized successfully");
    accelerometer_initialized = true;
}

/* Data reading function called by mouse_task */

#define DEAD_ZONEY        0.09f
#define DEAD_ZONEX        0.05f
#define SENSITIVITY     127.0f
#define MAX_DELTA       150


#define SENSOR_MAX 1.0f

static int clamp(int v)
{
    if (v > MAX_DELTA) return MAX_DELTA;
    if (v < -MAX_DELTA) return -MAX_DELTA;
    return v;
}

void accelerometer_get_motion(mouse_motion_t *motion)
{
    if (!accelerometer_initialized) {
        motion->dx = 0;
        motion->dy = 0;
        return;
    }
    
    accel_data_t a;
    accelerometer_read(&a);

    // Typical mapping:
    // Tilt left/right  → X cursor
    // Tilt forward/back → Y cursor

    float x = a.ay;   // rotate board = horizontal motion
    float y = -a.ax;  // forward/back = vertical motion
    
 
    //vTaskDelay(50 / portTICK_PERIOD_MS);
    //ESP_LOGI(TAG, "X: %.6f, Y: %.6f, DX: %d, DY: %d", x, y, motion->dx, motion->dy);  

    // Dead zone
    if (x > -DEAD_ZONEX && x < DEAD_ZONEX){
        x = 0.0f;
    } else if(x > DEAD_ZONEX){
        x -= DEAD_ZONEX;
    } else if(x < -DEAD_ZONEX){
        x += DEAD_ZONEX;
    } 

    if (y > -DEAD_ZONEY && y < DEAD_ZONEY){
        y = 0.0f;
    } else if(y > DEAD_ZONEY){
        y -= DEAD_ZONEY;
    } else if(y < -DEAD_ZONEY){
        y += DEAD_ZONEY;
    }


    
    // Scale to pixels
    int dx = (int)((x) * SENSITIVITY);
    int dy = (int)((y) * SENSITIVITY);


    motion->dx = clamp(dx);
    motion->dy = clamp(dy);

}

#define DEBUG

void accelerometer_get_position(mouse_pos_t *motion)
{
    if (!accelerometer_initialized) {
        motion->x = 0;
        motion->y = 0;
        return;
    }
    
    accel_data_t a;
    accelerometer_read(&a);
    
    
    //Left -x
    //Right +x
    //Down +y
    //Up -y


    float x = a.ax;   // rotate board = horizontal motion
    float y = a.ay;  // forward/back = vertical motion

    if (x < -1) x = -1;
    if (x > 1) x = 1;
    if (y < -1) y = -1;
    if (y > 1) y = 1;

    x = (x + 1) / 2;
    y = (y + 1) / 2;

    int nx = (x * 32767) / SENSOR_MAX;
    int ny = (y * 32767) / SENSOR_MAX;



    motion->x = nx;
    motion->y = ny;

#ifdef DEBUG
    vTaskDelay(50 / portTICK_PERIOD_MS);
    ESP_LOGI(TAG, "X: %.6f, Y: %.6f, PX: %d, PY: %d", a.ax, a.ay, nx, ny);  
#endif
}

// reading: ax, ay, az


void accelerometer_read(accel_data_t *out)
{
    if (!accelerometer_initialized) {
        out->ax = 0; out->ay = 0; out->az = 0;
        return;
    }
    
    uint8_t reg = REG_ACCEL_XOUT_H;
    uint8_t raw[6];

    // Increased timeout from 50ms to 200ms to survive BT spikes
    esp_err_t err = i2c_master_transmit_receive(dev_handle, &reg, 1, raw, 6, pdMS_TO_TICKS(200));
    
    if (err == ESP_OK) {
        int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

        out->ax = ax / 16384.0f;
        out->ay = ay / 16384.0f;
        out->az = az / 16384.0f;
    } else {
        // Log the specific error code to see if it's 0x107 (Timeout)
        ESP_LOGE(TAG, "I2C Read Failed: 0x%x", err);
        out->ax = 0; out->ay = 0; out->az = 0;
    }
}