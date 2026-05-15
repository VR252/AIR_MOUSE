#include "Accelerometer.h"
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#define I2C_PORT        I2C_NUM_0
#define SDA_PIN         21
#define SCL_PIN         22
#define I2C_FREQ_HZ     400000
#define MPU_ADDR        0x69    //  use 0x69 if AD0 is high, 0x68 if AD0 is low 
                                                   
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_PWR_MGMT_1      0x6B
#define REG_ACCEL_XOUT_H    0x3B
#define MPU6050_LSB_PER_G   16384.0f   // ±2g range
#define MPU6050_GYRO_LSB    131.0f     // ±250 deg/s range

static const char *TAG = "IMU_DRV";
static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_handle;

esp_err_t accelerometer_init(void)
{
    vTaskDelay(pdMS_TO_TICKS(100));
    


    esp_err_t ret;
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
        ESP_LOGE(TAG, "Failed to create I2C bus: %s", esp_err_to_name(ret));
        return ret;
    }


    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ret = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(ret));
        return ret;
    }

    uint8_t wake_cmd[2] = { REG_PWR_MGMT_1, 0x00 };
    ret = i2c_master_transmit(dev_handle, wake_cmd, 2, pdMS_TO_TICKS(200));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake MPU6050: %s", esp_err_to_name(ret));
        return ret;
    }

    // DLPF_CFG=3: 44 Hz bandwidth — attenuates vibration without adding meaningful lag at 50 Hz poll
    uint8_t dlpf_cmd[2] = { REG_CONFIG, 0x03 };
    ret = i2c_master_transmit(dev_handle, dlpf_cmd, 2, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set DLPF: %s", esp_err_to_name(ret));
        return ret;
    }

    // FS_SEL=0: ±250 deg/s gyro range (131 LSB per deg/s)
    uint8_t gyro_cmd[2] = { REG_GYRO_CONFIG, 0x00 };
    ret = i2c_master_transmit(dev_handle, gyro_cmd, 2, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set gyro config: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "MPU6050 initialized successfully");
    return ESP_OK;
}

esp_err_t accelerometer_read(accel_data_t *out)
{
    uint8_t reg = REG_ACCEL_XOUT_H;
    // 14 bytes: ACCEL_X/Y/Z (6) + TEMP (2) + GYRO_X/Y/Z (6)
    uint8_t raw[14];

    // Timeout extended to 200ms to tolerate BLE stack interrupt spikes on the I2C bus
    esp_err_t err = i2c_master_transmit_receive(dev_handle, &reg, 1, raw, 14, pdMS_TO_TICKS(200));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C read failed: %s", esp_err_to_name(err));
        return err;
    }

    int16_t ax = (int16_t)((raw[0]  << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2]  << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4]  << 8) | raw[5]);
    // raw[6..7] = temperature, skipped
    int16_t gx = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    out->ax = ax / MPU6050_LSB_PER_G;
    out->ay = ay / MPU6050_LSB_PER_G;
    out->az = az / MPU6050_LSB_PER_G;
    out->gx = gx / MPU6050_GYRO_LSB;
    out->gy = gy / MPU6050_GYRO_LSB;
    out->gz = gz / MPU6050_GYRO_LSB;

    return ESP_OK;
}
