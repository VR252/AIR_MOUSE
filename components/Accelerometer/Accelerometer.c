#include "Accelerometer.h"
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#define I2C_PORT        I2C_NUM_0
#define SDA_PIN         21
#define SCL_PIN         22
#define I2C_FREQ_HZ     400000
#define MPU_ADDR        0x69    // 0x69 if AD0 high, 0x68 if AD0 low

#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_PWR_MGMT_1      0x6B
#define REG_USER_CTRL       0x6A
#define REG_INT_PIN_CFG     0x37
#define REG_WHO_AM_I        0x75
#define REG_I2C_MST_CTRL    0x24
#define REG_I2C_SLV0_ADDR  0x25
#define REG_I2C_SLV0_REG   0x26
#define REG_I2C_SLV0_DO    0x63
#define REG_I2C_SLV0_CTRL  0x27
#define REG_EXT_SENS_DATA  0x49
#define REG_ACCEL_XOUT_H   0x3B

#define AK8963_ADDR     0x0C
#define AK8963_WIA      0x00
#define AK8963_CNTL1    0x0A
#define AK8963_CNTL2    0x0B
#define AK8963_ASAX     0x10
#define AK8963_ST1      0x02

#define MPU9250_LSB_PER_G   16384.0f    // ±2g range
#define MPU9250_GYRO_LSB    131.0f      // ±250 deg/s range
#define AK8963_MAG_SCALE    0.15f       // µT/LSB in 16-bit mode

static const char *TAG = "IMU_DRV";
static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_handle;
static float s_asa[3];

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev_handle, buf, 2, pdMS_TO_TICKS(100));
}

static esp_err_t read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev_handle, &reg, 1, val, 1, pdMS_TO_TICKS(100));
}

static esp_err_t ak8963_write(uint8_t ak_reg, uint8_t val)
{
    esp_err_t ret;
    ret  = write_reg(REG_I2C_SLV0_ADDR, AK8963_ADDR);
    ret |= write_reg(REG_I2C_SLV0_REG,  ak_reg);
    ret |= write_reg(REG_I2C_SLV0_DO,   val);
    ret |= write_reg(REG_I2C_SLV0_CTRL, 0x81);
    vTaskDelay(pdMS_TO_TICKS(10));
    return ret;
}

static esp_err_t ak8963_read(uint8_t ak_reg, uint8_t *buf, uint8_t len)
{
    esp_err_t ret;
    ret  = write_reg(REG_I2C_SLV0_ADDR, 0x80 | AK8963_ADDR);
    ret |= write_reg(REG_I2C_SLV0_REG,  ak_reg);
    ret |= write_reg(REG_I2C_SLV0_CTRL, 0x80 | len);
    vTaskDelay(pdMS_TO_TICKS(50));
    if (ret != ESP_OK) return ret;
    uint8_t reg = REG_EXT_SENS_DATA;
    return i2c_master_transmit_receive(dev_handle, &reg, 1, buf, len, pdMS_TO_TICKS(100));
}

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

    // Hard reset — clears any stale bypass/I2C master state from a previous run
    ret = write_reg(REG_PWR_MGMT_1, 0x80);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset MPU9250: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    ret = write_reg(REG_PWR_MGMT_1, 0x01);  // wake, use PLL clock
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake MPU9250: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t mpu_id = 0;
    read_reg(REG_WHO_AM_I, &mpu_id);
    ESP_LOGI(TAG, "MPU9250 WHO_AM_I=0x%02X (expect 0x71 or 0x73)", mpu_id);

    // Explicitly disable bypass so I2C master has exclusive access to AK8963
    ret = write_reg(REG_INT_PIN_CFG, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to clear bypass: %s", esp_err_to_name(ret));
        return ret;
    }

    // DLPF_CFG=3: 44 Hz bandwidth — attenuates vibration without adding meaningful lag at 50 Hz poll
    ret = write_reg(REG_CONFIG, 0x03);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set DLPF: %s", esp_err_to_name(ret));
        return ret;
    }

    // FS_SEL=0: ±250 deg/s gyro range (131 LSB per deg/s)
    ret = write_reg(REG_GYRO_CONFIG, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set gyro config: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = write_reg(REG_USER_CTRL, 0x20);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable I2C master: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    ret = write_reg(REG_I2C_MST_CTRL, 0x0D);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set I2C master clock: %s", esp_err_to_name(ret));
        return ret;
    }

    uint8_t whoami = 0;
    for (int attempt = 0; attempt < 3; attempt++) {
        ret = ak8963_read(AK8963_WIA, &whoami, 1);
        if (ret == ESP_OK && whoami == 0x48) break;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (whoami != 0x48) {
        ESP_LOGE(TAG, "AK8963 not found (WHO_AM_I=0x%02X)", whoami);
        return ESP_ERR_NOT_FOUND;
    }

    ret = ak8963_write(AK8963_CNTL2, 0x01);
    if (ret != ESP_OK) return ret;

    ret = ak8963_write(AK8963_CNTL1, 0x1F);
    if (ret != ESP_OK) return ret;

    uint8_t asa[3];
    ret = ak8963_read(AK8963_ASAX, asa, 3);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read AK8963 sensitivity: %s", esp_err_to_name(ret));
        return ret;
    }
    s_asa[0] = (asa[0] - 128) / 256.0f + 1.0f;
    s_asa[1] = (asa[1] - 128) / 256.0f + 1.0f;
    s_asa[2] = (asa[2] - 128) / 256.0f + 1.0f;

    ret = ak8963_write(AK8963_CNTL1, 0x00);
    if (ret != ESP_OK) return ret;

    // Continuous mode 2 (100 Hz), 16-bit output
    ret = ak8963_write(AK8963_CNTL1, 0x16);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set AK8963 mode: %s", esp_err_to_name(ret));
        return ret;
    }

    // Auto-read 8 bytes per cycle: ST1 + HXL/HXH/HYL/HYH/HZL/HZH + ST2
    write_reg(REG_I2C_SLV0_ADDR, 0x80 | AK8963_ADDR);
    write_reg(REG_I2C_SLV0_REG,  AK8963_ST1);
    write_reg(REG_I2C_SLV0_CTRL, 0x88);

    ESP_LOGI(TAG, "MPU9250 + AK8963 initialized (ASA: %.3f %.3f %.3f)",
             s_asa[0], s_asa[1], s_asa[2]);
    return ESP_OK;
}

esp_err_t accelerometer_read(accel_data_t *out)
{
    uint8_t reg = REG_ACCEL_XOUT_H;
    // 14 bytes accel/temp/gyro + 8 bytes mag (ST1 + HX/HY/HZ + ST2)
    uint8_t raw[22];

    // Timeout extended to 200ms to tolerate BLE stack interrupt spikes on the I2C bus
    esp_err_t err = i2c_master_transmit_receive(dev_handle, &reg, 1, raw, 22, pdMS_TO_TICKS(200));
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
    // raw[14] = ST1, raw[21] = ST2 (read to unlock next AK8963 sample)
    // AK8963 is little-endian: LSB first
    int16_t mx = (int16_t)((raw[16] << 8) | raw[15]);
    int16_t my = (int16_t)((raw[18] << 8) | raw[17]);
    int16_t mz = (int16_t)((raw[20] << 8) | raw[19]);

    out->ax = ax / MPU9250_LSB_PER_G;
    out->ay = ay / MPU9250_LSB_PER_G;
    out->az = az / MPU9250_LSB_PER_G;
    out->gx = gx / MPU9250_GYRO_LSB;
    out->gy = gy / MPU9250_GYRO_LSB;
    out->gz = gz / MPU9250_GYRO_LSB;
    out->mx = mx * s_asa[0] * AK8963_MAG_SCALE;
    out->my = my * s_asa[1] * AK8963_MAG_SCALE;
    out->mz = mz * s_asa[2] * AK8963_MAG_SCALE;

    return ESP_OK;
}
