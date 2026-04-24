#include "mpu9250.h"

#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "MPU9250";

// =====================================================
// I2C CONFIG
// =====================================================
#define I2C_MASTER_NUM       I2C_NUM_1
#define I2C_MASTER_SDA_IO    21
#define I2C_MASTER_SCL_IO    22
#define I2C_MASTER_FREQ_HZ   100000

// =====================================================
// MPU9250 ADDRESS / REGISTERS
// =====================================================
#define MPU9250_ADDR         0x68
#define WHO_AM_I_REG         0x75
#define WHO_AM_I_VAL         0x71

#define PWR_MGMT_1           0x6B
#define GYRO_CONFIG          0x1B
#define ACCEL_CONFIG         0x1C
#define ACCEL_XOUT_H         0x3B

// =====================================================
// GYRO OFFSETS
// =====================================================
static float gyro_offset_x = 0;
static float gyro_offset_y = 0;
static float gyro_offset_z = 0;

// =====================================================
// I2C WRITE
// =====================================================
static esp_err_t i2c_write(uint8_t reg, uint8_t val)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, val, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);

    return ret;
}

// =====================================================
// I2C READ
// =====================================================
static esp_err_t i2c_read(uint8_t reg, uint8_t *data, size_t len)
{
    if (len == 0) return ESP_ERR_INVALID_ARG;

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);

    if (len > 1)
        i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);

    i2c_master_read_byte(cmd, &data[len - 1], I2C_MASTER_NACK);

    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);

    return ret;
}

// =====================================================
// INIT
// =====================================================
void mpu9250_init(void)
{
    ESP_LOGI(TAG, "Initializing I2C");

    i2c_config_t cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ
    };

    i2c_param_config(I2C_MASTER_NUM, &cfg);
    i2c_driver_install(I2C_MASTER_NUM, cfg.mode, 0, 0, 0);

    vTaskDelay(pdMS_TO_TICKS(100));

    // =================================================
    // WHO_AM_I CHECK
    // =================================================
    uint8_t id = 0;
    if (i2c_read(WHO_AM_I_REG, &id, 1) != ESP_OK)
    {
        ESP_LOGE(TAG, "MPU9250 not responding");
        return;
    }

    if (id != WHO_AM_I_VAL)
    {
        ESP_LOGE(TAG, "Wrong ID: 0x%02X (expected 0x71)", id);
        return;
    }

    ESP_LOGI(TAG, "MPU9250 detected");

    // Wake up device
    i2c_write(PWR_MGMT_1, 0x00);
    vTaskDelay(pdMS_TO_TICKS(50));

    // Gyro ±1000 dps
    i2c_write(GYRO_CONFIG, 0x10);

    // Accel ±8g
    i2c_write(ACCEL_CONFIG, 0x10);

    ESP_LOGI(TAG, "MPU9250 configured");
}

// =====================================================
// READ SENSOR DATA
// =====================================================
void mpu9250_read(mpu9250_data_t *d)
{
    if (!d) return;

    uint8_t raw[14];
    memset(raw, 0, sizeof(raw));

    if (i2c_read(ACCEL_XOUT_H, raw, 14) != ESP_OK)
    {
        memset(d, 0, sizeof(mpu9250_data_t));
        return;
    }

    // Accelerometer
    int16_t ax = (raw[0] << 8) | raw[1];
    int16_t ay = (raw[2] << 8) | raw[3];
    int16_t az = (raw[4] << 8) | raw[5];

    d->accel_x = ax / 4096.0f;
    d->accel_y = ay / 4096.0f;
    d->accel_z = az / 4096.0f;

    // Gyroscope
    int16_t gx = (raw[8] << 8) | raw[9];
    int16_t gy = (raw[10] << 8) | raw[11];
    int16_t gz = (raw[12] << 8) | raw[13];

    // Convert + subtract offsets
    d->gyro_x = (gx / 32.8f) - gyro_offset_x;
    d->gyro_y = (gy / 32.8f) - gyro_offset_y;
    d->gyro_z = (gz / 32.8f) - gyro_offset_z;
}

// =====================================================
// GYRO CALIBRATION
// =====================================================
void mpu9250_calibrate_gyro(void)
{
    ESP_LOGI(TAG, "Calibrating gyro... keep still");

    mpu9250_data_t d;

    float sx = 0, sy = 0, sz = 0;
    const int samples = 500;

    for (int i = 0; i < samples; i++)
    {
        mpu9250_read(&d);

        sx += d.gyro_x;
        sy += d.gyro_y;
        sz += d.gyro_z;

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    gyro_offset_x = sx / samples;
    gyro_offset_y = sy / samples;
    gyro_offset_z = sz / samples;

    ESP_LOGI(TAG, "Gyro offsets: %.3f %.3f %.3f",
             gyro_offset_x,
             gyro_offset_y,
             gyro_offset_z);
}