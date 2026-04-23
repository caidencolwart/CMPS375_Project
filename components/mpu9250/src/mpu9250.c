#include "mpu9250.h"

#include "driver/i2c.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MPU9250";

// =====================================================
// I2C CONFIG
// =====================================================
#define I2C_MASTER_NUM       I2C_NUM_1
#define I2C_MASTER_SDA_IO    5
#define I2C_MASTER_SCL_IO    18
#define I2C_MASTER_FREQ_HZ   400000

// =====================================================
// MPU9250 REGISTERS
// =====================================================
#define MPU9250_ADDR         0x68

#define REG_PWR_MGMT_1       0x6B
#define REG_GYRO_CONFIG      0x1B
#define REG_ACCEL_CONFIG     0x1C
#define REG_ACCEL_XOUT_H     0x3B

// =====================================================
// CALIBRATION OFFSETS
// =====================================================
static float gyro_offset_x = 0.0f;
static float gyro_offset_y = 0.0f;
static float gyro_offset_z = 0.0f;

// =====================================================
// WRITE REGISTER
// =====================================================
static esp_err_t i2c_write_byte(uint8_t reg, uint8_t value)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(
        cmd,
        (MPU9250_ADDR << 1) | I2C_MASTER_WRITE,
        true);

    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);

    esp_err_t ret =
        i2c_master_cmd_begin(
            I2C_MASTER_NUM,
            cmd,
            pdMS_TO_TICKS(20));

    i2c_cmd_link_delete(cmd);

    return ret;
}

// =====================================================
// INIT
// =====================================================
void mpu9250_init(void)
{
    ESP_LOGI(TAG, "Init I2C");

    i2c_config_t cfg =
    {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ
    };

    i2c_param_config(I2C_MASTER_NUM, &cfg);
    i2c_driver_install(I2C_MASTER_NUM, cfg.mode, 0, 0, 0);

    // Wake device
    i2c_write_byte(REG_PWR_MGMT_1, 0x00);
    vTaskDelay(pdMS_TO_TICKS(50));

    // Gyro ±1000 dps
    i2c_write_byte(REG_GYRO_CONFIG, 0x10);

    // Accel ±8g
    i2c_write_byte(REG_ACCEL_CONFIG, 0x10);

    ESP_LOGI(TAG, "MPU9250 ready");
}

// =====================================================
// CALIBRATE GYRO
// =====================================================
void mpu9250_calibrate_gyro(void)
{
    ESP_LOGI(TAG, "Gyro calibrating... keep still");

    mpu9250_data_t d;

    float sx = 0.0f;
    float sy = 0.0f;
    float sz = 0.0f;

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

    ESP_LOGI(TAG,
             "Offsets X=%.2f Y=%.2f Z=%.2f",
             gyro_offset_x,
             gyro_offset_y,
             gyro_offset_z);
}

// =====================================================
// READ 14 BYTES
// =====================================================
void mpu9250_read(mpu9250_data_t *data)
{
    if (data == NULL)
        return;

    uint8_t raw[14] = {0};

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(
        cmd,
        (MPU9250_ADDR << 1) | I2C_MASTER_WRITE,
        true);

    i2c_master_write_byte(cmd, REG_ACCEL_XOUT_H, true);

    i2c_master_start(cmd);

    i2c_master_write_byte(
        cmd,
        (MPU9250_ADDR << 1) | I2C_MASTER_READ,
        true);

    i2c_master_read(cmd, raw, 13, I2C_MASTER_ACK);
    i2c_master_read_byte(cmd, &raw[13], I2C_MASTER_NACK);

    i2c_master_stop(cmd);

    i2c_master_cmd_begin(
        I2C_MASTER_NUM,
        cmd,
        pdMS_TO_TICKS(5));

    i2c_cmd_link_delete(cmd);

    // ---------------------------------
    // Accel ±8g => 4096 LSB/g
    // ---------------------------------
    int16_t ax = (raw[0] << 8) | raw[1];
    int16_t ay = (raw[2] << 8) | raw[3];
    int16_t az = (raw[4] << 8) | raw[5];

    data->accel_x = ax / 4096.0f;
    data->accel_y = ay / 4096.0f;
    data->accel_z = az / 4096.0f;

    // ---------------------------------
    // Gyro ±1000 => 32.8 LSB/dps
    // ---------------------------------
    int16_t gx = (raw[8]  << 8) | raw[9];
    int16_t gy = (raw[10] << 8) | raw[11];
    int16_t gz = (raw[12] << 8) | raw[13];

    data->gyro_x = (gx / 32.8f) - gyro_offset_x;
    data->gyro_y = (gy / 32.8f) - gyro_offset_y;
    data->gyro_z = (gz / 32.8f) - gyro_offset_z;
}