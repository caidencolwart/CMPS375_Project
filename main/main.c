#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"

#include "motor_control.h"
#include "crsf_radio.h"
#include "communication.h"
#include "mpu9250.h"
#include "us_sensors.h"
#include "control_loop.h"

static const char *TAG = "APP_MAIN";

// =====================================================
// MAIN ENTRY
// =====================================================
void app_main(void)
{
    esp_err_t ret;

    // ---------------------------------------------
    // LOGGING
    // ---------------------------------------------
    esp_log_level_set("*", ESP_LOG_INFO);
    ESP_LOGI(TAG, "=================================");
    ESP_LOGI(TAG, "F450 ESP32 FLIGHT STARTUP");
    ESP_LOGI(TAG, "=================================");

    // ---------------------------------------------
    // NVS REQUIRED BY ESP-IDF
    // ---------------------------------------------
    ret = nvs_flash_init();

    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(ret);

    // ---------------------------------------------
    // MOTOR PWM OUTPUTS
    // ---------------------------------------------
    ESP_LOGI(TAG, "Init Motor Control...");
    motor_control_setup();

    // ---------------------------------------------
    // ARM ESCs
    // sends 1000us for 5 sec
    // ---------------------------------------------
    ESP_LOGI(TAG, "Arming ESCs...");
    motor_control_arm_escs();

    // ---------------------------------------------
    // RADIO RECEIVER (CRSF)
    // UART RX from ELRS/Crossfire
    // ---------------------------------------------
    ESP_LOGI(TAG, "Init Radio...");
    crsf_radio_radio();

    // ---------------------------------------------
    // PI COMMUNICATION (SPI SLAVE)
    // ---------------------------------------------
    ESP_LOGI(TAG, "Init Raspberry Pi Link...");
    communication_init();

    // ---------------------------------------------
    // MPU9250
    // ---------------------------------------------
    ESP_LOGI(TAG, "Init MPU9250...");
    mpu9250_init();

    ESP_LOGI(TAG, "Calibrating Gyro...");
    mpu9250_calibrate_gyro();

    // ---------------------------------------------
    // ULTRASONIC SENSOR
    // ---------------------------------------------
    ESP_LOGI(TAG, "Init Ultrasonic...");
    us_sensor_init();

    // ---------------------------------------------
    // START FLIGHT LOOP
    // ---------------------------------------------
    ESP_LOGI(TAG, "Starting Control Loop...");
    control_loop_setup();

    ESP_LOGI(TAG, "=================================");
    ESP_LOGI(TAG, "SYSTEM READY");
    ESP_LOGI(TAG, "ARM SWITCH = CH5");
    ESP_LOGI(TAG, "TRACK MODE = CH7");
    ESP_LOGI(TAG, "=================================");

    // ---------------------------------------------
    // HEARTBEAT LOOP
    // ---------------------------------------------
    while (1)
    {
        float d = us_sensor_get_distance_cm();
        mpu9250_data_t imu;
        mpu9250_read(&imu);

        const imu_data_t *att = control_loop_get_imu();

        ESP_LOGI(TAG,
        "ALT %.1f | R %.1f P %.1f Y %.1f | GX %.2f GY %.2f GZ %.2f",
        d,
        att->roll,
        att->pitch,
        att->yaw,
        imu.gyro_x,
        imu.gyro_y,
        imu.gyro_z);

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}