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

    // -------------------------------------------------
    // LOGGING
    // -------------------------------------------------
    esp_log_level_set("*", ESP_LOG_INFO);

    ESP_LOGI(TAG, "=================================");
    ESP_LOGI(TAG, "F450 ESP32 FLIGHT STARTUP");
    ESP_LOGI(TAG, "=================================");

    // -------------------------------------------------
    // NVS INIT
    // -------------------------------------------------
    ret = nvs_flash_init();

    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(ret);

    // -------------------------------------------------
    // MOTOR OUTPUTS
    // -------------------------------------------------
    ESP_LOGI(TAG, "Init Motor Control...");
    motor_control_setup();

    // -------------------------------------------------
    // ARM ESCs
    // Sends minimum throttle for calibration/arming
    // -------------------------------------------------
    ESP_LOGI(TAG, "Arming ESCs...");
    motor_control_arm_escs();

    // -------------------------------------------------
    // RADIO RECEIVER (CRSF / ELRS)
    // -------------------------------------------------
    ESP_LOGI(TAG, "Init Radio...");
    crsf_radio_radio();

    // -------------------------------------------------
    // RASPBERRY PI LINK
    // SPI slave receives ASCII strings:
    // "roll pitch yaw"
    // Example: "5.2 -1.8 0"
    // -------------------------------------------------
    ESP_LOGI(TAG, "Init Raspberry Pi Link...");
    communication_init();

    // -------------------------------------------------
    // IMU
    // -------------------------------------------------
    ESP_LOGI(TAG, "Init MPU9250...");
    mpu9250_init();

    ESP_LOGI(TAG, "Calibrating Gyro...");
    mpu9250_calibrate_gyro();

    // -------------------------------------------------
    // ULTRASONIC SENSOR
    // -------------------------------------------------
    ESP_LOGI(TAG, "Init Ultrasonic...");
    us_sensor_init();

    // -------------------------------------------------
    // START CONTROL LOOP
    // -------------------------------------------------
    ESP_LOGI(TAG, "Starting Control Loop...");
    control_loop_setup();

    // -------------------------------------------------
    // READY
    // -------------------------------------------------
    ESP_LOGI(TAG, "=================================");
    ESP_LOGI(TAG, "SYSTEM READY");
    ESP_LOGI(TAG, "ARM SWITCH   = CH5");
    ESP_LOGI(TAG, "TRACK MODE   = CH7");
    ESP_LOGI(TAG, "PI COMMAND   = roll pitch yaw");
    ESP_LOGI(TAG, "Example      = 8.5 -2.0 0");
    ESP_LOGI(TAG, "=================================");

    // -------------------------------------------------
    // HEARTBEAT LOOP
    // -------------------------------------------------
    while (1)
    {
        float d = us_sensor_get_distance_cm();

        mpu9250_data_t imu_raw;
        mpu9250_read(&imu_raw);

        const imu_data_t *att = control_loop_get_imu();
        const crsf_data_t *rx = crsf_get_data();

        ESP_LOGI(TAG,
                 "ALT %.1f | ATT R%.1f P%.1f Y%.1f | "
                 "GYRO %.2f %.2f %.2f | "
                 "ARM %d | RSSI %s",
                 d,
                 att->roll,
                 att->pitch,
                 att->yaw,
                 imu_raw.gyro_x,
                 imu_raw.gyro_y,
                 imu_raw.gyro_z,
                 (rx->channels[4] > 1500),
                 rx->signal_lost ? "LOST" : "OK");

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}


