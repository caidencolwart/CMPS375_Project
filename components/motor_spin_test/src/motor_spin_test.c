#include "motor_control.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "MOTOR_CTRL";

void motor_control_init(void)
{
    ESP_LOGI(TAG, "Motor control init");
    // init PWM / ESC here later
}

void motor_spin_test_start(void)
{
    ESP_LOGI(TAG, "Starting motor spin test");

    // SAFETY: replace with real PWM later
    while (1)
    {
        ESP_LOGI(TAG, "Motor test tick...");

        // Example placeholder delay loop
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}