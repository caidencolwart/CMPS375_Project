#include "us_sensors.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "US_SENSOR";

// =====================================================
// ISR SHARED VARIABLES
// =====================================================
static volatile uint32_t echo_start_cycle     = 0;
static volatile uint32_t echo_duration_cycle  = 0;

static volatile bool waiting_for_echo = false;
static volatile bool measurement_done = false;

// =====================================================
// FILTERED OUTPUT
// =====================================================
static float filtered_distance_cm = US_MAX_DISTANCE_CM;
static bool  distance_valid = false;

// =====================================================
// THREAD SAFETY
// =====================================================
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// =====================================================
// CPU CLOCK MHz
// =====================================================
#ifndef CONFIG_ESP32_DEFAULT_CPU_FREQ_MHZ
#define CPU_FREQ_MHZ 160
#else
#define CPU_FREQ_MHZ CONFIG_ESP32_DEFAULT_CPU_FREQ_MHZ
#endif

// =====================================================
// ISR
// =====================================================
static void IRAM_ATTR us_echo_isr_handler(void *arg)
{
    uint32_t now = xthal_get_ccount();
    int level = gpio_get_level(US_ECHO_PIN);

    // Rising edge
    if (level == 1)
    {
        echo_start_cycle = now;
        waiting_for_echo = true;
    }
    // Falling edge
    else if (level == 0 && waiting_for_echo)
    {
        echo_duration_cycle = now - echo_start_cycle;
        waiting_for_echo = false;
        measurement_done = true;
    }
}

// =====================================================
// TASK
// =====================================================
static void us_processing_task(void *arg)
{
    const TickType_t delay_ticks = pdMS_TO_TICKS(50); // 20Hz

    while (1)
    {
        // ---------------------------------
        // Clear flags
        // ---------------------------------
        measurement_done = false;
        waiting_for_echo = false;

        // ---------------------------------
        // Trigger pulse
        // ---------------------------------
        gpio_set_level(US_TRIG_PIN, 0);
        esp_rom_delay_us(2);

        gpio_set_level(US_TRIG_PIN, 1);
        esp_rom_delay_us(10);

        gpio_set_level(US_TRIG_PIN, 0);

        // ---------------------------------
        // Wait max 30ms
        // ---------------------------------
        uint32_t start = xthal_get_ccount();
        uint32_t timeout_cycles = CPU_FREQ_MHZ * 30000;

        while (!measurement_done)
        {
            if ((xthal_get_ccount() - start) > timeout_cycles)
            {
                portENTER_CRITICAL(&mux);
                distance_valid = false;
                portEXIT_CRITICAL(&mux);
                break;
            }

            taskYIELD();
        }

        // ---------------------------------
        // Convert result
        // ---------------------------------
        if (measurement_done)
        {
            uint32_t duration;

            portENTER_CRITICAL(&mux);
            duration = echo_duration_cycle;
            measurement_done = false;
            portEXIT_CRITICAL(&mux);

            // cycles -> microseconds
            float time_us = (float)duration / CPU_FREQ_MHZ;

            // HC-SR04 formula
            float distance = time_us / 58.0f;

            if (distance > 0.0f &&
                distance <= US_MAX_DISTANCE_CM)
            {
                portENTER_CRITICAL(&mux);

                // low pass filter
                filtered_distance_cm =
                    (filtered_distance_cm * 0.7f) +
                    (distance * 0.3f);

                distance_valid = true;

                portEXIT_CRITICAL(&mux);
            }
            else
            {
                portENTER_CRITICAL(&mux);
                distance_valid = false;
                portEXIT_CRITICAL(&mux);
            }
        }

        vTaskDelay(delay_ticks);
    }
}

// =====================================================
// INIT
// =====================================================
void us_sensor_init(void)
{
    ESP_LOGI(TAG, "Init ultrasonic");

    // Trigger pin
    gpio_config_t trig_cfg =
    {
        .pin_bit_mask = (1ULL << US_TRIG_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&trig_cfg);

    // Echo pin
    gpio_config_t echo_cfg =
    {
        .pin_bit_mask = (1ULL << US_ECHO_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_ANYEDGE
    };

    gpio_config(&echo_cfg);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(
        US_ECHO_PIN,
        us_echo_isr_handler,
        NULL
    );

    xTaskCreatePinnedToCore(
        us_processing_task,
        "us_task",
        2048,
        NULL,
        3,
        NULL,
        1
    );

    ESP_LOGI(TAG, "Ultrasonic ready");
}

// =====================================================
// GETTERS
// =====================================================
float us_sensor_get_distance_cm(void)
{
    float d;

    portENTER_CRITICAL(&mux);
    d = filtered_distance_cm;
    portEXIT_CRITICAL(&mux);

    return d;
}

bool us_sensor_is_valid(void)
{
    bool v;

    portENTER_CRITICAL(&mux);
    v = distance_valid;
    portEXIT_CRITICAL(&mux);

    return v;
}