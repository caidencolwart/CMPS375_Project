#include "motor_control.h"

#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "MOTOR";

// =====================================================
// PWM SETTINGS
// =====================================================
#define ESC_FREQ_HZ     50
#define ESC_PERIOD_US   20000.0f
#define ESC_RESOLUTION  LEDC_TIMER_14_BIT
#define ESC_MAX_DUTY    16383.0f

// =====================================================
// CURRENT OUTPUTS
// =====================================================
static uint16_t current_speeds[4] =
{
    MIN_THROTTLE_US,
    MIN_THROTTLE_US,
    MIN_THROTTLE_US,
    MIN_THROTTLE_US
};

// =====================================================
// CHANNEL MAP
// =====================================================
static const ledc_channel_t motor_channels[4] =
{
    LEDC_CHANNEL_0,   // M1
    LEDC_CHANNEL_1,   // M2
    LEDC_CHANNEL_2,   // M3
    LEDC_CHANNEL_3    // M4
};

static const int motor_pins[4] =
{
    MOTOR_1_PIN,
    MOTOR_2_PIN,
    MOTOR_3_PIN,
    MOTOR_4_PIN
};

// =====================================================
// MICROSECONDS -> DUTY
// =====================================================
static uint32_t us_to_duty(uint16_t us)
{
    return (uint32_t)(((float)us / ESC_PERIOD_US) * ESC_MAX_DUTY);
}

// =====================================================
// CLAMP
// =====================================================
static inline uint16_t clamp_us(uint16_t us)
{
    if (us < MIN_THROTTLE_US) return MIN_THROTTLE_US;
    if (us > MAX_THROTTLE_US) return MAX_THROTTLE_US;
    return us;
}

// =====================================================
// INIT
// =====================================================
void motor_control_setup(void)
{
    ESP_LOGI(TAG, "Initializing motor outputs");

    ledc_timer_config_t timer_cfg =
    {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = ESC_RESOLUTION,
        .freq_hz         = ESC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK
    };

    ledc_timer_config(&timer_cfg);

    for (int i = 0; i < 4; i++)
    {
        ledc_channel_config_t ch_cfg =
        {
            .gpio_num   = motor_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = motor_channels[i],
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LEDC_TIMER_0,
            .duty       = us_to_duty(MIN_THROTTLE_US),
            .hpoint     = 0
        };

        ledc_channel_config(&ch_cfg);
    }

    ESP_LOGI(TAG, "Motor outputs ready");
}

// =====================================================
// ARM ESCS
// =====================================================
void motor_control_arm_escs(void)
{
    ESP_LOGI(TAG, "Arming ESCs...");

    motor_control_set_speeds(
        MIN_THROTTLE_US,
        MIN_THROTTLE_US,
        MIN_THROTTLE_US,
        MIN_THROTTLE_US
    );

    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "ESC arming complete");
}

// =====================================================
// SET OUTPUTS
// =====================================================
void motor_control_set_speeds(
    uint16_t m1_us,
    uint16_t m2_us,
    uint16_t m3_us,
    uint16_t m4_us)
{
    uint16_t values[4];

    values[0] = clamp_us(m1_us);
    values[1] = clamp_us(m2_us);
    values[2] = clamp_us(m3_us);
    values[3] = clamp_us(m4_us);

    for (int i = 0; i < 4; i++)
    {
        current_speeds[i] = values[i];

        ledc_set_duty(
            LEDC_LOW_SPEED_MODE,
            motor_channels[i],
            us_to_duty(values[i])
        );

        ledc_update_duty(
            LEDC_LOW_SPEED_MODE,
            motor_channels[i]
        );
    }
}

// =====================================================
// READ OUTPUT
// =====================================================
uint16_t motor_control_get_speed(uint8_t motor_index)
{
    if (motor_index >= 4)
        return MIN_THROTTLE_US;

    return current_speeds[motor_index];
}