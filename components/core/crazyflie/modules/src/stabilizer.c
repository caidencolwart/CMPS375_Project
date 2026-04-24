#include "stabilizer.h"
#include "mpu9250.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "STABILIZER";

// =====================================================
// STATE OUTPUT
// =====================================================
static state_t state =
{
    .attitude = {0},
    .gyro = {0}
};

// =====================================================
// FILTER STATE
// =====================================================
static float roll = 0.0f;
static float pitch = 0.0f;
static float yaw = 0.0f;

// Complementary filter constant
#define ALPHA 0.98f

// =====================================================
// GYRO INTEGRATION SCALE
// =====================================================
#define DT 0.001f

// =====================================================
// GET STATE (THIS FIXES YOUR LINKER ERROR)
// =====================================================
const state_t *stabilizerGetState(void)
{
    return &state;
}

// =====================================================
// STABILIZER TASK
// =====================================================
static void stabilizer_task(void *arg)
{
    mpu9250_data_t imu;

    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "Stabilizer started");

    while (1)
    {
        mpu9250_read(&imu);

        // =================================================
        // GYRO (deg/s)
        // =================================================
        float gx = imu.gyro_x;
        float gy = imu.gyro_y;
        float gz = imu.gyro_z;

        // =================================================
        // ACCEL ANGLES
        // =================================================
        float accel_roll  = atan2f(imu.accel_y, imu.accel_z) * 57.2958f;
        float accel_pitch = atan2f(-imu.accel_x,
                                   sqrtf(imu.accel_y * imu.accel_y +
                                         imu.accel_z * imu.accel_z)) * 57.2958f;

        // =================================================
        // COMPLEMENTARY FILTER
        // =================================================
        roll  = ALPHA * (roll  + gx * DT) + (1.0f - ALPHA) * accel_roll;
        pitch = ALPHA * (pitch + gy * DT) + (1.0f - ALPHA) * accel_pitch;
        yaw   = yaw + gz * DT; // yaw drifts (no mag yet)

        // =================================================
        // STORE STATE
        // =================================================
        state.attitude.roll  = roll;
        state.attitude.pitch = pitch;
        state.attitude.yaw   = yaw;

        state.gyro.x = gx;
        state.gyro.y = gy;
        state.gyro.z = gz;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}

// =====================================================
// INIT
// =====================================================
void stabilizerInit(void)
{
    xTaskCreatePinnedToCore(
        stabilizer_task,
        "stabilizer",
        4096,
        NULL,
        12,
        NULL,
        1
    );
}