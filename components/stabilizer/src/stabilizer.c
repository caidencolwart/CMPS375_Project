#include "stabilizer.h"
#include "mpu9250.h"
#include "esp_timer.h"
#include <math.h>

static state_t state;

// simple complementary filter
static float roll = 0;
static float pitch = 0;
static float yaw = 0;

static uint64_t last_time = 0;

void stabilizer_init(void)
{
    mpu9250_init();
    mpu9250_calibrate_gyro();

    last_time = esp_timer_get_time();
}

const state_t* stabilizerGetState(void)
{
    mpu9250_data_t imu;
    mpu9250_read(&imu);

    uint64_t now = esp_timer_get_time();
    float dt = (now - last_time) / 1000000.0f;
    last_time = now;

    if (dt <= 0 || dt > 0.1f)
        dt = 0.001f;

    // integrate gyro (basic attitude estimate)
    roll  += imu.gyro_x * dt;
    pitch += imu.gyro_y * dt;
    yaw   += imu.gyro_z * dt;

    // optional accel correction (very light stabilization)
    float accel_roll  = atan2f(imu.accel_y, imu.accel_z) * 57.2958f;
    float accel_pitch = atan2f(-imu.accel_x, imu.accel_z) * 57.2958f;

    // complementary filter
    roll  = roll * 0.98f + accel_roll * 0.02f;
    pitch = pitch * 0.98f + accel_pitch * 0.02f;

    state.roll = roll;
    state.pitch = pitch;
    state.yaw = yaw;

    return &state;
}