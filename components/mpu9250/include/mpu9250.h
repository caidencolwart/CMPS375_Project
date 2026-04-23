#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// CLEAN MPU9250 SENSOR DATA
// =====================================================
typedef struct
{
    // Accelerometer (G)
    float accel_x;
    float accel_y;
    float accel_z;

    // Gyroscope (degrees/sec)
    float gyro_x;
    float gyro_y;
    float gyro_z;

} mpu9250_data_t;

// =====================================================
// INIT I2C + MPU9250
// =====================================================
void mpu9250_init(void);

// =====================================================
// CALIBRATE GYRO
// Keep drone perfectly still while running
// =====================================================
void mpu9250_calibrate_gyro(void);

// =====================================================
// READ CURRENT SENSOR DATA
// =====================================================
void mpu9250_read(mpu9250_data_t *data);

#ifdef __cplusplus
}
#endif