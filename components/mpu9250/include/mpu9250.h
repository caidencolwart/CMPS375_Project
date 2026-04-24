#ifndef MPU9250_H
#define MPU9250_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float accel_x;
    float accel_y;
    float accel_z;

    float gyro_x;
    float gyro_y;
    float gyro_z;

} mpu9250_data_t;

void mpu9250_init(void);
void mpu9250_calibrate_gyro(void);
void mpu9250_read(mpu9250_data_t *data);

#ifdef __cplusplus
}
#endif

#endif