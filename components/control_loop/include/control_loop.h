#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ======================================
// IMU DATA STRUCT
// ======================================
typedef struct
{
    float roll;
    float pitch;
    float yaw;

    float gyro_roll;
    float gyro_pitch;
    float gyro_yaw;

} imu_data_t;

// ======================================
// INITIALIZE CONTROL LOOP
// Starts 1kHz FreeRTOS flight task
// ======================================
void control_loop_setup(void);

// ======================================
// GET CURRENT IMU / ATTITUDE DATA
// ======================================
const imu_data_t *control_loop_get_imu(void);

// ======================================
// TRUE IF MOTORS ARMED
// ======================================
bool control_loop_is_armed(void);

// ======================================
// IMMEDIATE MOTOR SHUTDOWN
// ======================================
void control_loop_emergency_stop(void);

#ifdef __cplusplus
}
#endif

#endif