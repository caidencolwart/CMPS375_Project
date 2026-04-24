#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// F450 X FRAME MOTOR LAYOUT
//
//            FRONT
//
//   M4 (FL)         M1 (FR)
//
//   M3 (RL)         M2 (RR)
//
//             REAR
//
// M1 = Front Right = GPIO13
// M2 = Rear Right  = GPIO15
// M3 = Rear Left   = GPIO14
// M4 = Front Left  = GPIO12
// =====================================================

#define MOTOR_1_PIN 13
#define MOTOR_2_PIN 15
#define MOTOR_3_PIN 14
#define MOTOR_4_PIN 12

// =====================================================
// ESC PWM RANGE
// =====================================================
#define MIN_THROTTLE_US 1000
#define MAX_THROTTLE_US 2000

// =====================================================
// API
// =====================================================
void motor_control_setup(void);
void motor_control_arm_escs(void);

void motor_control_set_speeds(
    uint16_t m1_us,
    uint16_t m2_us,
    uint16_t m3_us,
    uint16_t m4_us
);

uint16_t motor_control_get_speed(uint8_t motor_index);

#ifdef __cplusplus
}
#endif

#endif