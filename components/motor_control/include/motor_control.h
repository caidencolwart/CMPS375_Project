#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// MOTOR OUTPUT PINS
// F450 X FRAME
//
// M1 = Front Right   (CW)
// M2 = Rear Right    (CCW)
// M3 = Rear Left     (CW)
// M4 = Front Left    (CCW)
// =====================================================
#define MOTOR_1_PIN 13
#define MOTOR_2_PIN 15
#define MOTOR_3_PIN 14
#define MOTOR_4_PIN 12

// =====================================================
// ESC SIGNAL RANGE (microseconds)
// =====================================================
#define MIN_THROTTLE_US 1000
#define MAX_THROTTLE_US 2000

// =====================================================
// INIT PWM OUTPUTS
// =====================================================
void motor_control_setup(void);

// =====================================================
// SEND LOW THROTTLE FOR ESC ARMING
// Call once at boot
// =====================================================
void motor_control_arm_escs(void);

// =====================================================
// SET ALL FOUR MOTOR OUTPUTS
// Values automatically clamped 1000..2000
// =====================================================
void motor_control_set_speeds(
    uint16_t m1_us,
    uint16_t m2_us,
    uint16_t m3_us,
    uint16_t m4_us
);

// =====================================================
// READ CURRENT MOTOR OUTPUT
// index = 0..3
// =====================================================
uint16_t motor_control_get_speed(uint8_t motor_index);

#ifdef __cplusplus
}
#endif

#endif