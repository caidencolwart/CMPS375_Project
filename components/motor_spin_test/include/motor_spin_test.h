#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initializes motors and ESCs (if needed)
 */
void motor_control_init(void);

/**
 * Simple test routine: spins motors in sequence or at fixed throttle
 */
void motor_spin_test_start(void);

#ifdef __cplusplus
}
#endif