#ifndef US_SENSORS_H
#define US_SENSORS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// HC-SR04 / ULTRASONIC SENSOR CONFIG
// =====================================================

// Trigger output pin
#define US_TRIG_PIN 21

// Echo input pin
#define US_ECHO_PIN 22

// Maximum trusted reading (cm)
#define US_MAX_DISTANCE_CM 400.0f

// =====================================================
// INIT SENSOR TASK + ISR
// =====================================================
void us_sensor_init(void);

// =====================================================
// GET MOST RECENT FILTERED DISTANCE (cm)
// =====================================================
float us_sensor_get_distance_cm(void);

// =====================================================
// TRUE IF LAST READING WAS VALID
// =====================================================
bool us_sensor_is_valid(void);

#ifdef __cplusplus
}
#endif

#endif