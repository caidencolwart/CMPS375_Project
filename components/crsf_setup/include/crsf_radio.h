#ifndef CRSF_RADIO_H
#define CRSF_RADIO_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// CHANNEL INDEXES
// =====================================================
#define CRSF_CH_ROLL      0
#define CRSF_CH_PITCH     1
#define CRSF_CH_THROTTLE  2
#define CRSF_CH_YAW       3
#define CRSF_CH_ARM       4

// =====================================================
// RECEIVER DATA
// channels[] values are PWM-style microseconds:
// 1000 = low
// 1500 = center
// 2000 = high
// =====================================================
typedef struct
{
    uint16_t channels[16];
    uint32_t frame_count;
    bool signal_lost;

} crsf_data_t;

// =====================================================
// INIT
// UART1
// RX = GPIO26
// TX = GPIO25
// BAUD = 420000
// =====================================================
void crsf_radio_radio(void);

// =====================================================
// GET RAW DATA
// =====================================================
const crsf_data_t *crsf_get_data(void);

// =====================================================
// GET STICK INPUT
// channels 0..3 only
//
// Roll / Pitch / Yaw:
//   -1.0 to +1.0
//
// Throttle:
//   0.0 to 1.0
// =====================================================
float crsf_get_stick(uint8_t channel);

// =====================================================
// GET AUX SWITCH CHANNEL
// =====================================================
uint16_t crsf_get_switch(uint8_t channel);

// =====================================================
// ARM STATUS
// true when:
//  - signal valid
//  - CH5 > 1500
// =====================================================
bool crsf_is_armed(void);

#ifdef __cplusplus
}
#endif

#endif // CRSF_RADIO_H