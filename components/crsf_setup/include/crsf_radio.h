#ifndef CRSF_RADIO_H
#define CRSF_RADIO_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief CRSF receiver channel data
 */
typedef struct {
    uint16_t channels[16];  // 16 RC channels (1000-2000us)
    uint8_t frame_count;
    bool signal_lost;
} crsf_data_t;

/**
 * @brief Initialize CRSF radio receiver
 * - UART1: RX on GPIO26, TX on GPIO25
 * - Baud: 420000
 * - Parses Extended Header Mode (CRSF protocol v3)
 */
void crsf_radio_radio(void);

/**
 * @brief Get current CRSF receiver data
 * @return Pointer to CRSF data structure
 */
const crsf_data_t *crsf_get_data(void);

/**
 * @brief Get normalized stick value (channel 0-3)
 * @param channel Channel index (0=roll, 1=pitch, 2=throttle, 3=yaw)
 * @return Normalized value -1.0 to 1.0
 */
float crsf_get_stick(uint8_t channel);

/**
 * @brief Get switch position (channel 4-15)
 * @param channel Switch channel index (4-15)
 * @return Switch position (1000-2000us)
 */
uint16_t crsf_get_switch(uint8_t channel);

/**
 * @brief Check if receiver has valid signal
 * @return true if signal is active, false if lost
 */
bool crsf_is_armed(void);

#endif // CRSF_RADIO_H
