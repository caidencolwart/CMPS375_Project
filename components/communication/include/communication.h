#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// ESP32 SPI SLAVE PINS (VSPI / SPI3)
// Change these if rewired
// =====================================================
#define SPI_MOSI_PIN 23
#define SPI_MISO_PIN 19
#define SPI_SCLK_PIN 18
#define SPI_CS_PIN   5

// =====================================================
// PI COMMAND DATA
// Pi sends STRING over SPI:
//
// "roll pitch yaw"
//
// Example:
// "5.5 -2.0 0.8"
//
// Parsed and stored here.
// =====================================================
typedef struct
{
    uint8_t start_byte;   // always set to 0xAA internally

    float roll;
    float pitch;
    float yaw;

    uint8_t checksum;     // unused in string mode

} pi_command_t;

// =====================================================
// INIT SPI COMMUNICATION
// =====================================================
void communication_init(void);

// =====================================================
// GET MOST RECENT COMMAND
//
// Returns true if valid command available
// =====================================================
bool communication_get_latest_cmd(pi_command_t *cmd_out);

#ifdef __cplusplus
}
#endif

#endif // COMMUNICATION_H