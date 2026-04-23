#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =====================================================
// ESP32 SPI SLAVE PINS (VSPI / SPI3)
// Change if rewired
// =====================================================
#define SPI_MOSI_PIN 23
#define SPI_MISO_PIN 19
#define SPI_SCLK_PIN 18
#define SPI_CS_PIN   5

// =====================================================
// COMMAND FROM PI (3-axis control only)
// =====================================================
typedef struct __attribute__((packed))
{
    uint8_t start_byte;   // must be 0xAA

    float roll;
    float pitch;
    float yaw;

    uint8_t checksum;
} pi_command_t;

// =====================================================
// START SPI COMMUNICATION TASK
// =====================================================
void communication_init(void);

// =====================================================
// GET LATEST VALID PI COMMAND
// Returns true if packet available
// =====================================================
bool communication_get_latest_cmd(pi_command_t *cmd_out);

#ifdef __cplusplus
}
#endif

#endif