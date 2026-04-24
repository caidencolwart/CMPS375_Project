#include "crsf_radio.h"

#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>
#include <stdbool.h>
#include <stdint.h>

static const char *TAG = "CRSF_RADIO";

// =====================================================
// UART CONFIG
// =====================================================
#define CRSF_UART_NUM       UART_NUM_1
#define CRSF_UART_TX_PIN    GPIO_NUM_25
#define CRSF_UART_RX_PIN    GPIO_NUM_26
#define CRSF_UART_BAUD      420000
#define CRSF_UART_BUF_SIZE  1024

// =====================================================
// CRSF PROTOCOL
// =====================================================
#define CRSF_ADDRESS_RADIO      0xEA
#define CRSF_ADDRESS_TX         0xEE
#define CRSF_ADDRESS_FLIGHT     0xC8

#define CRSF_FRAMETYPE_CHANNELS 0x16

#define CRSF_MAX_FRAME          64
#define CRSF_FAILSAFE_MS        500

// =====================================================
// GLOBAL DATA
// =====================================================
static crsf_data_t crsf_data =
{
    .channels =
    {
        1500,1500,1000,1500,
        1500,1500,1500,1500,
        1500,1500,1500,1500,
        1500,1500,1500,1500
    },

    .frame_count = 0,
    .signal_lost = true
};

static TaskHandle_t crsf_task_handle = NULL;

// =====================================================
// CRC8 DVB-S2
// =====================================================
static uint8_t crsf_crc8(const uint8_t *ptr, uint8_t len)
{
    uint8_t crc = 0;

    while (len--)
    {
        crc ^= *ptr++;

        for (int i = 0; i < 8; i++)
        {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0xD5;
            else
                crc <<= 1;
        }
    }

    return crc;
}

// =====================================================
// 11-BIT CHANNEL UNPACKER
// =====================================================
static uint16_t get_11bit(const uint8_t *buf, int bit_pos)
{
    uint32_t value = 0;

    for (int i = 0; i < 3; i++)
        value |= ((uint32_t)buf[(bit_pos / 8) + i]) << (8 * i);

    value >>= (bit_pos % 8);

    return value & 0x07FF;
}

// =====================================================
// RAW CRSF -> PWM (1000-2000)
// =====================================================
static uint16_t crsf_to_us(uint16_t raw)
{
    // CRSF center ~992
    // Full range approx 172..1811
    int32_t out = 1000 + ((int32_t)raw * 1000) / 1984;

    if (out < 1000) out = 1000;
    if (out > 2000) out = 2000;

    return (uint16_t)out;
}

// =====================================================
// PARSE CHANNEL FRAME
// =====================================================
static void parse_channels(const uint8_t *payload)
{
    for (int ch = 0; ch < 16; ch++)
    {
        uint16_t raw = get_11bit(payload, ch * 11);
        crsf_data.channels[ch] = crsf_to_us(raw);
    }

    crsf_data.frame_count++;

    if (crsf_data.signal_lost)
        ESP_LOGI(TAG, "CRSF signal restored");

    crsf_data.signal_lost = false;
}

// =====================================================
// PARSE COMPLETE FRAME
// frame[0] = address
// frame[1] = length
// frame[2] = type
// frame[n-1] = crc
// =====================================================
static void parse_frame(uint8_t *frame, int total_len)
{
    if (total_len < 5)
        return;

    uint8_t length = frame[1];

    if (length + 2 != total_len)
        return;

    uint8_t type = frame[2];
    uint8_t crc_rx = frame[total_len - 1];

    uint8_t crc_calc = crsf_crc8(&frame[2], length - 1);

    if (crc_rx != crc_calc)
    {
        ESP_LOGW(TAG, "CRC fail");
        return;
    }

    if (type == CRSF_FRAMETYPE_CHANNELS)
    {
        parse_channels(&frame[3]);
    }
}

// =====================================================
// UART RX TASK
// =====================================================
static void crsf_uart_task(void *arg)
{
    uint8_t frame[CRSF_MAX_FRAME];
    int idx = 0;

    TickType_t last_ok =
        xTaskGetTickCount();

    while (1)
    {
        uint8_t byte;
        int len =
            uart_read_bytes(
                CRSF_UART_NUM,
                &byte,
                1,
                pdMS_TO_TICKS(10));

        if (len > 0)
        {
            // Waiting for address byte
            if (idx == 0)
            {
                if (byte != CRSF_ADDRESS_FLIGHT &&
                    byte != CRSF_ADDRESS_RADIO &&
                    byte != CRSF_ADDRESS_TX)
                {
                    continue;
                }
            }

            frame[idx++] = byte;

            // Got length byte?
            if (idx >= 2)
            {
                uint8_t expected = frame[1] + 2;

                if (expected > CRSF_MAX_FRAME)
                {
                    idx = 0;
                    continue;
                }

                if (idx >= expected)
                {
                    parse_frame(frame, expected);
                    idx = 0;
                    last_ok = xTaskGetTickCount();
                }
            }
        }

        // failsafe
        if ((xTaskGetTickCount() - last_ok) >
            pdMS_TO_TICKS(CRSF_FAILSAFE_MS))
        {
            if (!crsf_data.signal_lost)
            {
                crsf_data.signal_lost = true;
                ESP_LOGW(TAG, "CRSF signal lost");
            }
        }
    }
}

// =====================================================
// INIT
// =====================================================
void crsf_radio_radio(void)
{
    ESP_LOGI(TAG, "Init CRSF receiver");

    uart_config_t cfg =
    {
        .baud_rate = CRSF_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB
    };

    uart_driver_install(
        CRSF_UART_NUM,
        CRSF_UART_BUF_SIZE,
        0,
        0,
        NULL,
        0);

    uart_param_config(
        CRSF_UART_NUM,
        &cfg);

    uart_set_pin(
        CRSF_UART_NUM,
        CRSF_UART_TX_PIN,
        CRSF_UART_RX_PIN,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE);

    xTaskCreatePinnedToCore(
        crsf_uart_task,
        "crsf_task",
        4096,
        NULL,
        12,
        &crsf_task_handle,
        0);

    ESP_LOGI(TAG, "CRSF ready");
}

// =====================================================
// API
// =====================================================
const crsf_data_t *crsf_get_data(void)
{
    return &crsf_data;
}

float crsf_get_stick(uint8_t channel)
{
    if (channel > 3)
        return 0.0f;

    return ((float)crsf_data.channels[channel] - 1500.0f) / 500.0f;
}

uint16_t crsf_get_switch(uint8_t channel)
{
    if (channel >= 16)
        return 1500;

    return crsf_data.channels[channel];
}

bool crsf_is_armed(void)
{
    return (!crsf_data.signal_lost &&
            crsf_data.channels[4] > 1500);
}