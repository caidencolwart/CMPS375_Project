#include "crsf_radio.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "CRSF_RADIO";

#define CRSF_UART_NUM UART_NUM_1
#define CRSF_UART_TX_PIN GPIO_NUM_25
#define CRSF_UART_RX_PIN GPIO_NUM_26
#define CRSF_UART_BAUD 420000
#define CRSF_UART_BUF_SIZE 1024

// CRSF constants
#define CRSF_MAX_FRAME_LEN 64
#define CRSF_FRAME_SIZE_MAX 64
#define CRSF_FRAME_CHANNELS_INDEX 6
#define CRSF_HZ 200

static crsf_data_t crsf_data = {
    .channels = {1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500,
                 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500},
    .frame_count = 0,
    .signal_lost = true,
};

static QueueHandle_t uart_queue = NULL;
static TaskHandle_t crsf_task_handle = NULL;

static void crsf_parse_frame(uint8_t *buf, int len) {
    if (len < 24) return;

    const uint8_t *payload = NULL;
    int payload_index = -1;

    if (buf[2] == 0x16 && len >= 24) {
        // Standard CRSF RC channels frame
        payload = &buf[3];
        payload_index = 3;
    } else if (len >= 26 && buf[5] == 0x16) {
        // Extended-header CRSF RC channels frame
        payload = &buf[6];
        payload_index = 6;
    } else {
        ESP_LOGW(TAG, "Unexpected CRSF frame header: len=%d b0=0x%02X b1=%d b2=0x%02X b5=0x%02X",
                 len, buf[0], buf[1], buf[2], buf[5]);
        return;
    }

    ESP_LOGD(TAG, "CRSF frame detected: len=%d type=0x%02X payload_index=%d", len, buf[payload_index - 1], payload_index);
    ESP_LOGD(TAG, "CRSF raw header: %02X %02X %02X %02X %02X %02X",
             buf[0], buf[1], buf[2], buf[3], buf[4], buf[5]);

    // CRSF RC Channels frame structure (11 bytes of channel data)
    uint8_t channel_data[11];
    memcpy(channel_data, payload, 11);

    bool restored = crsf_data.signal_lost;
    if (restored) {
        ESP_LOGI(TAG, "CRSF signal restored");
    }

    // Decode 11 bytes (88 bits) into 8 channels (11 bits each)
    crsf_data.channels[0] = ((channel_data[0] | (channel_data[1] << 8)) & 0x7FF);
    crsf_data.channels[1] = (((channel_data[1] >> 3) | (channel_data[2] << 5)) & 0x7FF);
    crsf_data.channels[2] = (((channel_data[2] >> 6) | (channel_data[3] << 2) | (channel_data[4] << 10)) & 0x7FF);
    crsf_data.channels[3] = (((channel_data[4] >> 1) | (channel_data[5] << 7)) & 0x7FF);
    crsf_data.channels[4] = (((channel_data[5] >> 4) | (channel_data[6] << 4)) & 0x7FF);
    crsf_data.channels[5] = (((channel_data[6] >> 7) | (channel_data[7] << 1) | (channel_data[8] << 9)) & 0x7FF);
    crsf_data.channels[6] = (((channel_data[8] >> 2) | (channel_data[9] << 6)) & 0x7FF);
    crsf_data.channels[7] = (((channel_data[9] >> 5) | (channel_data[10] << 3)) & 0x7FF);
    
    // Convert 0-2047 to 1000-2000us (center at 1024)
    for (int i = 0; i < 8; i++) {
        crsf_data.channels[i] = (crsf_data.channels[i] * 988 / 2048) + 1000;
    }
    
    crsf_data.signal_lost = false;
    crsf_data.frame_count++;
    ESP_LOGD(TAG, "CRSF frame parsed #%d: ch0=%d ch1=%d ch2=%d ch3=%d ch4=%d", crsf_data.frame_count,
             crsf_data.channels[0], crsf_data.channels[1], crsf_data.channels[2], crsf_data.channels[3], crsf_data.channels[4]);
}

static void crsf_uart_task(void *arg) {
    static uint8_t buffer[CRSF_FRAME_SIZE_MAX];
    static int buf_idx = 0;
    uint8_t data;
    TickType_t last_frame = xTaskGetTickCount();
    
    while (1) {
        int len = uart_read_bytes(CRSF_UART_NUM, &data, 1, 10);
        
        if (len > 0) {
            buffer[buf_idx] = data;
            buf_idx++;
            
            // Check for frame boundary (address byte)
            if (buf_idx > 1 && buffer[0] != 0xC8) {
                buf_idx = 0;
                continue;
            }
            
            // Check for complete frame (length byte + payload + crc)
            if (buf_idx >= 2 && buf_idx >= (buffer[1] + 2)) {
                ESP_LOGD(TAG, "Complete CRSF packet received: len=%d", buf_idx);
                crsf_parse_frame(buffer, buf_idx);
                buf_idx = 0;
                last_frame = xTaskGetTickCount();
            }
        } else {
            // Check for signal loss (no frame in 1 second)
            if (xTaskGetTickCount() - last_frame > 1000) {
                if (!crsf_data.signal_lost) {
                    crsf_data.signal_lost = true;
                    ESP_LOGW(TAG, "CRSF signal lost");
                }
            }
        }
    }
}

void crsf_radio_radio(void) {
    ESP_LOGI(TAG, "Initializing CRSF receiver (420000 baud)");
    
    // Configure UART
    uart_config_t uart_config = {
        .baud_rate = CRSF_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    
    uart_param_config(CRSF_UART_NUM, &uart_config);
    uart_set_pin(CRSF_UART_NUM, CRSF_UART_TX_PIN, CRSF_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(CRSF_UART_NUM, CRSF_UART_BUF_SIZE, 0, 0, NULL, 0);
    
    // Create CRSF parsing task
    xTaskCreate(crsf_uart_task, "crsf_task", 2048, NULL, 10, &crsf_task_handle);
    
    ESP_LOGI(TAG, "CRSF receiver initialized");
}

const crsf_data_t *crsf_get_data(void) {
    return &crsf_data;
}

float crsf_get_stick(uint8_t channel) {
    if (channel > 3) return 0.0f;
    uint16_t val = crsf_data.channels[channel];
    // Convert 1000-2000 to -1.0 to 1.0
    return (float)(val - 1500) / 500.0f;
}

uint16_t crsf_get_switch(uint8_t channel) {
    if (channel < 4 || channel > 15) return 1500;
    return crsf_data.channels[channel];
}

bool crsf_is_armed(void) {
    return !crsf_data.signal_lost && crsf_data.channels[4] > 1500; // Arm switch on channel 5
}
