#include "communication.h"

#include "driver/spi_slave.h"
#include "driver/gpio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"

#include <string.h>
#include <stdbool.h>
#include <stdio.h>

static const char *TAG = "COMM";

// =====================================================
// STRING RX BUFFER SIZE
// Pi sends text like:
// "5.0 -2.5 1.2"
// = roll pitch yaw
// =====================================================
#define SPI_RX_SIZE 64

// =====================================================
// DMA SAFE BUFFERS
// =====================================================
WORD_ALIGNED_ATTR static char recv_buffer[SPI_RX_SIZE];
WORD_ALIGNED_ATTR static char send_buffer[SPI_RX_SIZE];

// =====================================================
// SHARED DATA
// =====================================================
static SemaphoreHandle_t data_mutex = NULL;

static pi_command_t latest_valid_command;
static bool command_available = false;

// =====================================================
// SPI LISTENER TASK
// =====================================================
static void spi_slave_task(void *arg)
{
    spi_slave_transaction_t t;
    memset(&t, 0, sizeof(t));

    t.length    = SPI_RX_SIZE * 8;
    t.tx_buffer = send_buffer;
    t.rx_buffer = recv_buffer;

    ESP_LOGI(TAG, "SPI listener started (STRING MODE)");

    while (1)
    {
        memset(recv_buffer, 0, sizeof(recv_buffer));

        esp_err_t ret =
            spi_slave_transmit(
                SPI3_HOST,
                &t,
                portMAX_DELAY);

        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "SPI transfer failed");
            continue;
        }

        // force null termination
        recv_buffer[SPI_RX_SIZE - 1] = '\0';

        if (strlen(recv_buffer) < 3)
        {
            continue;
        }

        float roll, pitch, yaw;

        // ==========================================
        // Parse string:
        // "roll pitch yaw"
        // Example:
        // "5.5 -2.0 0.8"
        // ==========================================
        int parsed =
            sscanf(recv_buffer,
                   "%f %f %f",
                   &roll,
                   &pitch,
                   &yaw);

        if (parsed != 3)
        {
            ESP_LOGW(TAG, "Bad packet: %s", recv_buffer);
            continue;
        }

        // ==========================================
        // STORE VALUES
        // ==========================================
        if (xSemaphoreTake(data_mutex,
                           pdMS_TO_TICKS(5)) == pdTRUE)
        {
            latest_valid_command.start_byte = 0xAA;
            latest_valid_command.roll       = roll;
            latest_valid_command.pitch      = pitch;
            latest_valid_command.yaw        = yaw;
            latest_valid_command.checksum   = 0;

            command_available = true;

            xSemaphoreGive(data_mutex);
        }

        ESP_LOGI(TAG,
                 "RX R=%.2f P=%.2f Y=%.2f",
                 roll,
                 pitch,
                 yaw);
    }
}

// =====================================================
// INIT
// =====================================================
void communication_init(void)
{
    ESP_LOGI(TAG, "Init SPI slave (STRING MODE)");

    memset(recv_buffer, 0, sizeof(recv_buffer));
    memset(send_buffer, 0, sizeof(send_buffer));
    memset(&latest_valid_command, 0, sizeof(latest_valid_command));

    data_mutex = xSemaphoreCreateMutex();

    if (data_mutex == NULL)
    {
        ESP_LOGE(TAG, "Mutex create failed");
        return;
    }

    // ==========================================
    // BUS CONFIG
    // ==========================================
    spi_bus_config_t buscfg = {
        .mosi_io_num     = SPI_MOSI_PIN,
        .miso_io_num     = SPI_MISO_PIN,
        .sclk_io_num     = SPI_SCLK_PIN,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = SPI_RX_SIZE,
    };

    // ==========================================
    // SLAVE CONFIG
    // ==========================================
    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = SPI_CS_PIN,
        .queue_size = 3,
        .flags = 0,
    };

    gpio_set_pull_mode(SPI_MOSI_PIN, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(SPI_SCLK_PIN, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(SPI_CS_PIN,   GPIO_PULLUP_ONLY);

    esp_err_t ret =
        spi_slave_initialize(
            SPI3_HOST,
            &buscfg,
            &slvcfg,
            SPI_DMA_CH_AUTO);

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "SPI init failed (%d)", ret);
        return;
    }

    xTaskCreatePinnedToCore(
        spi_slave_task,
        "spi_slave_task",
        4096,
        NULL,
        10,
        NULL,
        0);

    ESP_LOGI(TAG, "SPI ready");
}

// =====================================================
// GET LATEST COMMAND
// =====================================================
bool communication_get_latest_cmd(pi_command_t *cmd_out)
{
    if (cmd_out == NULL)
        return false;

    if (!command_available)
        return false;

    if (xSemaphoreTake(data_mutex, 0) == pdTRUE)
    {
        memcpy(cmd_out,
               &latest_valid_command,
               sizeof(pi_command_t));

        xSemaphoreGive(data_mutex);
        return true;
    }

    return false;
}