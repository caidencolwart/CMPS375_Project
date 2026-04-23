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

#define SPI_RX_SIZE 64

// =====================================================
// BUFFERS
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
// SPI TASK
// =====================================================
static void spi_slave_task(void *arg)
{
    spi_slave_transaction_t t;
    memset(&t, 0, sizeof(t));

    t.length = SPI_RX_SIZE * 8;
    t.tx_buffer = send_buffer;
    t.rx_buffer = recv_buffer;

    ESP_LOGI(TAG, "SPI listener started (ROLL/PITCH/YAW MODE)");

    while (1)
    {
        esp_err_t ret = spi_slave_transmit(SPI3_HOST, &t, portMAX_DELAY);

        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "SPI transfer failed");
            continue;
        }

        // =================================================
        // Ensure string safety
        // =================================================
        recv_buffer[SPI_RX_SIZE - 1] = '\0';
        char *msg = recv_buffer;

        // =================================================
        // PARSE: ROLL PITCH YAW
        // =================================================
        int roll = 1500;
        int pitch = 1500;
        int yaw = 1500;

        int parsed = sscanf(msg, "%d %d %d",
                            &roll,
                            &pitch,
                            &yaw);

        if (parsed != 3)
        {
            ESP_LOGW(TAG, "Bad packet (parse failed): %s", msg);
            continue;
        }

        // =================================================
        // STORE COMMAND
        // =================================================
        if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            memcpy(&latest_valid_command,
            &recv_buffer,
            sizeof(pi_command_t));

            command_available = true;

            xSemaphoreGive(data_mutex);
        }

        // Debug output
        ESP_LOGI(TAG, "RX: R=%d P=%d Y=%d",
                 roll, pitch, yaw);
    }
}

// =====================================================
// INIT
// =====================================================
void communication_init(void)
{
    ESP_LOGI(TAG, "Init SPI slave (3-CHANNEL MODE)");

    memset(recv_buffer, 0, sizeof(recv_buffer));
    memset(send_buffer, 0, sizeof(send_buffer));
    memset(&latest_valid_command, 0, sizeof(latest_valid_command));

    data_mutex = xSemaphoreCreateMutex();

    if (data_mutex == NULL)
    {
        ESP_LOGE(TAG, "Mutex create failed");
        return;
    }

    // =================================================
    // SPI BUS CONFIG
    // =================================================
    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_MOSI_PIN,
        .miso_io_num = SPI_MISO_PIN,
        .sclk_io_num = SPI_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_RX_SIZE,
    };

    // =================================================
    // SLAVE CONFIG
    // =================================================
    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = SPI_CS_PIN,
        .queue_size = 3,
        .flags = 0,
    };

    gpio_set_pull_mode(SPI_MOSI_PIN, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(SPI_SCLK_PIN, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(SPI_CS_PIN, GPIO_PULLUP_ONLY);

    esp_err_t ret = spi_slave_initialize(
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

    ESP_LOGI(TAG, "SPI ready (ROLL/PITCH/YAW ACTIVE)");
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