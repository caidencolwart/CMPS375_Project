#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "string.h"
#include "commander.h"
#include "log.h" // Crazyflie logging (optional but helpful)

// Adjust pins to match your ESP32 wiring to the Pi
#define PI_UART_NUM      UART_NUM_2
#define PI_TXD_PIN       17
#define PI_RXD_PIN       16
#define RX_BUF_SIZE      1024

// Speed in meters per second
#define TRACKING_SPEED   0.5f 

void pi_vision_task(void *pvParameters) {
    // 1. Configure the ESP32 UART
    uart_config_t uart_config = {
        .baud_rate = 115200, // Must match Python's serial baud rate
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    
    uart_param_config(PI_UART_NUM, &uart_config);
    uart_set_pin(PI_UART_NUM, PI_TXD_PIN, PI_RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(PI_UART_NUM, RX_BUF_SIZE, 0, 0, NULL, 0);

    uint8_t data[RX_BUF_SIZE];
    int failsafe_counter = 0;

    while (1) {
        // Wait for data. Timeout after ~50ms.
        int len = uart_read_bytes(PI_UART_NUM, data, sizeof(data) - 1, pdMS_TO_TICKS(50));
        
        setpoint_t setpoint;
        memset(&setpoint, 0, sizeof(setpoint));
        
        // We want to control X/Y velocity, but let the drone manage its own Z (Altitude) and Yaw
        setpoint.mode.x = modeVelocity;
        setpoint.mode.y = modeVelocity;
        setpoint.mode.z = modeDisable; // Assuming altitude is handled by an RC or altitude hold mode
        setpoint.mode.yaw = modeDisable;

        if (len > 0) {
            failsafe_counter = 0; // Reset failsafe because we got a heartbeat
            data[len] = '\0';
            
            // Grab the last character in the buffer to get the most recent command
            char command = data[len - 1]; 
            
            if (command == '\n' && len > 1) {
                command = data[len - 2]; // Handle newline characters from Python's print()
            }

            switch(command) {
                case 'F': setpoint.velocity.x = TRACKING_SPEED;  setpoint.velocity.y = 0.0f; break;
                case 'B': setpoint.velocity.x = -TRACKING_SPEED; setpoint.velocity.y = 0.0f; break;
                case 'L': setpoint.velocity.x = 0.0f; setpoint.velocity.y = TRACKING_SPEED;  break;
                case 'R': setpoint.velocity.x = 0.0f; setpoint.velocity.y = -TRACKING_SPEED; break;
                case 'S': setpoint.velocity.x = 0.0f; setpoint.velocity.y = 0.0f; break;
                default:  setpoint.velocity.x = 0.0f; setpoint.velocity.y = 0.0f; break;
            }

            // Priority 3 for offboard control
            commanderSetSetpoint(&setpoint, 3); 

        } else {
            // Failsafe: If we haven't heard from the Pi in 10 loops (0.5 seconds)
            failsafe_counter++;
            if (failsafe_counter > 10) {
                setpoint.velocity.x = 0.0f;
                setpoint.velocity.y = 0.0f;
                commanderSetSetpoint(&setpoint, 3); // Force a hover
                failsafe_counter = 10; // Prevent overflow
            }
        }
    }
}

// Function to kick off the task
void pi_vision_init(void) {
    xTaskCreate(pi_vision_task, "pi_vision_task", 4096, NULL, 5, NULL);
}