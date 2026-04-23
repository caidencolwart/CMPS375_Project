#include "sensors.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

bool sensorsAreCalibrated(void) { 
    return true; 
}

void sensorsWaitDataReady(void) { 
    vTaskDelay(pdMS_TO_TICKS(1)); 
}

void sensorsAcquire(sensorData_t *sensors, const uint32_t tick) {
    sensors->acc.x = 0.0f; sensors->acc.y = 0.0f; sensors->acc.z = 1.0f; 
    sensors->gyro.x = 0.0f; sensors->gyro.y = 0.0f; sensors->gyro.z = 0.0f;
    sensors->baro.pressure = 1013.25f; sensors->baro.temperature = 25.0f; sensors->baro.asl = 0.0f; 
}

// Changed to bool and returning true
bool sensorsReadAcc(Axis3f *acc) { 
    acc->x = 0.0f; acc->y = 0.0f; acc->z = 1.0f; 
    return true;
}

// Changed to bool and returning true
bool sensorsReadGyro(Axis3f *gyro) { 
    gyro->x = 0.0f; gyro->y = 0.0f; gyro->z = 0.0f; 
    return true;
}

void sensorsSetAccMode(accModes accMode) { 
    // Empty
}