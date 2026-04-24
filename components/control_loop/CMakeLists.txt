idf_component_register(SRCS "src/control_loop.c"
                       INCLUDE_DIRS "include"
                       REQUIRES driver esp_timer crsf_setup motor_control crazyflie mpu9250 us_sensors communication stabilizer
                       )