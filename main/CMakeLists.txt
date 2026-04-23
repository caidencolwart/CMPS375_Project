idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES communication crsf_setup motor_control crazyflie mpu9250 us_sensors nvs_flash control_loop
                    )
