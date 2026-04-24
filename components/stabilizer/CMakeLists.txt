idf_component_register(
    SRCS "src/stabilizer.c"
    INCLUDE_DIRS "include"
    REQUIRES mpu9250 esp_timer
)