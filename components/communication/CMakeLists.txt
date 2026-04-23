idf_component_register(
    SRCS "src/communication.c"
    INCLUDE_DIRS "include"
    REQUIRES "esp_common" "driver" "freertos"
)