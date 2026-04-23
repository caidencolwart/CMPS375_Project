idf_component_register(
    SRCS "src/crsf_radio.c"
    INCLUDE_DIRS "include"
    REQUIRES "esp_common" "driver" "freertos"
)
