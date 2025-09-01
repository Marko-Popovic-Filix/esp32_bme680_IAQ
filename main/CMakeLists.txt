idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES sensor_iaq bsec2 bme68x nvs_flash esp_timer driver
)
