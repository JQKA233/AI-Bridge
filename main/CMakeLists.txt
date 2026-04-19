idf_component_register(
    SRCS "main.c" "vl53l1x.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2c esp_driver_gpio
)