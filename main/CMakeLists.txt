idf_component_register(SRCS "gay.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_wifi nvs_flash esp_driver_spi esp_driver_gpio)