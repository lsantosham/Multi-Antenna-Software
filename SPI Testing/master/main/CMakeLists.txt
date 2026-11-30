idf_component_register(SRCS "main.c" "bus.c" "tests.c" "leds.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_spi esp_driver_gpio console esp_timer spi_test_protocol)
