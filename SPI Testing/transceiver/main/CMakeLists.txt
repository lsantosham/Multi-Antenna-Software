idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES driver esp_timer esp_hw_support spi_test_protocol)
