idf_component_register(SRCS "main.c" "csi_stats.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_gpio esp_wifi esp_event esp_timer esp_hw_support
                                     console nvs_flash csi_test_protocol)
