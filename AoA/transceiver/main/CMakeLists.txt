# csi_stats.c (the per-second CSI checks) is shared with "CSI Testing".
set(CSI_TESTING_MAIN "${CMAKE_CURRENT_LIST_DIR}/../../../CSI Testing/transceiver/main")

idf_component_register(SRCS "main.c" "${CSI_TESTING_MAIN}/csi_stats.c"
                       INCLUDE_DIRS "." "${CSI_TESTING_MAIN}"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_wifi esp_event esp_timer esp_hw_support
                                     console nvs_flash csi_test_protocol csi_link)
