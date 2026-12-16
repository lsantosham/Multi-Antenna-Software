idf_component_register(SRCS "main.c" "stream_frame.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_spi esp_driver_gpio esp_driver_usb_serial_jtag console esp_timer csi_link)
