idf_component_register(SRCS "rgb7_test_main.c"
                       PRIV_REQUIRES esp_lcd esp_driver_i2c esp_driver_gpio esp_timer esp_psram fatfs sdmmc esp_driver_sdspi vfs esp_driver_rmt esp_driver_uart esp_driver_twai esp_wifi esp_netif esp_event nvs_flash)
