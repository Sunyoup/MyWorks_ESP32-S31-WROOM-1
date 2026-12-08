idf_component_register(SRCS "relay_ui_main.c" "wifi_web.c"
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES "index.html"
                       PRIV_REQUIRES esp_lcd esp_driver_i2c esp_driver_gpio esp_driver_uart esp_timer esp_psram
                                     esp_wifi esp_netif esp_event nvs_flash esp_http_server)
