idf_component_register(SRCS "main.cpp" "lcd_port.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES Jet esp_lcd esp_driver_spi esp_driver_gpio esp_timer esp_psram nvs_flash)
# Jet requires C++17
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
