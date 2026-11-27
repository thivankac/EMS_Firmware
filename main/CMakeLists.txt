idf_component_register(SRCS "battery.c" "wifi_app.c" "ssd1306.c" "energy_meter.c" "em_port.c" "rs485_port.c" "meter_log.c" "ems_dash.c" "main.c" "board.c"
                       INCLUDE_DIRS "."
                       REQUIRES jsy_mk333g esp_driver_gpio esp_driver_uart esp_driver_i2c spi_flash esp_psram esp_timer esp_wifi esp_event nvs_flash esp_netif esp_adc spiffs esp_http_server)
