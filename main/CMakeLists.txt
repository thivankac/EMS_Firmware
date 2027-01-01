idf_component_register(SRCS "ocpp_profiles.c" "nmc_ocv_lut.c" "ocpp_client.cpp" "ocpp_profiles.c" "can_bus.c" "app_config.c" "modem_4g.c" "battery.c" "wifi_app.c" "ssd1306.c" "energy_meter.c" "em_port.c" "rs485_port.c" "meter_log.c" "log_manager.c" "ems_dash.c" "main.c" "board.c"
                       INCLUDE_DIRS "."
                       REQUIRES jsy_mk333g esp_driver_gpio esp_driver_uart esp_driver_i2c esp_driver_twai spi_flash esp_psram esp_timer esp_wifi esp_event nvs_flash esp_netif esp_adc spiffs esp_http_server tcp_transport mbedtls bblanchon__arduinojson)
