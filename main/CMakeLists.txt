idf_component_register(
    SRCS "main.c" "windcon_modbus.c" "flash_log.c" "tcu_clock.c" "web_ap.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES freertos esp_driver_gpio esp_driver_uart esp_partition
                  esp_timer esp_system spi_flash fatfs
                  nvs_flash esp_wifi esp_netif esp_event esp_http_server
)
