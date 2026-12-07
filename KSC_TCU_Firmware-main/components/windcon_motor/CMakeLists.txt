idf_component_register(
    SRCS "windcon_motor.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos driver esp_driver_uart esp_timer board_config bms_rs485_mux
)

