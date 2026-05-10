idf_component_register(
    SRCS
        "main.c"
        "imu_host.c"
        "wifi_espnow_init.c"
        "espnow_recv.c"
        "state_machine.c"
        "mahony.c"
        "fusion.c"
        "gesture_recognize.c"
        "llm_client.c"
        "display.cpp"
        "ui.cpp"

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_wifi
        esp_event
        esp_netif
        nvs_flash
        esp_driver_gpio
        esp_driver_i2c
        esp_timer
        esp_driver_spi
        esp_lcd
        esp_lvgl_port
        bmi270_sensor
        i2c_bus
        esp_http_client
        json
)

target_link_libraries(${COMPONENT_LIB} m)
