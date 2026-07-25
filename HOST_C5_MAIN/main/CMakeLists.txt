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
        "cn_font.c"
        "audio_out.c"
        "tts_client.c"
        "motion_template.c"
        "scoring.c"
        # esp_board_manager generated board config (from idf.py bmgr)
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/gen_bmgr_codes/gen_board_info.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/gen_bmgr_codes/gen_board_periph_config.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/gen_bmgr_codes/gen_board_periph_handles.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/gen_bmgr_codes/gen_board_device_config.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/gen_bmgr_codes/gen_board_device_handles.c"
        # Board-specific device factory entry (setup_device.c)
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/esp_SensairShuttle/setup_device.c"

    INCLUDE_DIRS
        "."
        "${CMAKE_CURRENT_SOURCE_DIR}/../components/esp_SensairShuttle"
        # esp_board_manager peripheral/device subdirectories (for generated board config files)
        "${CMAKE_CURRENT_SOURCE_DIR}/../managed_components/espressif__esp_board_manager/peripherals/periph_gpio"
        "${CMAKE_CURRENT_SOURCE_DIR}/../managed_components/espressif__esp_board_manager/peripherals/periph_i2c"
        "${CMAKE_CURRENT_SOURCE_DIR}/../managed_components/espressif__esp_board_manager/peripherals/periph_spi"
        "${CMAKE_CURRENT_SOURCE_DIR}/../managed_components/espressif__esp_board_manager/devices/dev_display_lcd"
        "${CMAKE_CURRENT_SOURCE_DIR}/../managed_components/espressif__esp_board_manager/devices/dev_lcd_touch_i2c"
        "${CMAKE_CURRENT_SOURCE_DIR}/../managed_components/espressif__esp_board_manager/devices/dev_audio_codec"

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
        esp_board_manager
        bmi270_sensor
        i2c_bus
        esp_http_client
        json
        esp_lcd_ili9341
        esp_lcd_touch
)

target_link_libraries(${COMPONENT_LIB} m)
target_compile_options(${COMPONENT_LIB} INTERFACE -Wno-missing-field-initializers)
