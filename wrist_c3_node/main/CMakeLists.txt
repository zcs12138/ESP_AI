idf_component_register(
    SRCS  "main.c"
          "mpu6500.c"
          "espnow_send.c"

    INCLUDE_DIRS "."

    REQUIRES
        esp_wifi
        nvs_flash
        esp_event
        esp_netif
        driver
)