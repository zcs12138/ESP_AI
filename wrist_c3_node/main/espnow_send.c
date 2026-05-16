#include <string.h>
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "espnow_send.h"

static const char *TAG = "ESPNOW_SEND";

static uint8_t host_mac[6] = {0xD0,0xCF,0x13,0xE2,0x77,0x10};

void espnow_send_init(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Set channel — must match C5's AP channel (iPhone hotspot = usually ch 6) */
    ESP_ERROR_CHECK(esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE));

    ESP_ERROR_CHECK(esp_now_init());

    esp_now_peer_info_t peerInfo = {0};
    memcpy(peerInfo.peer_addr, host_mac, 6);
    peerInfo.channel = 6;
    peerInfo.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peerInfo));

    printf("ESP-NOW SEND INIT OK (channel 1)\n");
}

void espnow_send_imu(imu_packet_t *pkt)
{
    esp_now_send(host_mac, (uint8_t *)pkt, sizeof(imu_packet_t));
}
