#include "espnow_recv.h"
#include "esp_now.h"
#include "wifi_espnow_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include <string.h>

_Static_assert(sizeof(imu_packet_t) == 29, "imu_packet_t size mismatch!");

static imu_packet_t s_wrist_raw;
static bool s_wrist_online = false;
static int64_t s_wrist_last_rx_us = 0;
static portMUX_TYPE s_wrist_mux = portMUX_INITIALIZER_UNLOCKED;

#define WRIST_PACKET_TIMEOUT_US (250 * 1000)

static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    if (data && len == sizeof(imu_packet_t) && data[0] == NODE_ID_WRIST) {
        portENTER_CRITICAL(&s_wrist_mux);
        memcpy(&s_wrist_raw, data, sizeof(imu_packet_t));
        s_wrist_online = true;
        s_wrist_last_rx_us = esp_timer_get_time();
        portEXIT_CRITICAL(&s_wrist_mux);
    }
}

void espnow_recv_init(void)
{
    wifi_espnow_init();
    esp_now_register_recv_cb(recv_cb);
}

bool get_wrist_data(imu_packet_t *out) {
    if (!out) return false;
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_wrist_mux);
    bool fresh = s_wrist_online &&
                 (now_us - s_wrist_last_rx_us <= WRIST_PACKET_TIMEOUT_US);
    if (fresh) memcpy(out, &s_wrist_raw, sizeof(imu_packet_t));
    portEXIT_CRITICAL(&s_wrist_mux);
    return fresh;
}
