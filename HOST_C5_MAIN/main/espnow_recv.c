#include "espnow_recv.h"
#include "esp_now.h"
#include "wifi_espnow_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

_Static_assert(sizeof(imu_packet_t) == 29, "imu_packet_t size mismatch!");

static imu_packet_t s_wrist_raw;
static bool s_wrist_online = false;
static portMUX_TYPE s_wrist_mux = portMUX_INITIALIZER_UNLOCKED;

static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len == sizeof(imu_packet_t)) {
        portENTER_CRITICAL(&s_wrist_mux);
        memcpy(&s_wrist_raw, data, sizeof(imu_packet_t));
        s_wrist_online = true;
        portEXIT_CRITICAL(&s_wrist_mux);
    }
}

void espnow_recv_init(void)
{
    wifi_espnow_init();
    esp_now_register_recv_cb(recv_cb);
}

bool get_wrist_data(imu_packet_t *out) {
    if (!s_wrist_online) return false;
    portENTER_CRITICAL(&s_wrist_mux);
    memcpy(out, &s_wrist_raw, sizeof(imu_packet_t));
    portEXIT_CRITICAL(&s_wrist_mux);
    return true;
}
