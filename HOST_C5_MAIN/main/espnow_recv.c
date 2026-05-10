#include "espnow_recv.h"
#include "esp_now.h"
#include <string.h>

_Static_assert(sizeof(imu_packet_t) == 29, "imu_packet_t size mismatch!");

static imu_packet_t s_wrist_raw;
static bool s_wrist_online = false;

static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len == sizeof(imu_packet_t)) {
        memcpy(&s_wrist_raw, data, sizeof(imu_packet_t));
        s_wrist_online = true;
    }
}

void espnow_recv_init(void)
{
    extern void wifi_espnow_init(void);
    wifi_espnow_init();
    esp_now_register_recv_cb(recv_cb);
}

bool get_wrist_data(imu_packet_t *out) {
    if (!s_wrist_online) return false;
    memcpy(out, &s_wrist_raw, sizeof(imu_packet_t));
    return true;
}
