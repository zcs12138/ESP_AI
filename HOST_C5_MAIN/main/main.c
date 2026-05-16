#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"

#include "esp_board_manager.h"
#include "imu_host.h"
#include "espnow_recv.h"
#include "wifi_espnow_init.h"
#include "state_machine.h"
#include "fusion.h"
#include "data_type.h"
#include "display.h"
#include "ui.h"
#include "llm_client.h"

static const char *TAG = "APP";

/* imu_fused_t → imu_packet_t 转换（给 fusion_update 用） */
static void fused_to_packet(const imu_fused_t *f, imu_packet_t *p)
{
    p->node_id   = NODE_ID_WAIST;
    p->timestamp = 0;
    p->ax = f->ax;  p->ay = f->ay;  p->az = f->az;
    p->gx = f->gx;  p->gy = f->gy;  p->gz = f->gz;
}

void app_main(void)
{
    imu_fused_t  waist_raw;
    imu_packet_t wrist_raw;
    imu_packet_t waist_pkt;
    imu_fused_t  waist_fused;
    imu_fused_t  wrist_fused;
    motion_state_t motion;

    memset(&waist_raw,   0, sizeof(waist_raw));
    memset(&wrist_raw,   0, sizeof(wrist_raw));
    memset(&waist_fused, 0, sizeof(waist_fused));
    memset(&wrist_fused, 0, sizeof(wrist_fused));

    /* WiFi + ESP-NOW + ESP-NOW recv init (espnow_recv_init calls wifi_espnow_init internally) */
    espnow_recv_init();

    /* Initialize esp_board_manager (SPI, GPIO, LCD panel via YAML config) */
    esp_err_t bm_ret = esp_board_manager_init();
    if (bm_ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_board_manager_init failed: %s", esp_err_to_name(bm_ret));
    }

    imu_host_init();
    fusion_init();
    motion_state_init(&motion);

    /* Display init (must be after imu_host_init for shared I2C bus / touch) */
    display_init();
    ui_init();

    /* LLM client init (replace with your actual API key) */
    llm_client_init("sk-0faa5d900dab4d45a874d27c0e45a0c2g9hbs0qh8ljr42vq");

    uint32_t last_print_cnt = 0;
    bool ch_printed = false;
    char llm_buf[128] = "";
    char llm_display[128] = "AI 教练就绪...";  /* Persistent LLM text */

    while (1)
    {
        bool waist_ok = imu_host_read(&waist_raw);
        get_wrist_data(&wrist_raw);

        if (waist_ok) {
            fused_to_packet(&waist_raw, &waist_pkt);
        }
        /* Always run fusion so wrist data is processed immediately */
        fusion_update(&waist_pkt, &wrist_raw,
                      &waist_fused, &wrist_fused);

        /* Update motion detection — always run, even without wrist data */
        motion_state_update(&motion, &waist_fused, &wrist_fused);

        /* Touch: tap screen to toggle training */
        if (ui_check_touch_toggle()) {
            motion.is_training = !motion.is_training;
            if (motion.is_training) {
                /* Use the exercise selected from the roller */
                motion.motion_type = ui_get_selected_motion();
                motion.phase = PHASE_IDLE;
                motion.rep_count = 0;
            } else {
                motion.phase = PHASE_IDLE;
                motion.motion_type = MOTION_UNKNOWN;
            }
        }

        /* Request AI feedback on rep count change */
        if (motion.rep_count != last_print_cnt) {
            last_print_cnt = motion.rep_count;
            if (motion.is_training && motion.rep_count > 0 &&
                motion.rep_count % 5 == 0) {
                llm_request_feedback(motion.rep_count,
                                     waist_fused.roll, waist_fused.pitch,
                                     waist_fused.ax, waist_fused.ay,
                                     waist_fused.az);
            }
        }

        /* Poll LLM response */
        if (llm_get_response(llm_buf, sizeof(llm_buf))) {
            strncpy(llm_display, llm_buf, sizeof(llm_display) - 1);
            llm_display[sizeof(llm_display) - 1] = '\0';
            ui_update_llm(llm_display);
        }

        /* Update display every ~200ms */
        static int loop_cnt = 0;
        if (loop_cnt++ % 20 == 0) {
            ui_update(&motion, &waist_fused, &wrist_raw,
                      wifi_is_connected(), llm_display);

            /* Print WiFi channel once for C3 sync */
            if (!ch_printed && loop_cnt > 100) {
                wifi_ap_record_t ap_info;
                if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
                    ESP_LOGI(TAG, ">>> WiFi channel = %d — set C3 to this channel <<<",
                             ap_info.primary);
                    ch_printed = true;
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));  /* 100Hz */
    }
}
        
