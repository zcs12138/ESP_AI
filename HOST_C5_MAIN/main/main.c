#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "esp_board_manager.h"
#include "imu_host.h"
#include "espnow_recv.h"
#include "wifi_espnow_init.h"
#include "state_machine.h"
#include "fusion.h"
#include "gesture_recognize.h"
#include "data_type.h"
#include "display.h"
#include "ui.h"

static const char *TAG = "APP";

/* imu_fused_t → imu_packet_t 转换（给 fusion_update 用） */
static void fused_to_packet(const imu_fused_t *f, imu_packet_t *p)
{
    p->node_id   = NODE_ID_WAIST;
    p->timestamp = 0;
    p->ax = f->ax;  p->ay = f->ay;  p->az = f->az;
    p->gx = f->gx;  p->gy = f->gy;  p->gz = f->gz;
}

static const char *motion_name(motion_type_t mt)
{
    switch (mt) {
        case MOTION_SQUAT:          return "SQUAT";
        case MOTION_LUNGE:          return "LUNGE";
        case MOTION_SITUP:          return "SITUP";
        case MOTION_JUMP:           return "JUMP";
        case MOTION_SIDEBEND:       return "SIDEBEND";
        case MOTION_BICEP_CURL:     return "BICEP_CURL";
        case MOTION_OVERHEAD_PRESS: return "OVERHEAD_PRESS";
        case MOTION_ARM_RAISE:      return "ARM_RAISE";
        default:                    return "DETECTING";
    }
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

    espnow_recv_init();

    /* Initialize esp_board_manager (SPI, GPIO, LCD panel via YAML config) */
    esp_err_t bm_ret = esp_board_manager_init();
    if (bm_ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_board_manager_init failed: %s", esp_err_to_name(bm_ret));
    }

    bool imu_ok = imu_host_init();
    fusion_init();
    motion_state_init(&motion);

    /* Display init (must be after imu_host_init for shared I2C bus / touch) */
    display_init();
    ui_init();

    uint32_t last_print_cnt = 0;

    while (1)
    {
        bool waist_ok = imu_host_read(&waist_raw);
        bool wrist_ok = get_wrist_data(&wrist_raw);

        if (waist_ok) {
            fused_to_packet(&waist_raw, &waist_pkt);
            fusion_update(&waist_pkt, &wrist_raw,
                          &waist_fused, &wrist_fused);
        }

        if (wrist_ok) {
            motion_state_update(&motion, &waist_fused, &wrist_fused);
        }

        /* Gesture commands: wrist rotation to start/stop training */
        gesture_cmd_t cmd = detect_gesture(&wrist_raw);
        if (cmd == GESTURE_START) {
            motion.is_training = true;
        } else if (cmd == GESTURE_STOP) {
            motion.is_training = false;
            motion.phase = PHASE_IDLE;
        }

        /* Touch: tap screen to toggle training */
        if (ui_check_touch_toggle()) {
            motion.is_training = !motion.is_training;
            if (!motion.is_training) {
                motion.phase = PHASE_IDLE;
            }
        }

        /* Print status on rep count change or motion type detection */
        if (motion.rep_count != last_print_cnt) {
            last_print_cnt = motion.rep_count;
        }

        /* Update display every ~500ms */
        static int loop_cnt = 0;
        if (loop_cnt++ % 50 == 0) {
            ui_update(&motion, &waist_fused, &wrist_raw,
                      wifi_is_connected(), "");
        }

        vTaskDelay(pdMS_TO_TICKS(10));  /* 100Hz */
    }
}
        
