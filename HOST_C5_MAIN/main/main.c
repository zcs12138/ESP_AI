#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#include "imu_host.h"
#include "espnow_recv.h"
#include "wifi_espnow_init.h"
#include "state_machine.h"
#include "fusion.h"
#include "gesture_recognize.h"
#include "data_type.h"
#include "llm_client.h"
#include "display.h"
#include "ui.h"

/* API Key from menuconfig: idf.py menuconfig → ESP_AI Configuration */
#define LLM_API_KEY  CONFIG_LLM_API_KEY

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
    imu_fused_t  waist_raw;     /* BMI270 原始读数 */
    imu_packet_t wrist_raw;     /* ESP-NOW 手腕数据 */
    imu_packet_t waist_pkt;     /* 转换后的腰部包 */
    imu_fused_t  waist_fused;   /* Mahony 融合后腰部 */
    imu_fused_t  wrist_fused;   /* Mahony 融合后手腕 */
    motion_state_t motion;

    memset(&waist_raw,   0, sizeof(waist_raw));
    memset(&wrist_raw,   0, sizeof(wrist_raw));
    memset(&waist_fused, 0, sizeof(waist_fused));
    memset(&wrist_fused, 0, sizeof(wrist_fused));

    espnow_recv_init();
    bool imu_ok = imu_host_init();
    fusion_init();
    motion_state_init(&motion);

    /* Display init (must be after imu_host_init for shared I2C bus) */
    display_init();
    ui_init();

    esp_rom_printf("HOST C5 START | IMU:%s\n", imu_ok ? "OK" : "FAIL");

    bool llm_inited = false;
    int  last_rep   = 0;
    bool was_training = false;
    char llm_buf[256];
    memset(llm_buf, 0, sizeof(llm_buf));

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
            motion_state_update(&motion, &waist_fused, &wrist_raw);
        }

        gesture_cmd_t cmd = detect_gesture(&wrist_raw);
        (void)cmd;

        /* LLM: WiFi 连接后初始化 */
        if (!llm_inited && wifi_is_connected()) {
            llm_client_init(LLM_API_KEY);
            llm_inited = true;
        }

        /* LLM: 每完成一个深蹲，请求实时反馈 */
        if (llm_inited && motion.rep_count > last_rep) {
            last_rep = motion.rep_count;
            llm_request_feedback(motion.rep_count,
                                waist_fused.roll, waist_fused.pitch,
                                wrist_raw.ax, wrist_raw.ay, wrist_raw.az);
        }

        /* LLM: 训练结束时请求总结 */
        if (llm_inited && was_training && !motion.is_training) {
            llm_request_summary(motion.rep_count, 0);
        }
        was_training = motion.is_training;

        /* LLM: 检查是否有回复 */
        if (llm_inited && llm_get_response(llm_buf, sizeof(llm_buf))) {
            ui_update_llm(llm_buf);
        }

        /* Update display */
        ui_update(&motion, &waist_fused, &wrist_raw,
                  wifi_is_connected(), llm_buf);

        vTaskDelay(pdMS_TO_TICKS(10));  /* 100Hz */
    }
}
