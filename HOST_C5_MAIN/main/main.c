#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"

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
#include "audio_out.h"
#include "tts_client.h"
#include "motion_template.h"
#include "scoring.h"

#if __has_include("app_secrets.h")
#include "app_secrets.h"
#else
#warning "app_secrets.h not found — copy app_secrets.h.template and fill in your API keys"
#define APP_LLM_API_KEY         "your_api_key_here"
#define APP_TTS_APPID           "your_appid_here"
#define APP_TTS_ACCESS_TOKEN    "your_access_token_here"
#endif

static const char *TAG = "APP";

/* motion_type_t → 中文名称 */
static const char *motion_name(motion_type_t mt)
{
    switch (mt) {
        case MOTION_SQUAT:          return "深蹲";
        case MOTION_LUNGE:          return "弓步";
        case MOTION_SITUP:          return "仰卧起坐";
        case MOTION_JUMP:           return "跳跃";
        case MOTION_SIDEBEND:       return "体侧屈";
        case MOTION_BICEP_CURL:     return "二头弯举";
        case MOTION_OVERHEAD_PRESS: return "肩推";
        case MOTION_ARM_RAISE:      return "手臂前举";
        default:                    return "未知动作";
    }
}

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
    memset(&waist_pkt,   0, sizeof(waist_pkt));
    memset(&waist_fused, 0, sizeof(waist_fused));
    memset(&wrist_fused, 0, sizeof(wrist_fused));

    /* WiFi + ESP-NOW + ESP-NOW recv init (espnow_recv_init calls wifi_espnow_init internally) */
    espnow_recv_init();

    /* Initialize esp_board_manager (SPI, GPIO, LCD panel via YAML config) */
    esp_err_t bm_ret = esp_board_manager_init();
    if (bm_ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_board_manager_init failed: %s", esp_err_to_name(bm_ret));
    }

    vTaskDelay(pdMS_TO_TICKS(500));  /* Let I2C bus stabilize after board manager init */
    imu_host_init();
    fusion_init();
    motion_state_init(&motion);

    /* Audio output (speaker) */
    audio_out_init();

    /* Display init (must be after imu_host_init for shared I2C bus / touch) */
    display_init();
    ui_init();

    /* Motion template init (loads templates from NVS) */
    motion_template_init();

    /* Scoring engine init */
    scoring_init();

    /* LLM client init */
    llm_client_init(APP_LLM_API_KEY);

    /* TTS client init — V3 API, seed-tts-2.0, X-Api-App-Id auth */
    tts_client_init(APP_TTS_APPID, APP_TTS_ACCESS_TOKEN);

    uint32_t last_print_cnt = 0;
    uint32_t last_wrist_timestamp = 0;
    uint32_t last_llm_tick = 0;  /* Throttle LLM requests */
    bool ch_printed = false;
    char llm_buf[128] = "";
    char llm_display[128] = "AI 教练就绪...";  /* Persistent LLM text */

    /* ── Template comparison state ── */
    bool is_calibrating = false;
    /* A manually calibrated slow squat can exceed three seconds.  Keep the
     * entire repetition in PSRAM so scoring does not compare a truncated rep. */
    #define REP_BUF_SIZE 600
    /* 每次动作的历史序列不需要 DMA，放入 PSRAM，避免训练开始后继续
     * 挤占 LVGL、Wi-Fi 和音频所需的内部 RAM。 */
    imu_fused_t *rep_waist_buf = heap_caps_malloc(
        REP_BUF_SIZE * sizeof(imu_fused_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    imu_fused_t *rep_wrist_buf = heap_caps_malloc(
        REP_BUF_SIZE * sizeof(imu_fused_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rep_waist_buf || !rep_wrist_buf) {
        ESP_LOGE(TAG, "Failed to allocate rep buffers in PSRAM; scoring disabled");
        if (rep_waist_buf) heap_caps_free(rep_waist_buf);
        if (rep_wrist_buf) heap_caps_free(rep_wrist_buf);
        rep_waist_buf = NULL;
        rep_wrist_buf = NULL;
    }
    int rep_buf_cnt = 0;
    motion_phase_t last_capture_phase = PHASE_IDLE;
    uint32_t last_rep_event_id = 0;

    while (1)
    {
        bool waist_ok = imu_host_read(&waist_raw);
        bool wrist_ok = get_wrist_data(&wrist_raw);
        bool wrist_new = wrist_ok && wrist_raw.timestamp != last_wrist_timestamp;
        if (wrist_new) {
            last_wrist_timestamp = wrist_raw.timestamp;
        }

        if (waist_ok) {
            fused_to_packet(&waist_raw, &waist_pkt);
        }
        fusion_update(&waist_pkt, waist_ok, &wrist_raw, wrist_new,
                       &waist_fused, &wrist_fused);

        if (waist_ok) {
            motion_state_update(&motion, &waist_fused, &wrist_fused);
        }

        /* ── Calibration feed ── */
        if (is_calibrating) {
            motion_template_calib_feed(&waist_fused, &wrist_fused, &motion);
            calib_progress_t prog = motion_template_calib_get_progress();
            ui_update_calib_status(
                motion_template_has(motion.motion_type),
                (int)prog.state,
                motion.baseline_ready ? prog.current_reps : -1,
                prog.target_reps,
                (int)prog.error);

            if (prog.state == CALIB_DONE || prog.state == CALIB_FAILED) {
                is_calibrating = false;
                motion_state_stop(&motion);
            }
        }

        /* ── Capture rep data for template comparison ── */
        if (motion.is_training && !is_calibrating) {
            bool rep_completed = motion.rep_event_id != last_rep_event_id;
            bool cycle_aborted = !rep_completed &&
                                 last_capture_phase != PHASE_IDLE &&
                                 motion.phase == PHASE_IDLE;

            if (rep_completed) {
                last_rep_event_id = motion.rep_event_id;
                ESP_LOGI(TAG, "REP_EVENT id=%u count=%u samples=%d",
                         (unsigned)motion.rep_event_id,
                         (unsigned)motion.rep_count, rep_buf_cnt);

                if (rep_waist_buf && rep_wrist_buf && rep_buf_cnt > 10) {
                    /* A score is submitted only for the exact event that also
                     * incremented rep_count. */
                    float mse = -1;
                    bool standard = motion_template_compare(
                        motion.motion_type, rep_waist_buf, rep_wrist_buf,
                        rep_buf_cnt, &mse);

                    if (mse >= 0) {
                        scoring_submit_rep(mse, rep_waist_buf, rep_wrist_buf,
                                           rep_buf_cnt);
                        score_t sc = scoring_get();
                        ui_update_score(&sc);

                        if (!standard) {
                            ESP_LOGI(TAG, "Rep deviation: MSE=%.3f", mse);
                            uint32_t now = xTaskGetTickCount();
                            if (!tts_is_busy() &&
                                (now - last_llm_tick) > pdMS_TO_TICKS(10000)) {
                                last_llm_tick = now;
                                llm_request_feedback(motion.rep_count,
                                                     motion_name(motion.motion_type),
                                                     waist_fused.roll, waist_fused.pitch,
                                                     waist_fused.ax, waist_fused.ay,
                                                     waist_fused.az,
                                                     wrist_raw.ax, wrist_raw.ay,
                                                     wrist_raw.az);
                            }
                        } else {
                            ESP_LOGI(TAG, "Rep standard: MSE=%.3f", mse);
                        }
                    }
                }
                rep_buf_cnt = 0;
            } else if (cycle_aborted) {
                ESP_LOGW(TAG,
                         "Discard incomplete motion: phase=%d samples=%d tilt=%.2f energy=%.2f rest=%.2f",
                         (int)last_capture_phase, rep_buf_cnt,
                         motion.waist_tilt, motion.motion_energy,
                         motion.rest_energy);
                rep_buf_cnt = 0;
            }

            last_capture_phase = motion.phase;

            /* Buffer sensor data during DOWN/BOTTOM/UP phases. */
            if (rep_waist_buf && rep_wrist_buf && motion.phase != PHASE_IDLE &&
                rep_buf_cnt < REP_BUF_SIZE) {
                rep_waist_buf[rep_buf_cnt] = waist_fused;
                rep_wrist_buf[rep_buf_cnt] = wrist_fused;
                rep_buf_cnt++;
            }
        }

        /* Touch: tap screen to toggle training */
        if (ui_check_touch_toggle()) {
            if (is_calibrating) {
                /* Be forgiving if the user presses Start after recording:
                 * finish and save the calibration instead of discarding it. */
                motion_type_t calibrated_type = motion.motion_type;
                motion_template_calib_finish();
                calib_progress_t prog = motion_template_calib_get_progress();
                is_calibrating = false;
                motion_state_stop(&motion);
                rep_buf_cnt = 0;
                last_capture_phase = PHASE_IDLE;
                last_rep_event_id = motion.rep_event_id;
                ui_update_calib_status(
                    motion_template_has(calibrated_type),
                    (int)prog.state, prog.current_reps, prog.target_reps,
                    (int)prog.error);
            }
            if (!motion.is_training) {
                /* Use the exercise selected from the roller */
                motion_state_start(&motion, ui_get_selected_motion());
                rep_buf_cnt = 0;
                last_capture_phase = PHASE_IDLE;
                last_rep_event_id = motion.rep_event_id;
                scoring_reset();
                ui_update_score(NULL);
            } else {
                motion_state_stop(&motion);
                rep_buf_cnt = 0;
                last_capture_phase = PHASE_IDLE;
                last_rep_event_id = motion.rep_event_id;
            }
        }

        /* Calibration button: first press starts the window, second press ends it. */
        if (ui_check_calib_toggle()) {
            if (is_calibrating) {
                motion_type_t calibrated_type = motion.motion_type;
                motion_template_calib_finish();
                calib_progress_t prog = motion_template_calib_get_progress();
                is_calibrating = false;
                motion_state_stop(&motion);
                rep_buf_cnt = 0;
                last_capture_phase = PHASE_IDLE;
                last_rep_event_id = motion.rep_event_id;
                ui_update_calib_status(
                    motion_template_has(calibrated_type),
                    (int)prog.state, prog.current_reps, prog.target_reps,
                    (int)prog.error);
            } else if (!motion.is_training) {
                motion_type_t sel = ui_get_selected_motion();
                if (motion_template_calib_start(sel)) {
                    is_calibrating = true;
                    /* 前约 0.3 秒站稳，状态机会自动记录当前竖戴姿态。 */
                    motion_state_start(&motion, sel);
                    rep_buf_cnt = 0;
                    last_capture_phase = PHASE_IDLE;
                    last_rep_event_id = motion.rep_event_id;
                    ui_update_calib_status(motion_template_has(sel),
                                           CALIB_RECORDING, -1, 1, CALIB_ERR_NONE);
                } else {
                    calib_progress_t prog = motion_template_calib_get_progress();
                    ui_update_calib_status(motion_template_has(sel),
                                           (int)prog.state, 0, 1,
                                           (int)prog.error);
                }
            }
        }

        /* Request AI feedback on rep count change (every 5 reps, throttled) */
        if (motion.rep_count != last_print_cnt) {
            last_print_cnt = motion.rep_count;
            uint32_t now = xTaskGetTickCount();
            if (motion.is_training && motion.rep_count > 0 &&
                motion.rep_count % 5 == 0 && !tts_is_busy() &&
                (now - last_llm_tick) > pdMS_TO_TICKS(10000)) {
                last_llm_tick = now;
                llm_request_feedback(motion.rep_count,
                                     motion_name(motion.motion_type),
                                     waist_fused.roll, waist_fused.pitch,
                                     waist_fused.ax, waist_fused.ay,
                                     waist_fused.az,
                                     wrist_raw.ax, wrist_raw.ay,
                                     wrist_raw.az);
            }
        }

        /* Poll LLM response */
        if (llm_get_response(llm_buf, sizeof(llm_buf))) {
            strncpy(llm_display, llm_buf, sizeof(llm_display) - 1);
            llm_display[sizeof(llm_display) - 1] = '\0';
            ui_update_llm(llm_display);
            /* Play TTS voice feedback (async, skipped if still busy) */
            tts_request(llm_display);
        }

        /* Update display every ~100ms so DOWN/BOTTOM/UP phases remain visible. */
        static int loop_cnt = 0;
        if (loop_cnt++ % 10 == 0) {
            ui_update(&motion, &waist_fused, &wrist_raw,
                      wifi_is_connected(), wrist_ok, llm_display);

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
        
