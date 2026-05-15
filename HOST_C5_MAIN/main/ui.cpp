#include "ui.h"

#include "lvgl.h"
#include "esp_lvgl_port.h"
#include <stdio.h>

static lv_obj_t *lbl_title  = NULL;
static lv_obj_t *lbl_status = NULL;
static lv_obj_t *lbl_rep    = NULL;
static lv_obj_t *lbl_phase  = NULL;
static lv_obj_t *lbl_llm    = NULL;

void ui_init(void)
{
    if (!lvgl_port_lock(1000)) return;

    lv_obj_t *scr = lv_screen_active();
    if (!scr) { lvgl_port_unlock(); return; }
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_text_color(scr, lv_color_white(), 0);

    lbl_title = lv_label_create(scr);
    lv_label_set_text(lbl_title, "ESP-AI Trainer");
    lv_obj_set_style_text_font(lbl_title, &lv_font_montserrat_16, 0);
    lv_obj_align(lbl_title, LV_ALIGN_TOP_MID, 0, 10);

    lbl_status = lv_label_create(scr);
    lv_label_set_text(lbl_status, "Status: Init...");
    lv_obj_set_style_text_font(lbl_status, &lv_font_montserrat_12, 0);
    lv_obj_align(lbl_status, LV_ALIGN_TOP_LEFT, 10, 40);

    lbl_rep = lv_label_create(scr);
    lv_label_set_text(lbl_rep, "Reps: 0");
    lv_obj_set_style_text_font(lbl_rep, &lv_font_montserrat_16, 0);
    lv_obj_align(lbl_rep, LV_ALIGN_CENTER, 0, -20);

    lbl_phase = lv_label_create(scr);
    lv_label_set_text(lbl_phase, "Phase: IDLE");
    lv_obj_set_style_text_font(lbl_phase, &lv_font_montserrat_12, 0);
    lv_obj_align(lbl_phase, LV_ALIGN_CENTER, 0, 10);

    lbl_llm = lv_label_create(scr);
    lv_label_set_text(lbl_llm, "");
    lv_obj_set_style_text_font(lbl_llm, &lv_font_montserrat_12, 0);
    lv_label_set_long_mode(lbl_llm, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(lbl_llm, 220);
    lv_obj_align(lbl_llm, LV_ALIGN_BOTTOM_MID, 0, -10);

    lvgl_port_unlock();
}

static const char *phase_str(motion_phase_t ph)
{
    switch (ph) {
        case PHASE_IDLE:   return "IDLE";
        case PHASE_DOWN:   return "DOWN";
        case PHASE_BOTTOM: return "BOTTOM";
        case PHASE_UP:     return "UP";
        default:           return "?";
    }
}

void ui_update(const motion_state_t *motion,
               const imu_fused_t *waist,
               const imu_packet_t *wrist,
               bool wifi_ok, const char *llm_text)
{
    if (!motion) return;

    if (!lvgl_port_lock(100)) return;

    if (lbl_status) {
        char buf[64];
        snprintf(buf, sizeof(buf), "WiFi:%s  Waist:%.1f",
                 wifi_ok ? "OK" : "--",
                 waist ? waist->pitch : 0.0f);
        lv_label_set_text(lbl_status, buf);
    }
    if (lbl_rep) {
        char buf[32];
        snprintf(buf, sizeof(buf), "Reps: %u", (unsigned)motion->rep_count);
        lv_label_set_text(lbl_rep, buf);
    }
    if (lbl_phase) {
        char buf[32];
        snprintf(buf, sizeof(buf), "Phase: %s", phase_str(motion->phase));
        lv_label_set_text(lbl_phase, buf);
    }
    if (lbl_llm && llm_text && llm_text[0]) {
        lv_label_set_text(lbl_llm, llm_text);
    }

    lvgl_port_unlock();
}

void ui_update_llm(const char *llm_text)
{
    if (!lvgl_port_lock(100)) return;
    if (lbl_llm && llm_text && llm_text[0]) {
        lv_label_set_text(lbl_llm, llm_text);
    }
    lvgl_port_unlock();
}
