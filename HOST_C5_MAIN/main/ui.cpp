/*
 * Trainer-AI UI — 284x240 landscape LCD
 *
 * 3 swipeable pages:
 *   Page 1: 圆形开关按钮（开始/结束训练）
 *   Page 2: 训练界面（计数器、阶段、动作名称）
 *   Page 3: Sensors
 *
 * Fixed: 状态栏（顶部）+ AI 反馈（底部，仅页面2/3显示）
 */
#include "ui.h"
#include "motion_template.h"

#include "lvgl.h"
#include "esp_lvgl_port.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include <stdio.h>
#include <string.h>

/* ── Chinese font (only UI characters, ~20KB) ── */
extern "C" {
extern lv_font_t cn_font;
}
#define FONT_CN  (&cn_font)

/* ── Touch toggle flag ── */
static volatile bool s_touch_toggle = false;
static volatile bool s_calib_toggle = false;

/* ── Training state ── */
static bool s_is_training = false;

/* ── Calibration status ── */
static bool s_has_template = false;
static int  s_calib_state = 0;  /* 0=idle, 1=recording, 2=done */
static int  s_calib_progress = 0;
static int  s_calib_target = 0;

/* ── Page indicator ── */
static int s_current_page = 0;

/* ── Colors ── */
#define COLOR_BG        lv_color_hex(0x1A1A2E)
#define COLOR_PANEL     lv_color_hex(0x16213E)
#define COLOR_TEXT      lv_color_hex(0xE0E0E0)
#define COLOR_TEXT_DIM  lv_color_hex(0x808080)
#define COLOR_GREEN     lv_color_hex(0x00E676)
#define COLOR_ORANGE    lv_color_hex(0xFF9800)
#define COLOR_RED       lv_color_hex(0xFF5252)
#define COLOR_CYAN      lv_color_hex(0x00BCD4)
#define COLOR_WHITE     lv_color_hex(0xFFFFFF)

/* ── Layout ── */
#define SCREEN_W        284
#define SCREEN_H        240
#define STATUS_BAR_H    28
#define LLM_PANEL_H     80
#define CONTENT_H       (SCREEN_H - STATUS_BAR_H - LLM_PANEL_H)
#define PADDING         8
#define BTN_RADIUS      50

/* ── UI elements ── */
static lv_obj_t *lbl_wifi      = NULL;
static lv_obj_t *lbl_page_ind  = NULL;

/* Page 1: Buttons + roller */
static lv_obj_t *btn_main      = NULL;
static lv_obj_t *btn_label     = NULL;
static lv_obj_t *btn_calib     = NULL;
static lv_obj_t *btn_calib_label = NULL;
static lv_obj_t *lbl_calib_status = NULL;
static lv_obj_t *roller_motion = NULL;

/* Page 2: Training */
static lv_obj_t *lbl_rep_num   = NULL;
static lv_obj_t *lbl_phase     = NULL;
static lv_obj_t *lbl_motion    = NULL;
static lv_obj_t *lbl_score     = NULL;
static lv_obj_t *lbl_score_detail = NULL;
static lv_obj_t *bar_progress  = NULL;

/* Page 3: Sensors */
static lv_obj_t *lbl_waist_angle = NULL;
static lv_obj_t *lbl_waist_accel = NULL;
static lv_obj_t *lbl_wrist_angle = NULL;
static lv_obj_t *lbl_wrist_accel = NULL;
static lv_obj_t *lbl_wrist_link  = NULL;

/* LLM panel (fixed, hidden on page 1) */
static lv_obj_t *panel_llm     = NULL;
static lv_obj_t *lbl_llm       = NULL;

/* ── Helper: create a label ── */
static lv_obj_t *create_label(lv_obj_t *parent, const char *text,
                               const lv_font_t *font, lv_color_t color,
                               lv_text_align_t align)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_font(lbl, font, 0);
    lv_obj_set_style_text_color(lbl, color, 0);
    lv_obj_set_style_text_align(lbl, align, 0);
    return lbl;
}

/* ── Helper: create a data row ── */
static lv_obj_t *create_data_row(lv_obj_t *parent, const char *icon,
                                  const char *label, const lv_font_t *font)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_set_size(row, SCREEN_W - 2 * PADDING, 22);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *icon_lbl = lv_label_create(row);
    lv_label_set_text(icon_lbl, icon);
    lv_obj_set_style_text_font(icon_lbl, font, 0);
    lv_obj_set_style_text_color(icon_lbl, COLOR_CYAN, 0);

    lv_obj_t *val_lbl = lv_label_create(row);
    lv_label_set_text(val_lbl, label);
    lv_obj_set_style_text_font(val_lbl, font, 0);
    lv_obj_set_style_text_color(val_lbl, COLOR_TEXT, 0);

    return val_lbl;
}

/* ── Update button appearance ── */
static void update_button_state(bool training)
{
    if (!btn_main || !btn_label) return;

    if (training) {
        lv_obj_set_style_bg_color(btn_main, COLOR_RED, 0);
        lv_obj_set_style_bg_color(btn_main, lv_color_hex(0xD32F2F), LV_STATE_PRESSED);
        lv_label_set_text(btn_label, LV_SYMBOL_STOP "  结束训练");
    } else {
        lv_obj_set_style_bg_color(btn_main, COLOR_GREEN, 0);
        lv_obj_set_style_bg_color(btn_main, lv_color_hex(0x00C853), LV_STATE_PRESSED);
        lv_label_set_text(btn_label, LV_SYMBOL_PLAY "  开始训练");
    }
    lv_obj_invalidate(btn_main);
}

/* ── Page indicator ── */
static const char *s_page_icons[] = {LV_SYMBOL_SETTINGS, LV_SYMBOL_PLAY, LV_SYMBOL_IMAGE};

static void tileview_event_cb(lv_event_t *e)
{
    lv_obj_t *tv = (lv_obj_t *)lv_event_get_target(e);
    lv_obj_t *tile = (lv_obj_t *)lv_event_get_param(e);

    for (int i = 0; i < 3; i++) {
        lv_obj_t *col_obj = lv_obj_get_child(tv, i);
        if (col_obj == tile) {
            s_current_page = i;
            if (lbl_page_ind) {
                lv_label_set_text(lbl_page_ind, s_page_icons[i]);
            }
            break;
        }
    }
}

/* ── Button callbacks ── */
static void btn_main_cb(lv_event_t *e)
{
    (void)e;
    s_touch_toggle = true;
}

static void btn_calib_cb(lv_event_t *e)
{
    (void)e;
    s_calib_toggle = true;
}

/* ── Exercise names for roller ── */
#define ROLLER_OPTIONS \
    "深蹲\n弓步\n仰卧起坐\n跳跃\n体侧屈\n二头弯举\n肩推\n手臂前举"

/* ── Create Page 1: 运动选择 + 双按钮 ── */
static void create_page_button(lv_obj_t *parent)
{
    /* 运动选择滚轮 */
    roller_motion = lv_roller_create(parent);
    lv_roller_set_options(roller_motion, ROLLER_OPTIONS, LV_ROLLER_MODE_NORMAL);
    lv_roller_set_visible_row_count(roller_motion, 3);
    lv_obj_set_width(roller_motion, 120);
    lv_obj_set_style_bg_color(roller_motion, COLOR_PANEL, 0);
    lv_obj_set_style_bg_color(roller_motion, COLOR_CYAN, LV_PART_SELECTED);
    lv_obj_set_style_text_color(roller_motion, COLOR_TEXT, 0);
    lv_obj_set_style_text_color(roller_motion, COLOR_WHITE, LV_PART_SELECTED);
    lv_obj_set_style_text_font(roller_motion, FONT_CN, 0);
    lv_obj_set_style_text_font(roller_motion, FONT_CN, LV_PART_SELECTED);
    lv_obj_set_style_border_width(roller_motion, 0, 0);
    lv_obj_set_style_radius(roller_motion, 8, 0);
    lv_obj_set_style_radius(roller_motion, 6, LV_PART_SELECTED);
    lv_obj_align(roller_motion, LV_ALIGN_LEFT_MID, 10, -10);

    /* 右侧容器 */
    lv_obj_t *right_panel = lv_obj_create(parent);
    lv_obj_set_size(right_panel, 140, 160);
    lv_obj_set_style_bg_opa(right_panel, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(right_panel, 0, 0);
    lv_obj_set_style_pad_all(right_panel, 0, 0);
    lv_obj_clear_flag(right_panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(right_panel, LV_ALIGN_RIGHT_MID, -5, -10);
    lv_obj_set_flex_flow(right_panel, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(right_panel, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(right_panel, 8, 0);

    /* 校准按钮 (橙色) */
    btn_calib = lv_btn_create(right_panel);
    lv_obj_set_size(btn_calib, 120, 36);
    lv_obj_set_style_bg_color(btn_calib, COLOR_ORANGE, 0);
    lv_obj_set_style_bg_color(btn_calib, lv_color_hex(0xE65100), LV_STATE_PRESSED);
    lv_obj_set_style_radius(btn_calib, 8, 0);
    lv_obj_set_style_border_width(btn_calib, 0, 0);
    lv_obj_add_event_cb(btn_calib, btn_calib_cb, LV_EVENT_CLICKED, NULL);

    btn_calib_label = lv_label_create(btn_calib);
    lv_label_set_text(btn_calib_label, LV_SYMBOL_LOOP "  校准");
    lv_obj_set_style_text_font(btn_calib_label, FONT_CN, 0);
    lv_obj_set_style_text_color(btn_calib_label, COLOR_WHITE, 0);
    lv_obj_center(btn_calib_label);

    /* 训练按钮 (绿色) */
    btn_main = lv_btn_create(right_panel);
    lv_obj_set_size(btn_main, 120, 36);
    lv_obj_set_style_bg_color(btn_main, COLOR_GREEN, 0);
    lv_obj_set_style_bg_color(btn_main, lv_color_hex(0x00C853), LV_STATE_PRESSED);
    lv_obj_set_style_radius(btn_main, 8, 0);
    lv_obj_set_style_border_width(btn_main, 0, 0);
    lv_obj_add_event_cb(btn_main, btn_main_cb, LV_EVENT_CLICKED, NULL);

    btn_label = lv_label_create(btn_main);
    lv_label_set_text(btn_label, LV_SYMBOL_PLAY "  开始训练");
    lv_obj_set_style_text_font(btn_label, FONT_CN, 0);
    lv_obj_set_style_text_color(btn_label, COLOR_WHITE, 0);
    lv_obj_center(btn_label);

    /* 校准状态标签 */
    lbl_calib_status = create_label(right_panel, "未校准",
                                    FONT_CN, COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
}

/* ── Create Page 2: 训练界面 ── */
static void create_page_training(lv_obj_t *parent)
{
    lbl_phase = create_label(parent, LV_SYMBOL_PAUSE " 空闲",
                             FONT_CN, COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(lbl_phase, LV_ALIGN_TOP_MID, 0, 6);

    lbl_rep_num = create_label(parent, "0",
                                &lv_font_montserrat_48, COLOR_WHITE, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(lbl_rep_num, LV_ALIGN_LEFT_MID, 58, 8);
    lv_obj_set_style_text_decor(lbl_rep_num, LV_TEXT_DECOR_NONE, 0);

    lv_obj_t *lbl_rep_unit = create_label(parent, "次",
                                           FONT_CN, COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_align_to(lbl_rep_unit, lbl_rep_num, LV_ALIGN_OUT_BOTTOM_MID, 0, -2);
    (void)lbl_rep_unit;

    lv_obj_t *score_panel = lv_obj_create(parent);
    lv_obj_set_size(score_panel, 116, 72);
    lv_obj_align(score_panel, LV_ALIGN_RIGHT_MID, -10, 8);
    lv_obj_set_style_bg_color(score_panel, COLOR_PANEL, 0);
    lv_obj_set_style_bg_opa(score_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(score_panel, COLOR_CYAN, 0);
    lv_obj_set_style_border_width(score_panel, 1, 0);
    lv_obj_set_style_radius(score_panel, 10, 0);
    lv_obj_set_style_pad_all(score_panel, 4, 0);
    lv_obj_clear_flag(score_panel, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *score_title = create_label(score_panel, "SCORE", &lv_font_montserrat_12,
                                         COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(score_title, LV_ALIGN_TOP_MID, 0, 0);
    lbl_score = create_label(score_panel, "--", &lv_font_montserrat_16,
                             COLOR_ORANGE, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(lbl_score, LV_ALIGN_CENTER, 0, 2);
    lbl_score_detail = create_label(score_panel, "--", FONT_CN,
                                    COLOR_TEXT_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(lbl_score_detail, 108);
    lv_obj_align(lbl_score_detail, LV_ALIGN_BOTTOM_MID, 0, 0);

    lbl_motion = create_label(parent, "---",
                               FONT_CN, COLOR_CYAN, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(lbl_motion, LV_ALIGN_BOTTOM_LEFT, 12, -8);
}

/* ── Create Page 3: Sensors ── */
static void create_page_sensors(lv_obj_t *parent)
{
    lv_obj_set_flex_flow(parent, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(parent, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_set_style_pad_row(parent, 6, 0);

    create_label(parent, LV_SYMBOL_IMAGE " 传感器数据",
                 FONT_CN, COLOR_CYAN, LV_TEXT_ALIGN_LEFT);

    /* 腰部 */
    create_label(parent, "  腰部 (C5)", FONT_CN, COLOR_TEXT_DIM, LV_TEXT_ALIGN_LEFT);
    lbl_waist_angle = create_data_row(parent, LV_SYMBOL_RIGHT, "横滚: 0.0  俯仰: 0.0", FONT_CN);
    lbl_waist_accel = create_data_row(parent, LV_SYMBOL_RIGHT, "X: 0.0  Y: 0.0  Z: 0.0", FONT_CN);

    /* 手腕 */
    lbl_wrist_link = create_label(parent, "  手腕 (C3)  --", FONT_CN,
                                  COLOR_TEXT_DIM, LV_TEXT_ALIGN_LEFT);
    lbl_wrist_angle = create_data_row(parent, LV_SYMBOL_RIGHT, "X: 0.0  Y: 0.0  Z: 0.0", FONT_CN);
    lbl_wrist_accel = create_data_row(parent, LV_SYMBOL_RIGHT, "X: 0.0  Y: 0.0  Z: 0.0", FONT_CN);
}

void ui_init(void)
{
    if (!lvgl_port_lock(1000)) return;

    lv_obj_t *scr = lv_screen_active();
    if (!scr) { lvgl_port_unlock(); return; }

    lv_obj_set_style_bg_color(scr, COLOR_BG, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    /* Montserrat fallback for LVGL symbols */
    ((lv_font_t *)FONT_CN)->fallback = &lv_font_montserrat_14;

    /* ═══ 状态栏 ═══ */
    lv_obj_t *status_bar = lv_obj_create(scr);
    lv_obj_set_size(status_bar, SCREEN_W, STATUS_BAR_H);
    lv_obj_set_pos(status_bar, 0, 0);
    lv_obj_set_style_bg_color(status_bar, COLOR_PANEL, 0);
    lv_obj_set_style_bg_opa(status_bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(status_bar, 0, 0);
    lv_obj_set_style_radius(status_bar, 0, 0);
    lv_obj_set_style_pad_hor(status_bar, PADDING, 0);
    lv_obj_clear_flag(status_bar, LV_OBJ_FLAG_SCROLLABLE);

    lbl_wifi = create_label(status_bar, LV_SYMBOL_WIFI " --",
                            FONT_CN, COLOR_TEXT_DIM, LV_TEXT_ALIGN_LEFT);
    lv_obj_align(lbl_wifi, LV_ALIGN_LEFT_MID, 0, 0);

    create_label(status_bar, "Trainer-AI",
                 FONT_CN, COLOR_CYAN, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(lv_obj_get_child(status_bar, lv_obj_get_child_cnt(status_bar) - 1), LV_ALIGN_CENTER, 0, 0);

    lbl_page_ind = create_label(status_bar, s_page_icons[0],
                                FONT_CN, COLOR_WHITE, LV_TEXT_ALIGN_RIGHT);
    lv_obj_align(lbl_page_ind, LV_ALIGN_RIGHT_MID, 0, 0);

    /* ═══ 滑动页面 ═══ */
    lv_obj_t *tv = lv_tileview_create(scr);
    lv_obj_set_size(tv, SCREEN_W, CONTENT_H);
    lv_obj_set_pos(tv, 0, STATUS_BAR_H);
    lv_obj_set_style_bg_color(tv, COLOR_BG, 0);
    lv_obj_set_style_bg_opa(tv, LV_OPA_COVER, 0);
    lv_obj_add_event_cb(tv, tileview_event_cb, LV_EVENT_VALUE_CHANGED, NULL);

    /* 页面 1: 开关按钮 */
    lv_obj_t *tile1 = lv_tileview_add_tile(tv, 0, 0, LV_DIR_RIGHT);
    create_page_button(tile1);

    /* 页面 2: 训练 */
    lv_obj_t *tile2 = lv_tileview_add_tile(tv, 1, 0, (lv_dir_t)(LV_DIR_LEFT | LV_DIR_RIGHT));
    create_page_training(tile2);

    /* 页面 3: 传感器 */
    lv_obj_t *tile3 = lv_tileview_add_tile(tv, 2, 0, LV_DIR_LEFT);
    create_page_sensors(tile3);

    /* ═══ 进度条 ═══ */
    bar_progress = lv_bar_create(scr);
    lv_obj_set_size(bar_progress, SCREEN_W - 2 * PADDING, 4);
    lv_obj_set_pos(bar_progress, PADDING, STATUS_BAR_H + CONTENT_H);
    lv_bar_set_range(bar_progress, 0, 100);
    lv_bar_set_value(bar_progress, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(bar_progress, COLOR_PANEL, 0);
    lv_obj_set_style_bg_color(bar_progress, COLOR_CYAN, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(bar_progress, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_opa(bar_progress, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_radius(bar_progress, 2, 0);
    lv_obj_set_style_radius(bar_progress, 2, LV_PART_INDICATOR);

    /* ═══ AI 反馈面板（底部，页面1隐藏） ═══ */
    panel_llm = lv_obj_create(scr);
    lv_obj_set_size(panel_llm, SCREEN_W, LLM_PANEL_H);
    lv_obj_set_pos(panel_llm, 0, SCREEN_H - LLM_PANEL_H);
    lv_obj_set_style_bg_color(panel_llm, COLOR_PANEL, 0);
    lv_obj_set_style_bg_opa(panel_llm, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(panel_llm, 0, 0);
    lv_obj_set_style_radius(panel_llm, 0, 0);
    lv_obj_set_style_pad_all(panel_llm, PADDING, 0);
    lv_obj_clear_flag(panel_llm, LV_OBJ_FLAG_SCROLLABLE);

    create_label(panel_llm, LV_SYMBOL_EYE_OPEN,
                 FONT_CN, COLOR_CYAN, LV_TEXT_ALIGN_LEFT);
    lv_obj_align(lv_obj_get_child(panel_llm, 0), LV_ALIGN_TOP_LEFT, 0, 0);

    lbl_llm = create_label(panel_llm, "AI 教练就绪...",
                           FONT_CN, COLOR_TEXT, LV_TEXT_ALIGN_LEFT);
    lv_label_set_long_mode(lbl_llm, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(lbl_llm, SCREEN_W - 2 * PADDING);
    lv_obj_align(lbl_llm, LV_ALIGN_TOP_LEFT, 0, 18);

    lvgl_port_unlock();
}

/* ── 动作名称 ── */
static const char *motion_str(motion_type_t mt)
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
        default:                    return "检测中";
    }
}

/* ── 阶段名称 ── */
static const char *phase_str(motion_phase_t ph)
{
    switch (ph) {
        case PHASE_IDLE:   return "空闲";
        case PHASE_DOWN:   return "下降";
        case PHASE_BOTTOM: return "底部";
        case PHASE_UP:     return "上升";
        default:           return "?";
    }
}

static const char *phase_icon(motion_phase_t ph)
{
    switch (ph) {
        case PHASE_IDLE:   return LV_SYMBOL_PAUSE;
        case PHASE_DOWN:   return LV_SYMBOL_DOWN;
        case PHASE_BOTTOM: return LV_SYMBOL_WARNING;
        case PHASE_UP:     return LV_SYMBOL_UP;
        default:           return LV_SYMBOL_REFRESH;
    }
}

static lv_color_t phase_color(motion_phase_t ph)
{
    switch (ph) {
        case PHASE_IDLE:   return COLOR_TEXT_DIM;
        case PHASE_DOWN:   return COLOR_ORANGE;
        case PHASE_BOTTOM: return COLOR_RED;
        case PHASE_UP:     return COLOR_GREEN;
        default:           return COLOR_TEXT_DIM;
    }
}

void ui_update(const motion_state_t *motion,
               const imu_fused_t *waist,
               const imu_packet_t *wrist,
               bool wifi_ok, bool wrist_ok, const char *llm_text)
{
    if (!motion) return;
    if (!lvgl_port_lock(100)) return;

    /* ── 状态栏 ── */
    if (lbl_wifi) {
        lv_obj_set_style_text_color(lbl_wifi,
            wifi_ok ? COLOR_GREEN : COLOR_RED, 0);
        lv_label_set_text(lbl_wifi,
            wifi_ok ? LV_SYMBOL_WIFI " 已连接" : LV_SYMBOL_WIFI " 未连接");
    }

    if (lbl_wrist_link) {
        lv_label_set_text(lbl_wrist_link, wrist_ok ? "  手腕 (C3)  已连接"
                                                   : "  手腕 (C3)  未连接");
        lv_obj_set_style_text_color(lbl_wrist_link,
                                    wrist_ok ? COLOR_GREEN : COLOR_RED, 0);
    }

    /* ── 按钮状态同步 ── */
    if (s_is_training != motion->is_training) {
        s_is_training = motion->is_training;
        update_button_state(s_is_training);
    }

    /* ── 页面 2: 训练 ── */
    if (lbl_rep_num) {
        char buf[8];
        snprintf(buf, sizeof(buf), "%u", (unsigned)motion->rep_count);
        lv_label_set_text(lbl_rep_num, buf);
    }

    if (lbl_phase) {
        char buf[32];
        if (motion->is_training && !motion->baseline_ready) {
            snprintf(buf, sizeof(buf), LV_SYMBOL_PAUSE " 站稳校零");
        } else if (motion->is_training && motion->phase == PHASE_IDLE &&
                   !motion->cycle_armed) {
            snprintf(buf, sizeof(buf), LV_SYMBOL_PAUSE " 站稳准备");
        } else {
            snprintf(buf, sizeof(buf), "%s %s",
                     phase_icon(motion->phase), phase_str(motion->phase));
        }
        lv_label_set_text(lbl_phase, buf);
        lv_obj_set_style_text_color(lbl_phase,
            (motion->is_training && !motion->baseline_ready)
                ? COLOR_ORANGE : phase_color(motion->phase), 0);
    }

    if (lbl_motion) {
        lv_label_set_text(lbl_motion, motion_str(motion->motion_type));
        lv_obj_set_style_text_color(lbl_motion,
            motion->is_training ? COLOR_CYAN : COLOR_TEXT_DIM, 0);
    }

    /* ── 页面 3: 传感器 ── */
    if (lbl_waist_angle && waist) {
        char buf[48];
        snprintf(buf, sizeof(buf), "相对: %.1f  俯仰: %.1f",
                 motion->waist_tilt, waist->pitch);
        lv_label_set_text(lbl_waist_angle, buf);
    }
    if (lbl_waist_accel && waist) {
        char buf[48];
        snprintf(buf, sizeof(buf), "X: %.2f  Y: %.2f  Z: %.2f",
                 waist->ax, waist->ay, waist->az);
        lv_label_set_text(lbl_waist_accel, buf);
    }
    if (lbl_wrist_angle && wrist) {
        char buf[48];
        snprintf(buf, sizeof(buf), "X: %.1f  Y: %.1f  Z: %.1f",
                 wrist->gx, wrist->gy, wrist->gz);
        lv_label_set_text(lbl_wrist_angle, buf);
    }
    if (lbl_wrist_accel && wrist) {
        char buf[48];
        snprintf(buf, sizeof(buf), "X: %.2f  Y: %.2f  Z: %.2f",
                 (double)wrist->ax, (double)wrist->ay, (double)wrist->az);
        lv_label_set_text(lbl_wrist_accel, buf);
    }

    /* ── 进度条 ── */
    if (bar_progress) {
        int progress = 0;
        if (motion->is_training) {
            switch (motion->phase) {
                case PHASE_DOWN:   progress = 33; break;
                case PHASE_BOTTOM: progress = 50; break;
                case PHASE_UP:     progress = 80; break;
                default:           progress = 0;  break;
            }
        }
        lv_bar_set_value(bar_progress, progress, LV_ANIM_ON);
    }

    /* ── AI 反馈 ── */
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

bool ui_check_touch_toggle(void)
{
    if (s_touch_toggle) {
        s_touch_toggle = false;
        return true;
    }
    return false;
}

bool ui_check_calib_toggle(void)
{
    if (s_calib_toggle) {
        s_calib_toggle = false;
        return true;
    }
    return false;
}

void ui_update_calib_status(bool has_template, int calib_state,
                            int progress, int target, int error_code)
{
    s_has_template = has_template;
    s_calib_state = calib_state;
    s_calib_progress = progress;
    s_calib_target = target;

    if (!lvgl_port_lock(100)) return;

    if (lbl_calib_status) {
        if (calib_state == 1) {
            /* 录制中 */
            lv_label_set_text(lbl_calib_status,
                              progress < 0 ? "站稳校零" : "录制中 结束");
            lv_obj_set_style_text_color(lbl_calib_status, COLOR_ORANGE, 0);
        } else if (calib_state == 2) {
            lv_label_set_text(lbl_calib_status, LV_SYMBOL_OK " 已校准");
            lv_obj_set_style_text_color(lbl_calib_status, COLOR_GREEN, 0);
        } else if (calib_state == 3) {
            const char *error_text = "数据错误 再试";
            switch ((calib_error_t)error_code) {
                case CALIB_ERR_TOO_SHORT:        error_text = "动作太快 再试"; break;
                case CALIB_ERR_NO_MOTION:        error_text = "未检测动作"; break;
                case CALIB_ERR_NOT_RETURNED:     error_text = "动作未回正"; break;
                case CALIB_ERR_BUFFER_FULL:      error_text = "动作太慢 再试"; break;
                case CALIB_ERR_WRIST_MISSING:    error_text = "手腕未连接"; break;
                case CALIB_ERR_MULTIPLE_MOTIONS: error_text = "动作错误 再试"; break;
                default: break;
            }
            lv_label_set_text(lbl_calib_status, error_text);
            lv_obj_set_style_text_color(lbl_calib_status, COLOR_RED, 0);
        } else if (has_template) {
            lv_label_set_text(lbl_calib_status, LV_SYMBOL_OK " 已校准");
            lv_obj_set_style_text_color(lbl_calib_status, COLOR_GREEN, 0);
        } else {
            lv_label_set_text(lbl_calib_status, "未校准");
            lv_obj_set_style_text_color(lbl_calib_status, COLOR_TEXT_DIM, 0);
        }
    }

    if (btn_calib_label) {
        lv_label_set_text(btn_calib_label,
                          calib_state == 1 ? LV_SYMBOL_STOP " 结束校准"
                                           : LV_SYMBOL_LOOP " 校准");
    }

    lvgl_port_unlock();
}

void ui_update_score(const score_t *score)
{
    if (!lvgl_port_lock(100)) return;
    if (!score) {
        if (lbl_score) lv_label_set_text(lbl_score, "--");
        if (lbl_score_detail) lv_label_set_text(lbl_score_detail, "等待动作");
    } else if (lbl_score) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f", score->overall);
        lv_label_set_text(lbl_score, buf);
        if (lbl_score_detail) {
            char detail[40];
            snprintf(detail, sizeof(detail), "稳 %.0f  对 %.0f  顺 %.0f",
                     score->stability, score->symmetry, score->coherence);
            lv_label_set_text(lbl_score_detail, detail);
        }
        if (score->overall >= 80) {
            lv_obj_set_style_text_color(lbl_score, COLOR_GREEN, 0);
        } else if (score->overall >= 60) {
            lv_obj_set_style_text_color(lbl_score, COLOR_ORANGE, 0);
        } else {
            lv_obj_set_style_text_color(lbl_score, COLOR_RED, 0);
        }
    }
    lvgl_port_unlock();
}

motion_type_t ui_get_selected_motion(void)
{
    if (!roller_motion) return MOTION_UNKNOWN;

    /* Map roller index to motion_type_t */
    static const motion_type_t roller_map[] = {
        MOTION_SQUAT,
        MOTION_LUNGE,
        MOTION_SITUP,
        MOTION_JUMP,
        MOTION_SIDEBEND,
        MOTION_BICEP_CURL,
        MOTION_OVERHEAD_PRESS,
        MOTION_ARM_RAISE,
    };

    uint16_t sel = 0;
    if (lvgl_port_lock(10)) {
        sel = lv_roller_get_selected(roller_motion);
        lvgl_port_unlock();
    }

    if (sel < sizeof(roller_map) / sizeof(roller_map[0])) {
        return roller_map[sel];
    }
    return MOTION_SQUAT;
}
