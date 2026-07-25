/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 *
 * Display initialization — follows factory_demo example exactly.
 * Uses esp_board_manager framework: YAML-configured devices are initialized
 * by esp_board_manager_init() in main.c, then display_init() retrieves the
 * handles and sets up LVGL port.
 *
 * Reference: examples/factory_demo/main/display.cpp
 */
#include "display.h"

/* Suppress deprecated warnings for dev_lcd_touch_i2c (used by esp_board_manager) */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#pragma GCC diagnostic ignored "-Wcpp"
#include "esp_board_manager.h"
#include "esp_board_manager_includes.h"
#pragma GCC diagnostic pop

#include "esp_lvgl_port.h"
#include "esp_lvgl_port_disp.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "lvgl.h"

static const char *TAG = "display";

/* ── LVGL task configuration (matches factory_demo) ── */
static constexpr int  LVGL_TASK_PRIORITY        = 4;
static constexpr int  LVGL_TASK_CORE_ID         = 0;
static constexpr int  LVGL_TASK_STACK_SIZE      = 20 * 1024;
static constexpr int  LVGL_TASK_MAX_SLEEP_MS    = 500;
static constexpr int  LVGL_TASK_TIMER_PERIOD_MS = 5;
static constexpr int  LVGL_BUFFER_LINES          = 40;
static constexpr int  LVGL_DMA_RESERVE_BYTES     = 8 * 1024;
static constexpr int  BRIGHTNESS_MIN            = 10;
static constexpr int  BRIGHTNESS_MAX            = 100;
static constexpr int  BRIGHTNESS_DEFAULT        = 100;

/* ── Handles (populated from esp_board_manager) ── */
static dev_display_lcd_handles_t *lcd_handles = nullptr;
static dev_display_lcd_config_t  *lcd_cfg     = nullptr;
/* Touch handle: cast from dev_lcd_touch_i2c_handles_t (deprecated but struct-compatible) */
static esp_lcd_touch_handle_t     s_touch      = nullptr;

static lv_disp_t *s_disp = nullptr;

/* ── Backlight control (matches factory_demo set_lcd_backlight) ── */
static bool set_lcd_backlight(int brightness_percent)
{
    /* TODO: Implement LEDC brightness control if backlight PWM is wired.
     * See factory_demo display.cpp for full LEDC implementation. */
    (void)brightness_percent;
    return true;
}

/* ── Retrieve device handles from board manager ── */
static bool init_devices(void)
{
    void *dev_lcd_handle = nullptr;
    if (esp_board_manager_get_device_handle("display_lcd", &dev_lcd_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Get LCD device handle failed");
        return false;
    }
    if (dev_lcd_handle == nullptr) {
        ESP_LOGE(TAG, "LCD device handle is NULL");
        return false;
    }
    lcd_handles = (dev_display_lcd_handles_t *)dev_lcd_handle;

    if (esp_board_manager_get_device_config("display_lcd", (void **)&lcd_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Get LCD device config failed");
        return false;
    }

    void *dev_touch_handle = nullptr;
    if (esp_board_manager_get_device_handle("lcd_touch", &dev_touch_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Get touch device handle failed");
        return false;
    }
    if (dev_touch_handle == nullptr) {
        ESP_LOGE(TAG, "Touch device handle is NULL");
        return false;
    }
    /* Extract touch_handle from the device handle struct.
     * Both dev_lcd_touch_i2c_handles_t and dev_lcd_touch_handles_t have
     * touch_handle as the first member, so this cast is safe. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    s_touch = ((dev_lcd_touch_i2c_handles_t *)dev_touch_handle)->touch_handle;
#pragma GCC diagnostic pop

    ESP_LOGI(TAG, "Device handles retrieved: LCD %dx%d, touch ready",
             lcd_cfg->lcd_width, lcd_cfg->lcd_height);
    return true;
}

/* ── Initialize LVGL port and register display + touch ── */
static bool init_lvgl_port(void)
{
    /* LVGL port config — matches factory_demo display.cpp */
    lvgl_port_cfg_t lvgl_port_cfg = {
        .task_priority     = LVGL_TASK_PRIORITY,
        .task_stack        = LVGL_TASK_STACK_SIZE,
        .task_affinity     = LVGL_TASK_CORE_ID,
        .task_max_sleep_ms = LVGL_TASK_MAX_SLEEP_MS,
        .task_stack_caps   = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
        .timer_period_ms   = LVGL_TASK_TIMER_PERIOD_MS,
    };
    if (lvgl_port_init(&lvgl_port_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Initialize LVGL port failed");
        return false;
    }

    /* 保留内部 DMA 内存给 Wi-Fi/I2S。内存充足时使用双缓冲，否则在第一次
     * 分配前主动降级为单缓冲，避免 esp_lvgl_port 的 buf2 失败路径。 */
    uint32_t buffer_pixels = static_cast<uint32_t>(lcd_cfg->lcd_width *
                                                    LVGL_BUFFER_LINES);
    size_t buffer_bytes = static_cast<size_t>(buffer_pixels) * sizeof(uint16_t);
    size_t dma_free = heap_caps_get_free_size(MALLOC_CAP_DMA);
    size_t dma_largest = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
    bool use_double_buffer = dma_largest >= buffer_bytes &&
                             dma_free >= buffer_bytes * 2 + LVGL_DMA_RESERVE_BYTES;
    ESP_LOGI(TAG, "LVGL DMA heap: free=%u largest=%u, buffer=%u x %s",
             (unsigned)dma_free, (unsigned)dma_largest, (unsigned)buffer_bytes,
             use_double_buffer ? "2" : "1");

    /* Display config:
     *   40-line partial buffers, DMA, swap_bytes
     *   rotation from board_devices.yaml: swap_xy=true, mirror_x=true */
    lvgl_port_display_cfg_t disp_cfg = {
        .io_handle    = lcd_handles->io_handle,
        .panel_handle = lcd_handles->panel_handle,
        .buffer_size  = buffer_pixels,
        .double_buffer = use_double_buffer,
        .hres         = lcd_cfg->lcd_width,
        .vres         = lcd_cfg->lcd_height,
        .monochrome   = false,
        /* Rotation values must be same as used in esp_lcd for initial settings of the screen */
        .rotation = {
            .swap_xy  = static_cast<bool>(lcd_cfg->swap_xy),
            .mirror_x = static_cast<bool>(lcd_cfg->mirror_x),
            .mirror_y = static_cast<bool>(lcd_cfg->mirror_y),
        },
        .flags = {
            .buff_dma    = true,
            .buff_spiram = false,
            .swap_bytes  = true,
        },
    };

    if (strcmp(lcd_cfg->sub_type, "spi") == 0) {
        s_disp = lvgl_port_add_disp(&disp_cfg);
    } else {
        ESP_LOGE(TAG, "Unsupported LCD sub_type: %s", lcd_cfg->sub_type);
        return false;
    }
    if (!s_disp) {
        ESP_LOGE(TAG, "Add display to LVGL port failed");
        return false;
    }

    set_lcd_backlight(BRIGHTNESS_DEFAULT);

    /* Register touch input device — matches factory_demo */
    if (s_touch) {
        lvgl_port_touch_cfg_t touch_cfg = {
            .disp   = s_disp,
            .handle = s_touch,
        };
        if (!lvgl_port_add_touch(&touch_cfg)) {
            ESP_LOGE(TAG, "Add touch to LVGL port failed");
            return false;
        }
    }

    ESP_LOGI(TAG, "LVGL port init done");
    return true;
}

/* ── Public API ── */

bool display_init(void)
{
    ESP_LOGI(TAG, "Display init start (esp_board_manager)");

    if (!init_devices()) {
        ESP_LOGE(TAG, "Initialize devices failed");
        return false;
    }

    if (!init_lvgl_port()) {
        ESP_LOGE(TAG, "Initialize LVGL port failed");
        return false;
    }

    ESP_LOGI(TAG, "Display init complete (%dx%d)", lcd_cfg->lcd_width, lcd_cfg->lcd_height);
    return true;
}

bool display_get_info(display_info_t *info)
{
    if (!info) {
        ESP_LOGE(TAG, "Invalid info pointer");
        return false;
    }
    if (!lcd_cfg) {
        ESP_LOGE(TAG, "LCD not initialized");
        return false;
    }
    info->width  = lcd_cfg->lcd_width;
    info->height = lcd_cfg->lcd_height;
    return true;
}

void display_set_brightness(int percent)
{
    set_lcd_backlight(percent);
}

lv_disp_t *display_get_disp(void)
{
    return s_disp;
}
