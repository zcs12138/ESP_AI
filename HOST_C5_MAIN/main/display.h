/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t width;
    uint16_t height;
} display_info_t;

/**
 * @brief Initialize LCD display, touch, and LVGL port.
 *
 * Follows factory_demo initialization flow:
 *   1. Retrieve LCD handles from esp_board_manager (ILI9341 driver + vendor init)
 *   2. Initialize CST816S touch driver via I2C (shared with BMI270)
 *   3. LVGL port with DMA double-buffered display + touch input
 *   4. Register LVGL lock/unlock callbacks
 *
 * @return true on success, false on failure
 */
bool display_init(void);

/**
 * @brief Get display width and height
 */
bool display_get_info(display_info_t *info);

/**
 * @brief Set LCD backlight brightness (0-100%)
 */
void display_set_brightness(int percent);

/**
 * @brief Get the LVGL display handle
 */
lv_disp_t *display_get_disp(void);

#ifdef __cplusplus
}
#endif
