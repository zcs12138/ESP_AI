#include "display.h"
#include "imu_host.h"

#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "driver/gpio.h"
#include "esp_lvgl_port.h"
#include "driver/spi_master.h"
#include "i2c_bus.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "lvgl.h"

static const char *TAG = "display";

#define LCD_SCLK_GPIO   24
#define LCD_MOSI_GPIO   23
#define LCD_CS_GPIO     25
#define LCD_DC_GPIO     26
#define LCD_PWR_GPIO    5

#define LCD_H_RES       240
#define LCD_V_RES       284
#define LCD_PCLK_HZ     (20 * 1000 * 1000)
#define LCD_SPI_HOST    SPI2_HOST

#define TOUCH_I2C_ADDR  0x15

static esp_lcd_panel_handle_t   s_panel  = NULL;
static lv_disp_t               *s_disp   = NULL;
static i2c_bus_device_handle_t  s_touch_dev = NULL;

/* Touch coordinate transform matching board_devices.yaml touch_config flags:
 *   swap_xy=true, mirror_x=true, mirror_y=true
 * CST816S reports in physical 240×284 space; we map to LVGL rotated
 * 284×240 landscape (matching display rotation: swap_xy + mirror_x). */
static void cst816s_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    if (!s_touch_dev) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    uint8_t buf[6] = {0};
    if (i2c_bus_read_bytes(s_touch_dev, 0x02, sizeof(buf), buf) != ESP_OK) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    if (!(buf[0] & 0x01)) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    uint16_t raw_x = ((uint16_t)(buf[2] & 0x0F) << 8) | buf[3];  /* 0..239 */
    uint16_t raw_y = ((uint16_t)(buf[4] & 0x0F) << 8) | buf[5];  /* 0..283 */

    /* swap_xy: map physical portrait → landscape */
    uint16_t x = raw_y;   /* now 0..283 */
    uint16_t y = raw_x;   /* now 0..239 */

    /* mirror_x (within 284-wide landscape) */
    x = 283 - x;
    /* mirror_y (within 240-tall landscape) */
    y = 239 - y;

    data->point.x = x;
    data->point.y = y;
    data->state = LV_INDEV_STATE_PRESSED;
}

bool display_init(void)
{
    esp_err_t ret;

    /* Power on LCD */
    gpio_set_direction((gpio_num_t)LCD_PWR_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)LCD_PWR_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(150));

    /* SPI bus — match board_peripherals.yaml: 3-wire, max 3600 bytes */
    spi_bus_config_t bus_cfg = {};
    bus_cfg.sclk_io_num     = LCD_SCLK_GPIO;
    bus_cfg.mosi_io_num     = LCD_MOSI_GPIO;
    bus_cfg.miso_io_num     = -1;
    bus_cfg.quadwp_io_num   = -1;
    bus_cfg.quadhd_io_num   = -1;
    bus_cfg.max_transfer_sz = LCD_H_RES * 50 * sizeof(uint16_t);
    ret = spi_bus_initialize(LCD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return false;
    }

    /* Panel IO — sio_mode=true for 3-wire SPI (no MISO) */
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.cs_gpio_num       = LCD_CS_GPIO;
    io_cfg.dc_gpio_num       = LCD_DC_GPIO;
    io_cfg.spi_mode          = 3;
    io_cfg.pclk_hz           = LCD_PCLK_HZ;
    io_cfg.trans_queue_depth = 10;
    io_cfg.lcd_cmd_bits      = 8;
    io_cfg.lcd_param_bits    = 8;
    io_cfg.flags.sio_mode    = true;   /* 3-wire SPI: no MISO */
    ret = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_cfg, &io_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Panel IO create failed: %s", esp_err_to_name(ret));
        return false;
    }

    /* ST7789P3 panel — 1.83" 240x284, 4-line SPI */
    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = -1;
    panel_cfg.rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_BGR;
    panel_cfg.bits_per_pixel = 16;
    panel_cfg.vendor_config  = NULL;
    /* reset_active_high matches board config */
    panel_cfg.flags.reset_active_high = true;
    ret = esp_lcd_new_panel_st7789(io_handle, &panel_cfg, &s_panel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ST7789 panel create failed: %s", esp_err_to_name(ret));
        return false;
    }

    esp_lcd_panel_reset(s_panel);
    esp_lcd_panel_init(s_panel);

    /* Vendor init for ST7789P3 (1.83" 240x284, 4-line SPI)
     * Matches SensairShuttle board panel initialization */
    esp_lcd_panel_io_tx_param(io_handle, 0x11, NULL, 0);  /* Sleep out */
    vTaskDelay(pdMS_TO_TICKS(120));
    esp_lcd_panel_io_tx_param(io_handle, 0x3A, (uint8_t[]){0x05}, 1);  /* COLMOD: 16-bit RGB565 */
    esp_lcd_panel_io_tx_param(io_handle, 0xB2, (uint8_t[]){0x0C,0x0C,0x00,0x33,0x33}, 5);  /* Porch */
    esp_lcd_panel_io_tx_param(io_handle, 0xB7, (uint8_t[]){0x05}, 1);   /* Gate Control */
    esp_lcd_panel_io_tx_param(io_handle, 0xBB, (uint8_t[]){0x21}, 1);   /* VCOM */
    esp_lcd_panel_io_tx_param(io_handle, 0xC0, (uint8_t[]){0x2C}, 1);   /* LCM Control */
    esp_lcd_panel_io_tx_param(io_handle, 0xC2, (uint8_t[]){0x01}, 1);   /* VDV/VRH Enable */
    esp_lcd_panel_io_tx_param(io_handle, 0xC3, (uint8_t[]){0x15}, 1);   /* VRH Set */
    esp_lcd_panel_io_tx_param(io_handle, 0xC6, (uint8_t[]){0x0F}, 1);   /* Frame Rate */
    esp_lcd_panel_io_tx_param(io_handle, 0xD0, (uint8_t[]){0xA7}, 1);   /* Power Control 1 */
    esp_lcd_panel_io_tx_param(io_handle, 0xD0, (uint8_t[]){0xA4,0xA1}, 2);  /* Power Control 2 */
    esp_lcd_panel_io_tx_param(io_handle, 0xD6, (uint8_t[]){0xA1}, 1);   /* Gate output GND in sleep */
    esp_lcd_panel_io_tx_param(io_handle, 0xE0, (uint8_t[]){0xF0,0x05,0x0E,0x08,0x0A,0x17,0x39,0x54,0x4E,0x37,0x12,0x12,0x31,0x37}, 14);  /* PVGAM */
    esp_lcd_panel_io_tx_param(io_handle, 0xE1, (uint8_t[]){0xF0,0x10,0x14,0x0D,0x0B,0x05,0x39,0x44,0x4D,0x38,0x14,0x14,0x2E,0x35}, 14);  /* NVGAM */
    esp_lcd_panel_io_tx_param(io_handle, 0xE4, (uint8_t[]){0x23,0x00,0x00}, 3);  /* Gate position */
    esp_lcd_panel_io_tx_param(io_handle, 0x21, NULL, 0);  /* Inversion on */
    esp_lcd_panel_io_tx_param(io_handle, 0x29, NULL, 0);  /* Display on */

    /* Panel stays in native orientation (portrait 240x284).
     * All rotation is handled by the LVGL port config below.
     * MADCTL (0x36) is left at the ST7789 driver default —
     * the driver sets BGR order from rgb_ele_order config. */
    esp_lcd_panel_disp_on_off(s_panel, true);

    /* LVGL port — internal RAM (ESP32-C5 PSRAM needs careful init order) */
    lvgl_port_cfg_t lvgl_cfg = {};
    lvgl_cfg.task_priority     = 4;
    lvgl_cfg.task_stack        = 20 * 1024;
    lvgl_cfg.task_affinity     = 0;
    lvgl_cfg.task_max_sleep_ms = 500;
    lvgl_cfg.timer_period_ms   = 5;
    ret = lvgl_port_init(&lvgl_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LVGL port init failed: %s", esp_err_to_name(ret));
        return false;
    }

    /* Display — mirror rotation from panel API */
    lvgl_port_display_cfg_t disp_cfg = {};
    disp_cfg.io_handle    = io_handle;
    disp_cfg.panel_handle = s_panel;
    disp_cfg.buffer_size  = LCD_H_RES * 50;
    disp_cfg.double_buffer = true;
    disp_cfg.hres         = LCD_V_RES;  /* 284 — match factory_demo board_devices.yaml */
    disp_cfg.vres         = LCD_H_RES;  /* 240 — display is physically 240×284, used as 284×240 landscape */
    disp_cfg.monochrome   = false;
    disp_cfg.rotation.swap_xy  = true;
    disp_cfg.rotation.mirror_x = true;
    disp_cfg.rotation.mirror_y = false;
    disp_cfg.flags.buff_dma    = true;
    disp_cfg.flags.buff_spiram = false;
    disp_cfg.flags.swap_bytes  = true;

    s_disp = lvgl_port_add_disp(&disp_cfg);
    if (!s_disp) {
        ESP_LOGW(TAG, "DMA buffer failed, falling back to heap buffer");
        disp_cfg.flags.buff_dma = false;
        disp_cfg.buffer_size = LCD_H_RES * 20;
        disp_cfg.double_buffer = false;
        s_disp = lvgl_port_add_disp(&disp_cfg);
        if (!s_disp) {
            ESP_LOGE(TAG, "LVGL add disp failed even with fallback");
            return false;
        }
    }

    /* Touch */
    i2c_bus_handle_t i2c_bus = imu_host_get_i2c_bus();
    if (i2c_bus) {
        s_touch_dev = i2c_bus_device_create(i2c_bus, TOUCH_I2C_ADDR, 400000);
        if (s_touch_dev) {
            lv_indev_t *indev = lv_indev_create();
            if (indev) {
                lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
                lv_indev_set_read_cb(indev, cst816s_read);
                lv_indev_set_disp(indev, s_disp);
            }
        } else {
            ESP_LOGW(TAG, "Touch device create failed (addr 0x%02X)", TOUCH_I2C_ADDR);
        }
    } else {
        ESP_LOGW(TAG, "I2C bus not ready, touch skipped");
    }

    ESP_LOGI(TAG, "Display init done (%dx%d)", LCD_H_RES, LCD_V_RES);
    return true;
}

void display_set_brightness(int percent)
{
    (void)percent;
}
