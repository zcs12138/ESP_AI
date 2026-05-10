#include "display.h"
#include "imu_host.h"

#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "driver/gpio.h"
#include "esp_lvgl_port.h"
#include "driver/spi_master.h"
#include "i2c_bus.h"
#include "esp_log.h"
#include "lvgl.h"

static const char *TAG = "display";

/* ── Pin definitions (ESP-SensairShuttle) ── */
#define LCD_SCLK_GPIO   24
#define LCD_MOSI_GPIO   23
#define LCD_CS_GPIO     25
#define LCD_DC_GPIO     26
#define LCD_PWR_GPIO    5       /* GPIO5 controls screen power */

#define LCD_H_RES       240
#define LCD_V_RES       284
#define LCD_PCLK_HZ     (20 * 1000 * 1000)
#define LCD_SPI_HOST    SPI2_HOST

#define TOUCH_I2C_ADDR  0x15

static esp_lcd_panel_handle_t   s_panel  = NULL;
static lv_disp_t               *s_disp   = NULL;

/* ── CST816S raw touch via i2c_bus ── */
static i2c_bus_device_handle_t  s_touch_dev = NULL;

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

    bool touching = (buf[0] & 0x01) != 0;
    if (!touching) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    uint16_t raw_x = ((uint16_t)(buf[2] & 0x0F) << 8) | buf[3];
    uint16_t raw_y = ((uint16_t)(buf[4] & 0x0F) << 8) | buf[5];
    data->point.x = LCD_H_RES - 1 - raw_x;
    data->point.y = LCD_V_RES - 1 - raw_y;
    data->state = LV_INDEV_STATE_PRESSED;
}

/* ════════════════════════════════════════════════════════════════════ */
bool display_init(void)
{
    esp_err_t ret;

    /* ── 0. Power on LCD ── */
    gpio_set_direction((gpio_num_t)LCD_PWR_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)LCD_PWR_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(150));

    /* ── 1. SPI bus ── */
    ESP_LOGI(TAG, "Init SPI bus");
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

    /* ── 2. LCD panel IO ── */
    ESP_LOGI(TAG, "Init LCD panel IO");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.cs_gpio_num       = LCD_CS_GPIO;
    io_cfg.dc_gpio_num       = LCD_DC_GPIO;
    io_cfg.spi_mode          = 3;
    io_cfg.pclk_hz           = LCD_PCLK_HZ;
    io_cfg.trans_queue_depth = 10;
    io_cfg.lcd_cmd_bits      = 8;
    io_cfg.lcd_param_bits    = 8;
    io_cfg.flags.sio_mode    = false;
    ret = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_cfg, &io_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Panel IO init failed: %s", esp_err_to_name(ret));
        return false;
    }

    /* ── 3. ST7789P3 panel ── */
    ESP_LOGI(TAG, "Init ST7789P3 panel");
    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = -1;
    panel_cfg.rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_BGR;
    panel_cfg.bits_per_pixel = 16;
    panel_cfg.vendor_config  = NULL;
    ret = esp_lcd_new_panel_st7789(io_handle, &panel_cfg, &s_panel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ST7789P3 init failed: %s", esp_err_to_name(ret));
        return false;
    }

    esp_lcd_panel_reset(s_panel);
    esp_lcd_panel_init(s_panel);

    /* ── ST7789P3 vendor init (from official factory_demo) ── */
    esp_lcd_panel_io_tx_param(io_handle, 0xB2, (uint8_t[]){0x0C, 0x0C, 0x00, 0x33, 0x33}, 5);
    esp_lcd_panel_io_tx_param(io_handle, 0xB7, (uint8_t[]){0x05}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xBB, (uint8_t[]){0x21}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xC0, (uint8_t[]){0x2C}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xC2, (uint8_t[]){0x01}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xC3, (uint8_t[]){0x15}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xC6, (uint8_t[]){0x0F}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xD0, (uint8_t[]){0xA7}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xD0, (uint8_t[]){0xA4, 0xA1}, 2);
    esp_lcd_panel_io_tx_param(io_handle, 0xD6, (uint8_t[]){0xA1}, 1);
    esp_lcd_panel_io_tx_param(io_handle, 0xE0, (uint8_t[]){0xF0,0x05,0x0E,0x08,0x0A,0x17,0x39,0x54,
                                   0x4E,0x37,0x12,0x12,0x31,0x37}, 14);
    esp_lcd_panel_io_tx_param(io_handle, 0xE1, (uint8_t[]){0xF0,0x10,0x14,0x0D,0x0B,0x05,0x39,0x44,
                                   0x4D,0x38,0x14,0x14,0x2E,0x35}, 14);
    esp_lcd_panel_io_tx_param(io_handle, 0xE4, (uint8_t[]){0x23, 0x00, 0x00}, 3);
    esp_lcd_panel_io_tx_param(io_handle, 0x21, NULL, 0);
    esp_lcd_panel_io_tx_param(io_handle, 0x29, NULL, 0);

    esp_lcd_panel_swap_xy(s_panel, true);
    esp_lcd_panel_mirror(s_panel, true, false);
    esp_lcd_panel_invert_color(s_panel, true);
    esp_lcd_panel_disp_on_off(s_panel, true);

    /* ── 4. Touch (CST816S via shared I2C bus) ── */
    ESP_LOGI(TAG, "Init CST816S touch");
    i2c_bus_handle_t i2c_bus = imu_host_get_i2c_bus();
    if (i2c_bus) {
        s_touch_dev = i2c_bus_device_create(i2c_bus, TOUCH_I2C_ADDR, 400000);
        if (s_touch_dev) {
            ESP_LOGI(TAG, "CST816S touch device created");
        } else {
            ESP_LOGW(TAG, "CST816S I2C device create failed (touch disabled)");
        }
    }

    /* ── 5. LVGL port ── */
    ESP_LOGI(TAG, "Init LVGL port");
    lvgl_port_cfg_t lvgl_cfg = {};
    lvgl_cfg.task_priority     = 4;
    lvgl_cfg.task_stack        = 4096;
    lvgl_cfg.task_affinity     = 0;
    lvgl_cfg.task_max_sleep_ms = 500;
    lvgl_cfg.timer_period_ms   = 5;
    ret = lvgl_port_init(&lvgl_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LVGL port init failed: %s", esp_err_to_name(ret));
        return false;
    }

    /* ── 6. Add display to LVGL ── */
    ESP_LOGI(TAG, "Add display to LVGL");
    lvgl_port_display_cfg_t disp_cfg = {};
    disp_cfg.io_handle    = io_handle;
    disp_cfg.panel_handle = s_panel;
    disp_cfg.buffer_size  = LCD_H_RES * 50;
    disp_cfg.double_buffer = false;
    disp_cfg.hres         = LCD_H_RES;
    disp_cfg.vres         = LCD_V_RES;
    disp_cfg.monochrome   = false;
    disp_cfg.rotation.swap_xy  = true;
    disp_cfg.rotation.mirror_x = true;
    disp_cfg.rotation.mirror_y = false;
    disp_cfg.flags.buff_dma    = true;
    disp_cfg.flags.swap_bytes  = true;

    s_disp = lvgl_port_add_disp(&disp_cfg);
    if (!s_disp) {
        ESP_LOGE(TAG, "Add display failed");
        return false;
    }

    /* ── 7. Add touch input ── */
    if (s_touch_dev) {
        lv_indev_t *indev = lv_indev_create();
        if (indev) {
            lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
            lv_indev_set_read_cb(indev, cst816s_read);
        } else {
            ESP_LOGW(TAG, "Create touch indev failed");
        }
    }

    ESP_LOGI(TAG, "Display init complete (%dx%d)", LCD_H_RES, LCD_V_RES);
    return true;
}

void display_set_brightness(int percent)
{
    (void)percent;
}
