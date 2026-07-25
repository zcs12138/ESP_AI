/*
 * Audio Output — PDM speaker via I2S direct write
 */
#include "audio_out.h"

#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_board_manager.h"
#include "esp_board_manager_includes.h"
#include "board_custom_configs.h"
#include "driver/i2s_pdm.h"

static const char *TAG = "audio_out";

#define AUDIO_SAMPLE_RATE   16000

static i2s_chan_handle_t s_tx_handle = NULL;
static bool s_audio_ready = false;

bool audio_out_init(void)
{
    if (s_audio_ready) return true;

    esp_err_t ret = esp_board_manager_init_device_by_name("audio_dac");
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init audio_dac: %s", esp_err_to_name(ret));
        return false;
    }

    s_tx_handle = audio_dac_get_tx_handle();
    if (s_tx_handle == NULL) {
        ESP_LOGE(TAG, "Failed to get audio_dac TX handle");
        return false;
    }

    /* Reconfigure PDM scaling for better volume.
     * Must disable channel first for reconfig to take effect reliably on ESP32-C5. */
    esp_err_t r;
    r = i2s_channel_disable(s_tx_handle);
    ESP_LOGI(TAG, "PDM disable: %s", esp_err_to_name(r));

    i2s_pdm_tx_clk_config_t clk_cfg = {
        .clk_src = I2S_CLK_SRC_DEFAULT,
        .up_sample_fs = 480,
        .mclk_multiple = I2S_MCLK_MULTIPLE_256,
    };
    r = i2s_channel_reconfig_pdm_tx_clock(s_tx_handle, &clk_cfg);
    ESP_LOGI(TAG, "PDM clock reconfig: %s", esp_err_to_name(r));

    i2s_pdm_tx_slot_config_t slot_cfg = {
        .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
        .slot_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
        .slot_mode = I2S_SLOT_MODE_MONO,
        .sd_scale = I2S_PDM_SIG_SCALING_MUL_2,
        .hp_scale = I2S_PDM_SIG_SCALING_MUL_2,
        .lp_scale = I2S_PDM_SIG_SCALING_MUL_2,
        .sinc_scale = I2S_PDM_SIG_SCALING_MUL_2,
    };
    r = i2s_channel_reconfig_pdm_tx_slot(s_tx_handle, &slot_cfg);
    ESP_LOGI(TAG, "PDM slot reconfig: %s", esp_err_to_name(r));

    r = i2s_channel_enable(s_tx_handle);
    ESP_LOGI(TAG, "PDM enable: %s (up_sample_fs=%d scaling=MUL_2)",
             esp_err_to_name(r), clk_cfg.up_sample_fs);

    s_audio_ready = true;
    ESP_LOGI(TAG, "Audio output initialized (PDM, %d Hz)", AUDIO_SAMPLE_RATE);
    return true;
}

bool audio_out_play(const int16_t *data, size_t len)
{
    if (!s_audio_ready || !data || len == 0) return false;

    size_t bytes_written = 0;
    esp_err_t ret = i2s_channel_write(s_tx_handle, data, len,
                                       &bytes_written, pdMS_TO_TICKS(1000));
    return (ret == ESP_OK && bytes_written == len);
}

bool audio_out_tone(uint32_t freq_hz, uint32_t duration_ms)
{
    if (!s_audio_ready || freq_hz == 0 || duration_ms == 0) return false;

    size_t num_samples = AUDIO_SAMPLE_RATE * duration_ms / 1000;
    int16_t *buf = heap_caps_malloc(num_samples * sizeof(int16_t), MALLOC_CAP_DEFAULT);
    if (!buf) {
        ESP_LOGE(TAG, "Failed to allocate tone buffer");
        return false;
    }

    /* Generate sine wave */
    float phase_inc = 2.0f * 3.14159265f * freq_hz / AUDIO_SAMPLE_RATE;
    for (size_t i = 0; i < num_samples; i++) {
        float sample = sinf(phase_inc * i) * 16000.0f;
        buf[i] = (int16_t)sample;
    }

    bool ok = audio_out_play(buf, num_samples * sizeof(int16_t));
    free(buf);
    return ok;
}

bool audio_out_is_ready(void)
{
    return s_audio_ready;
}
