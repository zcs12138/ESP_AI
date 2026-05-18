/*
 * Custom device config structs for esp_SensairShuttle board
 * These match the YAML config fields for custom devices.
 */
#pragma once

#include <stdint.h>
#include "driver/i2s_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Config struct for audio_dac custom device */
typedef struct {
    const char *name;
    const char *type;
    const char *chip;
    int16_t     sample_rate_hz;
    int8_t      speaker_p_io;
    int8_t      speaker_n_io;
} dev_custom_audio_dac_config_t;

/**
 * @brief Get the I2S TX channel handle from the audio_dac device.
 *        Call after esp_board_manager_init_device_by_name("audio_dac").
 *        Used to reconfigure PDM slot scaling after esp_codec_dev_open.
 */
i2s_chan_handle_t audio_dac_get_tx_handle(void);

#ifdef __cplusplus
}
#endif
