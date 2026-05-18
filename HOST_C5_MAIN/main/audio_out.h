#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize audio output (speaker via PDM)
 * @return true on success
 */
bool audio_out_init(void);

/**
 * @brief Play raw PCM audio data (16-bit mono)
 * @param data    Pointer to PCM data
 * @param len     Length in bytes
 * @return true on success
 */
bool audio_out_play(const int16_t *data, size_t len);

/**
 * @brief Play a tone at given frequency for given duration
 * @param freq_hz   Frequency in Hz
 * @param duration_ms  Duration in milliseconds
 * @return true on success
 */
bool audio_out_tone(uint32_t freq_hz, uint32_t duration_ms);

/**
 * @brief Check if audio is initialized
 */
bool audio_out_is_ready(void);

#ifdef __cplusplus
}
#endif
