#pragma once

#include "data_type.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void ui_init(void);
void ui_update(const motion_state_t *motion,
               const imu_fused_t *waist,
               const imu_packet_t *wrist,
               bool wifi_ok, const char *llm_text);
void ui_update_llm(const char *llm_text);

/**
 * @brief Check if user tapped screen to toggle training.
 * @return true if training state should be toggled, false otherwise.
 *         Calling this function clears the flag.
 */
bool ui_check_touch_toggle(void);

#ifdef __cplusplus
}
#endif
