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

/**
 * @brief Get the motion type selected by the user on page 1.
 * @return Selected motion_type_t (MOTION_SQUAT, MOTION_LUNGE, etc.)
 */
motion_type_t ui_get_selected_motion(void);

#ifdef __cplusplus
}
#endif
