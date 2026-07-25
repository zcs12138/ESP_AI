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
                bool wifi_ok, bool wrist_ok, const char *llm_text);
void ui_update_llm(const char *llm_text);

/**
 * @brief Check if user tapped screen to toggle training.
 * @return true if training state should be toggled, false otherwise.
 *         Calling this function clears the flag.
 */
bool ui_check_touch_toggle(void);

/**
 * @brief Check if user tapped the calibration button.
 * @return true if calibration should start, false otherwise.
 *         Calling this function clears the flag.
 */
bool ui_check_calib_toggle(void);

/**
 * @brief Get the motion type selected by the user on page 1.
 * @return Selected motion_type_t (MOTION_SQUAT, MOTION_LUNGE, etc.)
 */
motion_type_t ui_get_selected_motion(void);

/**
 * @brief Update score display on page 2.
 * @param overall Overall score (0-100)
 * @param grade Score grade text
 */
void ui_update_score(const score_t *score);

/**
 * @brief Update calibration status display on page 1.
 * @param has_template Whether current motion type has a stored template.
 * @param calib_state 0=idle, 1=recording, 2=done
 * @param progress Current rep count / target
 * @param error_code Failure reason when calib_state=3
 */
void ui_update_calib_status(bool has_template, int calib_state,
                            int progress, int target, int error_code);

#ifdef __cplusplus
}
#endif
