#ifndef _STATE_MACHINE_H_
#define _STATE_MACHINE_H_

#include "data_type.h"

void motion_state_init(motion_state_t *st);
void motion_state_start(motion_state_t *st, motion_type_t motion_type);
void motion_state_stop(motion_state_t *st);
void motion_state_update(motion_state_t *st,
                         const imu_fused_t *waist,
                         const imu_fused_t *wrist);

#endif
