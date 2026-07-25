#ifndef _FUSION_H_
#define _FUSION_H_

#include "data_type.h"

#ifdef __cplusplus
extern "C" {
#endif

void fusion_init(void);
void fusion_update(const imu_packet_t *waist_raw, bool waist_valid,
                   const imu_packet_t *wrist_raw, bool wrist_new,
                   imu_fused_t *waist_out,
                   imu_fused_t *wrist_out);

#ifdef __cplusplus
}
#endif

#endif
