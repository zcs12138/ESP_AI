#ifndef _ESPNOW_RECV_H_
#define _ESPNOW_RECV_H_

#include <stdbool.h>
#include "data_type.h"

void espnow_recv_init(void);
bool get_wrist_data(imu_packet_t *out);

#endif