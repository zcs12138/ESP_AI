#ifndef ESPNOW_SEND_H
#define ESPNOW_SEND_H

#include "data_type.h"

void espnow_send_init(void);
void espnow_send_imu(imu_packet_t *pkt);

#endif
