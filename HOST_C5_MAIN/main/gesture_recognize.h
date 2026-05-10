#ifndef _GESTURE_RECOGNIZE_H_
#define _GESTURE_RECOGNIZE_H_

#include "data_type.h"

gesture_cmd_t detect_gesture(const imu_packet_t *wrist);

#endif