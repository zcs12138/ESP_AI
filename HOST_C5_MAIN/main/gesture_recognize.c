#include "gesture_recognize.h"
#include <math.h>

gesture_cmd_t detect_gesture(const imu_packet_t *wrist)
{
    if (wrist == NULL) return GESTURE_NONE;

    if (wrist->gy > 120.0f)
        return GESTURE_START;

    if (wrist->gy < -120.0f)
        return GESTURE_STOP;

    return GESTURE_NONE;
}