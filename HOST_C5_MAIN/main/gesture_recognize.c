#include "gesture_recognize.h"
#include <math.h>

#define GESTURE_COOLDOWN 50 /* 500ms at 100Hz */

gesture_cmd_t detect_gesture(const imu_packet_t *wrist)
{
    static int cooldown = 0;

    if (cooldown > 0) {
        cooldown--;
        return GESTURE_NONE;
    }

    if (wrist == NULL) return GESTURE_NONE;

    if (wrist->gy > 120.0f) {
        cooldown = GESTURE_COOLDOWN;
        return GESTURE_START;
    }

    if (wrist->gy < -120.0f) {
        cooldown = GESTURE_COOLDOWN;
        return GESTURE_STOP;
    }

    return GESTURE_NONE;
}