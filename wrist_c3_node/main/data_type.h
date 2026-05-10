#ifndef _DATA_TYPE_H_
#define _DATA_TYPE_H_

#include <stdint.h>

typedef struct __attribute__((packed)) {
    uint8_t  node_id;
    uint32_t timestamp;
    float    ax, ay, az;
    float    gx, gy, gz;
} imu_packet_t;

#define NODE_ID_WRIST   2

#endif
