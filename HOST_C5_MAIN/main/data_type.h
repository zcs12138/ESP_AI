#ifndef _DATA_TYPE_H_
#define _DATA_TYPE_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================= 节点ID ================= */
#define NODE_ID_WAIST   1      // C5腰部主机
#define NODE_ID_WRIST   2      // C3手腕从机

/* ================= ESPNOW数据包 ================= */
/* 必须packed，确保长度=29字节 */
typedef struct __attribute__((packed)) {
    uint8_t  node_id;
    uint32_t timestamp;
    float    ax;
    float    ay;
    float    az;
    float    gx;
    float    gy;
    float    gz;
} imu_packet_t;

/* ================= 六轴融合数据 ================= */
typedef struct {
    float ax, ay, az;
    float gx, gy, gz;

    float roll;
    float pitch;
    float yaw;
} imu_fused_t;

/* ================= 动作阶段 ================= */
typedef enum {
    PHASE_IDLE = 0,
    PHASE_DOWN,
    PHASE_BOTTOM,
    PHASE_UP,
} motion_phase_t;

/* ================= 手势命令 ================= */
typedef enum {
    GESTURE_NONE = 0,
    GESTURE_START,
    GESTURE_STOP,
    GESTURE_NEXT
} gesture_cmd_t;

/* ================= 评分 ================= */
typedef struct {
    float stability;
    float symmetry;
    float coherence;
    float overall;
    bool  has_anomaly;
} score_t;

/* ================= 动作状态 ================= */
typedef struct {
    motion_phase_t phase;
    uint32_t rep_count;
    bool is_training;
    float waist_pitch_peak;
    float wrist_var_peak;
} motion_state_t;

#ifdef __cplusplus
}
#endif

#endif