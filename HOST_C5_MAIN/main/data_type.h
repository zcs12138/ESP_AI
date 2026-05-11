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

/* ================= 动作类型 ================= */
typedef enum {
    MOTION_UNKNOWN = 0,
    MOTION_SQUAT,           // 深蹲：腰部 pitch 大幅变化
    MOTION_LUNGE,           // 弓步：pitch 中幅 + 手腕前伸
    MOTION_SITUP,           // 仰卧起坐：pitch 持续变化，手腕稳定
    MOTION_JUMP,            // 开合跳/纵跳：垂直加速度大，pitch 小
    MOTION_SIDEBEND,        // 体侧屈：腰部 roll 变化
    MOTION_BICEP_CURL,      // 二头弯举：手腕周期运动，腰部稳定
    MOTION_OVERHEAD_PRESS,  // 肩推：手腕垂直加速度，腰部稳定
    MOTION_ARM_RAISE,       // 手臂前举/侧举：手腕持续位置变化
} motion_type_t;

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
    motion_type_t  motion_type;
    uint32_t rep_count;
    bool is_training;
    float waist_pitch_peak;
    float wrist_var_peak;
    float pitch_baseline;       // 训练开始时的基准 pitch
    float roll_baseline;        // 训练开始时的基准 roll
    float az_peak;              // 垂直加速度峰值 (用于跳跃检测)
} motion_state_t;

#ifdef __cplusplus
}
#endif

#endif
