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
    int64_t timestamp_us;
    float ax, ay, az;
    float gx, gy, gz;

    float roll;
    float pitch;
    float yaw;

    /* Mahony 四元数估计出的机体坐标系重力方向。与瞬时线性加速度分离，
     * 用于任意佩戴方向下的相对倾角检测。 */
    float grav_x;
    float grav_y;
    float grav_z;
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
    /* Monotonic completion event. Consumers must not infer a completed rep
     * from phase transitions because a timeout also returns to IDLE. */
    uint32_t rep_event_id;
    bool is_training;
    float waist_pitch_peak;
    float wrist_var_peak;
    float pitch_baseline;       // 训练开始时的基准 pitch
    float roll_baseline;        // 训练开始时的基准 roll
    float az_peak;              // 垂直加速度峰值 (用于跳跃检测)

    /* 佩戴姿态自校准。gravity_* 保存开始训练时的重力方向，因此主机
     * 平放、竖放或略微倾斜佩戴都使用同一套相对角度状态机。 */
    float gravity_x;
    float gravity_y;
    float gravity_z;
    float acc_norm_baseline;    // 当前佩戴静止时的实际加速度模长
    float gyro_bias_x;          // 当前佩戴静止时的陀螺仪零偏
    float gyro_bias_y;
    float gyro_bias_z;
    float waist_tilt;           // 相对开始姿态的方向无关倾角（度）
    float motion_peak;          // 当前动作周期最大相对倾角（度）
    float dynamic_acc_peak;     // 当前动作周期最大 |加速度模长-1g|
    float last_motion_value;
    float motion_energy;        // 低通后的运动强度，用于带滞回的动/静判断
    float rest_energy;          // 待机时自适应传感器噪声底
    float vertical_accel;       // 重力轴线性加速度低通值 (g)
    float vertical_velocity;    // 短时积分，仅用于判断运动方向
    int8_t down_direction;      // 第一次下降脉冲的符号
    uint8_t reverse_samples;    // 反向运动防抖计数
    uint16_t baseline_samples;
    uint16_t phase_samples;
    uint16_t cycle_samples;      // 当前完整动作累计采样数
    uint16_t quiet_samples;
    uint16_t active_samples;
    bool baseline_ready;
    bool cycle_armed;            // 回到起始姿态并站稳后才允许下一次动作
} motion_state_t;

#ifdef __cplusplus
}
#endif

#endif
