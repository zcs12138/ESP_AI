#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "data_type.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 模板参数 */
#define TMPL_POINTS     50      /* 每个动作周期归一化为50个采样点 */
#define TMPL_FEATURES   5       /* 相对姿态特征，动作起点自动归零 */
#define MAX_EXERCISES   (MOTION_ARM_RAISE + 1)

/* 模板结构 */
typedef struct {
    float    data[TMPL_POINTS][TMPL_FEATURES];  /* 归一化特征序列 */
    uint32_t checksum;                           /* 校验和 */
    uint8_t  sample_count;                       /* 录制时采样次数 */
    uint8_t  version;                            /* 模板版本 */
    uint16_t reserved;                           /* 对齐 */
} motion_template_t;

/* 校准状态 */
typedef enum {
    CALIB_IDLE = 0,         /* 未校准 */
    CALIB_RECORDING,        /* 录制中 */
    CALIB_DONE,             /* 校准完成 */
    CALIB_FAILED,           /* 录制窗口无有效完整动作 */
} calib_state_t;

typedef enum {
    CALIB_ERR_NONE = 0,
    CALIB_ERR_TOO_SHORT,
    CALIB_ERR_NO_MOTION,
    CALIB_ERR_MULTIPLE_MOTIONS,
    CALIB_ERR_NOT_RETURNED,
    CALIB_ERR_BUFFER_FULL,
    CALIB_ERR_SAVE_FAILED,
    CALIB_ERR_NO_MEMORY,
    CALIB_ERR_WRIST_MISSING,
} calib_error_t;

/* 校准进度 */
typedef struct {
    calib_state_t state;
    int           target_reps;       /* 手动窗口内要求的动作次数（固定为1） */
    int           current_reps;      /* 自动检测到的完整动作次数 */
    motion_type_t motion_type;       /* 正在校准的动作 */
    calib_error_t error;             /* 失败原因 */
} calib_progress_t;

/**
 * @brief 初始化模板模块（从NVS加载已有模板）
 */
void motion_template_init(void);

/**
 * @brief 检查指定动作是否有已存储的模板
 */
bool motion_template_has(motion_type_t mt);

/**
 * @brief 第一次按键：开始一个手动校准窗口
 * @param mt 动作类型
 */
bool motion_template_calib_start(motion_type_t mt);

/**
 * @brief 第二次按键：结束窗口，自动裁剪并校验一个主要动作
 * @return true=模板保存成功，false=窗口无有效完整动作
 */
bool motion_template_calib_finish(void);

/**
 * @brief 校准窗口内喂入一帧数据，持续采样并记录自动周期边界
 * @param waist 腰部融合数据
 * @param wrist 手腕融合数据
 * @param st 当前动作状态（用于检测周期边界）
 */
void motion_template_calib_feed(const imu_fused_t *waist,
                                const imu_fused_t *wrist,
                                const motion_state_t *st);

/**
 * @brief 获取校准进度
 */
calib_progress_t motion_template_calib_get_progress(void);

/**
 * @brief 取消校准
 */
void motion_template_calib_cancel(void);

/**
 * @brief 训练模式下，比对当前动作周期与模板
 * @param mt 动作类型
 * @param waist_samples 本周期腰部数据数组
 * @param wrist_samples 本周期手腕数据数组
 * @param count 采样点数
 * @param out_mse 输出: 均方误差（越小越标准）
 * @return true=标准, false=偏差过大
 */
bool motion_template_compare(motion_type_t mt,
                             const imu_fused_t *waist_samples,
                             const imu_fused_t *wrist_samples,
                             int count,
                             float *out_mse);

/**
 * @brief 删除指定动作的模板
 */
void motion_template_delete(motion_type_t mt);

/**
 * @brief 获取动作类型的中文名称
 */
const char *motion_template_name(motion_type_t mt);

#ifdef __cplusplus
}
#endif
