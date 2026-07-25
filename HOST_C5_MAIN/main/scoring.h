#pragma once

#include "data_type.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化评分模块
 */
void scoring_init(void);

/**
 * @brief 提交一次动作的评分数据（每个动作周期结束时调用）
 * @param mse 模板比对的 MSE 值
 * @param waist 腰部融合数据（当前周期最后一个采样点）
 * @param wrist 手腕融合数据
 */
void scoring_submit_rep(float mse, const imu_fused_t *waist_samples,
                        const imu_fused_t *wrist_samples, int count);

/**
 * @brief 获取当前累计评分
 */
score_t scoring_get(void);

/**
 * @brief 获取评分文字描述
 */
const char *scoring_get_grade(float overall);

/**
 * @brief 重置评分（开始新训练时调用）
 */
void scoring_reset(void);

#ifdef __cplusplus
}
#endif
