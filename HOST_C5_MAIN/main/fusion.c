#include "fusion.h"
#include "mahony.h"
#include "esp_timer.h"

static mahony_t s_waist_mahony;
static mahony_t s_wrist_mahony;
static int64_t  s_last_time_us = 0;

void fusion_init(void)
{
    /* Kp=10, Ki=0 → 纯比例修正 */
    mahony_init(&s_waist_mahony, 10.0f, 0.0f);
    mahony_init(&s_wrist_mahony, 10.0f, 0.0f);
    s_last_time_us = esp_timer_get_time();
}

void fusion_update(const imu_packet_t *waist_raw,
                   const imu_packet_t *wrist_raw,
                   imu_fused_t *waist_out,
                   imu_fused_t *wrist_out)
{
    int64_t now_us = esp_timer_get_time();
    float dt = (now_us - s_last_time_us) / 1000000.0f;
    s_last_time_us = now_us;
    /* 钳位防止异常值: 最小1ms, 最大200ms */
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.2f)   dt = 0.2f;

    /* 腰部 Mahony 融合 */
    mahony_update(&s_waist_mahony,
                  waist_raw->gx, waist_raw->gy, waist_raw->gz,
                  waist_raw->ax, waist_raw->ay, waist_raw->az,
                  dt);
    waist_out->ax = waist_raw->ax;
    waist_out->ay = waist_raw->ay;
    waist_out->az = waist_raw->az;
    waist_out->gx = waist_raw->gx;
    waist_out->gy = waist_raw->gy;
    waist_out->gz = waist_raw->gz;
    mahony_get_euler(&s_waist_mahony,
                     &waist_out->roll, &waist_out->pitch, &waist_out->yaw);

    /* 腕部 Mahony 融合 */
    mahony_update(&s_wrist_mahony,
                  wrist_raw->gx, wrist_raw->gy, wrist_raw->gz,
                  wrist_raw->ax, wrist_raw->ay, wrist_raw->az,
                  dt);
    wrist_out->ax = wrist_raw->ax;
    wrist_out->ay = wrist_raw->ay;
    wrist_out->az = wrist_raw->az;
    wrist_out->gx = wrist_raw->gx;
    wrist_out->gy = wrist_raw->gy;
    wrist_out->gz = wrist_raw->gz;
    mahony_get_euler(&s_wrist_mahony,
                     &wrist_out->roll, &wrist_out->pitch, &wrist_out->yaw);
}
