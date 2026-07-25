#include "fusion.h"
#include "mahony.h"
#include "esp_timer.h"
#include <math.h>

static mahony_t s_waist_mahony;
static mahony_t s_wrist_mahony;
static int64_t s_last_waist_time_us = 0;
static int64_t s_last_wrist_time_us = 0;
static bool s_waist_initialized = false;
static bool s_wrist_initialized = false;

static bool imu_sample_is_valid(const imu_packet_t *sample)
{
    if (!sample || !isfinite(sample->ax) || !isfinite(sample->ay) ||
        !isfinite(sample->az) || !isfinite(sample->gx) ||
        !isfinite(sample->gy) || !isfinite(sample->gz)) return false;
    return fabsf(sample->ax) < 16.0f && fabsf(sample->ay) < 16.0f &&
           fabsf(sample->az) < 16.0f && fabsf(sample->gx) < 4000.0f &&
           fabsf(sample->gy) < 4000.0f && fabsf(sample->gz) < 4000.0f;
}

static float elapsed_seconds(int64_t *last_time_us, int64_t now_us)
{
    float dt = (now_us - *last_time_us) / 1000000.0f;
    *last_time_us = now_us;
    if (dt < 0.001f) return 0.001f;
    if (dt > 0.2f) return 0.2f;
    return dt;
}

static void copy_and_get_euler(const imu_packet_t *raw, mahony_t *filter,
                               imu_fused_t *out, int64_t timestamp_us)
{
    out->timestamp_us = timestamp_us;
    out->ax = raw->ax; out->ay = raw->ay; out->az = raw->az;
    out->gx = raw->gx; out->gy = raw->gy; out->gz = raw->gz;
    mahony_get_euler(filter, &out->roll, &out->pitch, &out->yaw);
    mahony_get_gravity(filter, &out->grav_x, &out->grav_y, &out->grav_z);
}

void fusion_init(void)
{
    /* 动态穿戴场景降低加速度校正增益，避免线性加速度被快速拉成假倾角。 */
    mahony_init(&s_waist_mahony, 1.5f, 0.0f);
    mahony_init(&s_wrist_mahony, 2.0f, 0.0f);
    s_last_waist_time_us = esp_timer_get_time();
    s_last_wrist_time_us = s_last_waist_time_us;
    s_waist_initialized = false;
    s_wrist_initialized = false;
}

void fusion_update(const imu_packet_t *waist_raw, bool waist_valid,
                   const imu_packet_t *wrist_raw, bool wrist_new,
                   imu_fused_t *waist_out, imu_fused_t *wrist_out)
{
    int64_t now_us = esp_timer_get_time();
    if (waist_valid && imu_sample_is_valid(waist_raw)) {
        if (!s_waist_initialized) {
            s_waist_initialized = mahony_set_from_accel(
                &s_waist_mahony, waist_raw->ax, waist_raw->ay, waist_raw->az);
            s_last_waist_time_us = now_us;
        } else {
            float dt = elapsed_seconds(&s_last_waist_time_us, now_us);
            mahony_update(&s_waist_mahony, waist_raw->gx, waist_raw->gy, waist_raw->gz,
                          waist_raw->ax, waist_raw->ay, waist_raw->az, dt);
        }
        if (s_waist_initialized) {
            copy_and_get_euler(waist_raw, &s_waist_mahony, waist_out, now_us);
        }
    }
    /* The C3 produces 50 Hz while the main loop is 100 Hz: never integrate
     * the same radio sample twice. */
    if (wrist_new && imu_sample_is_valid(wrist_raw)) {
        if (!s_wrist_initialized) {
            s_wrist_initialized = mahony_set_from_accel(
                &s_wrist_mahony, wrist_raw->ax, wrist_raw->ay, wrist_raw->az);
            s_last_wrist_time_us = now_us;
        } else {
            float dt = elapsed_seconds(&s_last_wrist_time_us, now_us);
            mahony_update(&s_wrist_mahony, wrist_raw->gx, wrist_raw->gy, wrist_raw->gz,
                          wrist_raw->ax, wrist_raw->ay, wrist_raw->az, dt);
        }
        if (s_wrist_initialized) {
            copy_and_get_euler(wrist_raw, &s_wrist_mahony, wrist_out, now_us);
        }
    }
}
