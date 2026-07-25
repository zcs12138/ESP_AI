#include "scoring.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static const char *TAG = "score";
#define MAX_REP_HISTORY 20
#define MSE_ANOMALY     3.0f
#define JERK_POOR       12.0f

static float s_mse_history[MAX_REP_HISTORY];
static float s_alignment_history[MAX_REP_HISTORY];
static float s_jerk_history[MAX_REP_HISTORY];
static int s_history_count;
static int s_history_index;

static float clamp_score(float value)
{
    if (value < 0.0f) return 0.0f;
    if (value > 100.0f) return 100.0f;
    return value;
}

static float acceleration_magnitude(const imu_fused_t *sample)
{
    return sqrtf(sample->ax * sample->ax + sample->ay * sample->ay +
                 sample->az * sample->az);
}

static float clamp_unit(float value)
{
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

static bool normalized_gravity(const imu_fused_t *sample, float out[3])
{
    float norm = sqrtf(sample->grav_x * sample->grav_x +
                       sample->grav_y * sample->grav_y +
                       sample->grav_z * sample->grav_z);
    if (norm < 0.5f) return false;
    out[0] = sample->grav_x / norm;
    out[1] = sample->grav_y / norm;
    out[2] = sample->grav_z / norm;
    return true;
}

/* Measure out-of-plane waist wobble using gravity vectors.  Roll is
 * undefined when a vertically mounted board is close to pitch=+/-90 deg and
 * was producing fake 100-180 degree alignment errors. */
static float gravity_plane_alignment(const imu_fused_t *samples, int count)
{
    float g0[3];
    if (!normalized_gravity(&samples[0], g0)) return 0.0f;

    float main_dir[3] = {0};
    float max_tangent_sq = 0.0f;
    for (int i = 1; i < count; ++i) {
        float g[3];
        if (!normalized_gravity(&samples[i], g)) continue;
        float along = g[0] * g0[0] + g[1] * g0[1] + g[2] * g0[2];
        float tangent[3] = {
            g[0] - along * g0[0],
            g[1] - along * g0[1],
            g[2] - along * g0[2],
        };
        float tangent_sq = tangent[0] * tangent[0] +
                           tangent[1] * tangent[1] +
                           tangent[2] * tangent[2];
        if (tangent_sq > max_tangent_sq) {
            max_tangent_sq = tangent_sq;
            memcpy(main_dir, tangent, sizeof(main_dir));
        }
    }
    if (max_tangent_sq < 0.0025f) return 0.0f;

    float inv_dir = 1.0f / sqrtf(max_tangent_sq);
    main_dir[0] *= inv_dir;
    main_dir[1] *= inv_dir;
    main_dir[2] *= inv_dir;
    float lateral[3] = {
        g0[1] * main_dir[2] - g0[2] * main_dir[1],
        g0[2] * main_dir[0] - g0[0] * main_dir[2],
        g0[0] * main_dir[1] - g0[1] * main_dir[0],
    };

    float alignment_sum = 0.0f;
    int valid = 0;
    for (int i = 0; i < count; ++i) {
        float g[3];
        if (!normalized_gravity(&samples[i], g)) continue;
        float out_of_plane = fabsf(g[0] * lateral[0] +
                                   g[1] * lateral[1] +
                                   g[2] * lateral[2]);
        alignment_sum += asinf(clamp_unit(out_of_plane)) *
                         (180.0f / (float)M_PI);
        valid++;
    }
    return valid > 0 ? alignment_sum / valid : 0.0f;
}

void scoring_init(void) { scoring_reset(); ESP_LOGI(TAG, "Scoring engine init"); }

void scoring_reset(void)
{
    memset(s_mse_history, 0, sizeof(s_mse_history));
    memset(s_alignment_history, 0, sizeof(s_alignment_history));
    memset(s_jerk_history, 0, sizeof(s_jerk_history));
    s_history_count = 0; s_history_index = 0;
}

void scoring_submit_rep(float mse, const imu_fused_t *waist_samples,
                        const imu_fused_t *wrist_samples, int count)
{
    if (mse < 0.0f || !waist_samples || !wrist_samples || count < 2) return;
    float alignment_mean = gravity_plane_alignment(waist_samples, count);
    float jerk_sum = 0.0f;
    bool wrist_streaming = false;
    for (int i = 1; i < count; ++i) {
        if (wrist_samples[i].timestamp_us > 0 &&
            wrist_samples[i].timestamp_us != wrist_samples[i - 1].timestamp_us) {
            wrist_streaming = true;
            break;
        }
    }
    for (int i = 0; i < count; ++i) {
        if (i > 0) {
            float waist_delta = fabsf(acceleration_magnitude(&waist_samples[i]) -
                                      acceleration_magnitude(&waist_samples[i - 1]));
            float dt = (waist_samples[i].timestamp_us -
                         waist_samples[i - 1].timestamp_us) / 1000000.0f;
            if (dt < 0.001f || dt > 0.2f) dt = 0.01f;
            float sample_jerk = waist_delta;
            if (wrist_streaming) {
                float wrist_delta = fabsf(acceleration_magnitude(&wrist_samples[i]) -
                                          acceleration_magnitude(&wrist_samples[i - 1]));
                sample_jerk = 0.5f * (waist_delta + wrist_delta);
            }
            jerk_sum += sample_jerk / dt;
        }
    }
    s_mse_history[s_history_index] = mse;
    s_alignment_history[s_history_index] = alignment_mean;
    s_jerk_history[s_history_index] = jerk_sum / (count - 1);
    s_history_index = (s_history_index + 1) % MAX_REP_HISTORY;
    if (s_history_count < MAX_REP_HISTORY) s_history_count++;
    ESP_LOGI(TAG, "Rep %d: mse=%.3f alignment=%.2f deg jerk=%.2f g/s",
             s_history_count, mse, alignment_mean, jerk_sum / (count - 1));
}

score_t scoring_get(void)
{
    score_t sc = {0};
    if (s_history_count == 0) return sc;
    float mse_mean = 0, alignment_mean = 0, jerk_mean = 0;
    for (int i = 0; i < s_history_count; ++i) {
        mse_mean += s_mse_history[i]; alignment_mean += s_alignment_history[i];
        jerk_mean += s_jerk_history[i];
    }
    mse_mean /= s_history_count; alignment_mean /= s_history_count; jerk_mean /= s_history_count;
    float mse_variance = 0;
    for (int i = 0; i < s_history_count; ++i) {
        float delta = s_mse_history[i] - mse_mean; mse_variance += delta * delta;
    }
    mse_variance /= s_history_count;
    float technique = 100.0f * expf(-0.5f * mse_mean);
    float repeatability = 100.0f * expf(-sqrtf(mse_variance));
    sc.stability = clamp_score(0.60f * technique + 0.40f * repeatability);
    sc.symmetry = clamp_score(100.0f * (1.0f - alignment_mean / 20.0f));
    sc.coherence = clamp_score(100.0f * (1.0f - jerk_mean / JERK_POOR));
    sc.overall = clamp_score(0.55f * technique + 0.25f * sc.stability +
                             0.10f * sc.symmetry + 0.10f * sc.coherence);
    sc.has_anomaly = mse_mean > MSE_ANOMALY || sc.symmetry < 60.0f || sc.coherence < 60.0f;
    return sc;
}

const char *scoring_get_grade(float overall)
{
    if (overall >= 90) return "优秀";
    if (overall >= 75) return "良好";
    if (overall >= 60) return "及格";
    return "需改进";
}
