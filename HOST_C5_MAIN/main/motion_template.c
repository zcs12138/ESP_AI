/*
 * Motion Template — 录制标准动作模板，实时比对纠错
 */
#include "motion_template.h"

#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "tmpl";

/* ── NVS 配置 ── */
#define NVS_NAMESPACE   "motion_tmpl"
#define TEMPLATE_VERSION 2

/* ── 模板存储 ── */
static motion_template_t s_templates[MAX_EXERCISES];
static bool              s_has_template[MAX_EXERCISES];

/* ── 校准状态 ── */
#define CALIB_MAX_SAMPLES       1200   /* 最长约 12 秒 */
#define CALIB_MIN_SAMPLES       20     /* 裁剪后至少约 0.2 秒，慢动作主要由活动跨度约束 */
#define CALIB_MIN_ACTIVE        10
#define CALIB_ACTIVITY_TH       1.0f
#define CALIB_CLUSTER_GAP       150    /* 合并最低点不超过 1.5 秒的停顿 */
#define CALIB_EDGE_PADDING      12
#define CALIB_END_BUTTON_GUARD  12     /* 丢弃第二次按键造成的约 0.12 秒震动 */

static calib_progress_t  s_calib;
static float             (*s_calib_buf)[TMPL_FEATURES];
static float             *s_calib_activity;
static float             *s_calib_waist_tilt;
static int               s_calib_sample_cnt;
static int               s_last_phase;
static uint32_t          s_last_rep_event_id;
static int               s_cycle_start;
static int               s_saved_cycle_start;
static int               s_cycle_end;
static int               s_complete_cycles;
static bool              s_calib_overflow;
static int64_t           s_last_wrist_timestamp;
static int               s_wrist_update_count;

/* ── 动作类型名称 ── */
static const char *s_motion_names[] = {
    "未知", "深蹲", "弓步", "仰卧起坐", "跳跃",
    "体侧屈", "二头弯举", "肩推", "手臂前举"
};

static bool is_waist_only_motion(motion_type_t mt)
{
    return mt == MOTION_SQUAT || mt == MOTION_LUNGE ||
           mt == MOTION_SITUP || mt == MOTION_JUMP ||
           mt == MOTION_SIDEBEND;
}

const char *motion_template_name(motion_type_t mt)
{
    if (mt < MOTION_UNKNOWN || mt >= MAX_EXERCISES) return "未知";
    return s_motion_names[mt];
}

/* ── 校验和计算 ── */
static uint32_t calc_checksum(const motion_template_t *t)
{
    uint32_t sum = 0;
    const uint8_t *p = (const uint8_t *)t->data;
    for (size_t i = 0; i < sizeof(t->data); i++) {
        sum = sum * 31 + p[i];
    }
    return sum;
}

/* ── NVS 读写 ── */
static void nvs_key_for(motion_type_t mt, char *key, size_t key_size)
{
    snprintf(key, key_size, "tmpl_%d", (int)mt);
}

static esp_err_t load_template(motion_type_t mt)
{
    nvs_handle_t handle;
    char key[16];
    nvs_key_for(mt, key, sizeof(key));

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) return err;

    motion_template_t tmpl;
    size_t size = sizeof(tmpl);
    err = nvs_get_blob(handle, key, &tmpl, &size);
    nvs_close(handle);

    if (err != ESP_OK) return err;

    /* v1 模板保存的是绝对欧拉角，只适用于当时的平放方向。v2 使用每次
     * 动作起点归零后的相对角度，旧模板保留在 NVS 中但不再加载。 */
    if (tmpl.version != TEMPLATE_VERSION) {
        ESP_LOGW(TAG, "Ignore legacy template v%u for %s; recalibration required",
                 (unsigned)tmpl.version, motion_template_name(mt));
        return ESP_ERR_NOT_SUPPORTED;
    }

    /* 验证校验和 */
    if (tmpl.checksum != calc_checksum(&tmpl)) {
        ESP_LOGW(TAG, "Template checksum mismatch for %s", motion_template_name(mt));
        return ESP_ERR_INVALID_CRC;
    }

    s_templates[mt] = tmpl;
    s_has_template[mt] = true;
    ESP_LOGI(TAG, "Loaded template for %s (%d samples)",
             motion_template_name(mt), tmpl.sample_count);
    return ESP_OK;
}

static esp_err_t save_template(motion_type_t mt, const motion_template_t *tmpl)
{
    nvs_handle_t handle;
    char key[16];
    nvs_key_for(mt, key, sizeof(key));

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    motion_template_t save = *tmpl;
    save.checksum = calc_checksum(&save);

    err = nvs_set_blob(handle, key, &save, sizeof(save));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        s_templates[mt] = save;
        s_has_template[mt] = true;
        ESP_LOGI(TAG, "Saved template for %s", motion_template_name(mt));
    }
    return err;
}

/* ── 初始化 ── */
void motion_template_init(void)
{
    memset(s_templates, 0, sizeof(s_templates));
    memset(s_has_template, 0, sizeof(s_has_template));
    memset(&s_calib, 0, sizeof(s_calib));

    for (int i = MOTION_SQUAT; i < MAX_EXERCISES; i++) {
        load_template((motion_type_t)i);
    }

    ESP_LOGI(TAG, "Template module init done");
}

bool motion_template_has(motion_type_t mt)
{
    if (mt < MOTION_SQUAT || mt >= MAX_EXERCISES) return false;
    return s_has_template[mt];
}

/* ── 校准流程 ── */
static void release_calibration_buffers(void)
{
    if (s_calib_buf) {
        heap_caps_free(s_calib_buf);
        s_calib_buf = NULL;
    }
    if (s_calib_activity) {
        heap_caps_free(s_calib_activity);
        s_calib_activity = NULL;
    }
    if (s_calib_waist_tilt) {
        heap_caps_free(s_calib_waist_tilt);
        s_calib_waist_tilt = NULL;
    }
}

static bool allocate_calibration_buffers(void)
{
    release_calibration_buffers();
    s_calib_buf = (float (*)[TMPL_FEATURES])heap_caps_malloc(
        CALIB_MAX_SAMPLES * TMPL_FEATURES * sizeof(float),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_calib_activity = (float *)heap_caps_malloc(
        CALIB_MAX_SAMPLES * sizeof(float),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_calib_waist_tilt = (float *)heap_caps_malloc(
        CALIB_MAX_SAMPLES * sizeof(float),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_calib_buf || !s_calib_activity || !s_calib_waist_tilt) {
        release_calibration_buffers();
        ESP_LOGE(TAG, "Not enough PSRAM for calibration window");
        return false;
    }
    ESP_LOGI(TAG, "Calibration buffers allocated in PSRAM: %u bytes",
             (unsigned)(CALIB_MAX_SAMPLES *
                        (TMPL_FEATURES + 2) * sizeof(float)));
    return true;
}

bool motion_template_calib_start(motion_type_t mt)
{
    if (mt < MOTION_SQUAT || mt >= MAX_EXERCISES) return false;

    memset(&s_calib, 0, sizeof(s_calib));
    if (!allocate_calibration_buffers()) {
        s_calib.state = CALIB_FAILED;
        s_calib.motion_type = mt;
        s_calib.target_reps = 1;
        s_calib.error = CALIB_ERR_NO_MEMORY;
        return false;
    }
    s_calib.state = CALIB_RECORDING;
    s_calib.motion_type = mt;
    s_calib.target_reps = 1;
    s_calib.current_reps = 0;
    s_calib.error = CALIB_ERR_NONE;
    s_calib_sample_cnt = 0;
    s_last_phase = PHASE_IDLE;
    s_last_rep_event_id = 0;
    s_cycle_start = -1;
    s_saved_cycle_start = -1;
    s_cycle_end = -1;
    s_complete_cycles = 0;
    s_calib_overflow = false;
    s_last_wrist_timestamp = 0;
    s_wrist_update_count = 0;

    ESP_LOGI(TAG, "Manual calibration window started for %s",
             motion_template_name(mt));
    return true;
}

/* ── 将原始采样序列重采样为固定 TMPL_POINTS 个点 ── */
static void resample(const float src[][TMPL_FEATURES], int src_len,
                     float dst[][TMPL_FEATURES])
{
    if (src_len <= 0) return;

    for (int i = 0; i < TMPL_POINTS; i++) {
        float idx = (float)i / (TMPL_POINTS - 1) * (src_len - 1);
        int lo = (int)idx;
        int hi = lo + 1 < src_len ? lo + 1 : lo;
        float frac = idx - lo;

        for (int j = 0; j < TMPL_FEATURES; j++) {
            dst[i][j] = src[lo][j] * (1.0f - frac) + src[hi][j] * frac;
        }
    }
}

/* ── 从 imu_fused_t 提取5维特征 ── */
static void extract_features(const imu_fused_t *waist, const imu_fused_t *wrist,
                             float out[TMPL_FEATURES])
{
    out[0] = waist->pitch;
    out[1] = waist->roll;
    out[2] = sqrtf(waist->ax * waist->ax + waist->ay * waist->ay + waist->az * waist->az);
    out[3] = wrist->pitch;
    out[4] = sqrtf(wrist->ax * wrist->ax + wrist->ay * wrist->ay + wrist->az * wrist->az);
}

static float angle_delta(float angle, float reference)
{
    float delta = angle - reference;
    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;
    return delta;
}

/* 消除板子平放/竖放以及每次佩戴松紧造成的静态角度偏移。 */
static void make_sequence_relative(float seq[][TMPL_FEATURES], int count)
{
    if (count <= 0) return;
    const float waist_pitch_0 = seq[0][0];
    const float waist_roll_0 = seq[0][1];
    const float wrist_pitch_0 = seq[0][3];
    for (int i = 0; i < count; ++i) {
        seq[i][0] = angle_delta(seq[i][0], waist_pitch_0);
        seq[i][1] = angle_delta(seq[i][1], waist_roll_0);
        seq[i][3] = angle_delta(seq[i][3], wrist_pitch_0);
    }
}

void motion_template_calib_feed(const imu_fused_t *waist,
                                const imu_fused_t *wrist,
                                const motion_state_t *st)
{
    if (s_calib.state != CALIB_RECORDING) return;
    if (!s_calib_buf || !s_calib_activity || !s_calib_waist_tilt) return;

    /* 等待状态机完成竖戴姿态校零，避免把第一次按键和滤波器收敛录进去。 */
    if (!st->baseline_ready) {
        s_last_phase = st->phase;
        return;
    }

    if (s_calib_sample_cnt >= CALIB_MAX_SAMPLES) {
        s_calib_overflow = true;
        return;
    }

    int index = s_calib_sample_cnt;
    extract_features(waist, wrist, s_calib_buf[index]);
    s_calib_waist_tilt[index] = st->waist_tilt;

    if (wrist->timestamp_us > 0 && wrist->timestamp_us != s_last_wrist_timestamp) {
        s_last_wrist_timestamp = wrist->timestamp_us;
        s_wrist_update_count++;
    }

    float waist_gx = waist->gx - st->gyro_bias_x;
    float waist_gy = waist->gy - st->gyro_bias_y;
    float waist_gz = waist->gz - st->gyro_bias_z;
    float waist_gyro = sqrtf(waist_gx * waist_gx + waist_gy * waist_gy +
                             waist_gz * waist_gz);
    float wrist_gyro = sqrtf(wrist->gx * wrist->gx + wrist->gy * wrist->gy +
                             wrist->gz * wrist->gz);
    float waist_acc = s_calib_buf[index][2];
    float activity;
    if (is_waist_only_motion(s_calib.motion_type)) {
        /* 深蹲允许躯干近似竖直且动作很慢：小角度、低角速度和轻微
         * 加减速三者任一持续出现即可构成主要动作。 */
        activity = waist_gyro / 2.5f;
        float acc_baseline = st->acc_norm_baseline > 0.5f
                           ? st->acc_norm_baseline : 1.0f;
        float dynamic_activity = fabsf(waist_acc - acc_baseline) / 0.012f;
        float tilt_activity = st->waist_tilt / 0.6f;
        if (dynamic_activity > activity) activity = dynamic_activity;
        if (tilt_activity > activity) activity = tilt_activity;
    } else {
        activity = wrist_gyro / 4.0f;
        if (index > 0) {
            float wrist_angle = fabsf(angle_delta(s_calib_buf[index][3],
                                                  s_calib_buf[0][3])) / 2.0f;
            if (wrist_angle > activity) activity = wrist_angle;
        }
    }
    s_calib_activity[index] = activity;
    s_calib_sample_cnt++;

    /* 状态机边界是最可靠的自动裁剪依据；活动聚类作为低幅度动作的后备。 */
    if (s_last_phase == PHASE_IDLE && st->phase == PHASE_DOWN) {
        s_cycle_start = index;
    }
    /* Only a real counter event completes a calibration cycle.  A phase
     * timeout also returns to IDLE, so UP->IDLE alone is not sufficient. */
    if (st->rep_event_id != s_last_rep_event_id && s_cycle_start >= 0) {
        s_complete_cycles++;
        if (s_complete_cycles == 1) {
            s_saved_cycle_start = s_cycle_start;
            s_cycle_end = index;
        }
        s_calib.current_reps = s_complete_cycles;
        ESP_LOGI(TAG, "Complete motion cycle detected in calibration window: %d",
                 s_complete_cycles);
        s_cycle_start = -1;
    }
    s_last_rep_event_id = st->rep_event_id;
    s_last_phase = st->phase;
}

typedef struct {
    int start;
    int end;
    int active_count;
    float score;
} activity_segment_t;

static bool find_activity_segment(activity_segment_t *out, bool *multiple)
{
    activity_segment_t best = {0};
    float second_score = 0.0f;
    int i = 0;

    while (i < s_calib_sample_cnt) {
        while (i < s_calib_sample_cnt &&
               s_calib_activity[i] < CALIB_ACTIVITY_TH) i++;
        if (i >= s_calib_sample_cnt) break;

        int start = i;
        int last_active = i;
        int active_count = 0;
        int quiet_count = 0;
        for (; i < s_calib_sample_cnt; ++i) {
            if (s_calib_activity[i] >= CALIB_ACTIVITY_TH) {
                last_active = i;
                active_count++;
                quiet_count = 0;
            } else if (++quiet_count > CALIB_CLUSTER_GAP) {
                i++;
                break;
            }
        }

        if (active_count < CALIB_MIN_ACTIVE) continue;
        float score = active_count * 2.0f + (last_active - start) * 0.10f;
        if (score > best.score) {
            second_score = best.score;
            best.start = start;
            best.end = last_active;
            best.active_count = active_count;
            best.score = score;
        } else if (score > second_score) {
            second_score = score;
        }
    }

    if (best.score <= 0.0f) return false;
    *multiple = second_score > best.score * 0.55f;
    best.start -= CALIB_EDGE_PADDING;
    best.end += CALIB_EDGE_PADDING;
    if (best.start < 0) best.start = 0;
    if (best.end >= s_calib_sample_cnt) best.end = s_calib_sample_cnt - 1;
    *out = best;
    return true;
}

static bool segment_has_enough_motion(motion_type_t mt, int start, int end)
{
    int active_count = 0;
    float peak_activity = 0.0f;
    float waist_excursion = 0.0f;
    float wrist_excursion = 0.0f;
    for (int i = start; i <= end; ++i) {
        if (s_calib_activity[i] >= CALIB_ACTIVITY_TH) active_count++;
        if (s_calib_activity[i] > peak_activity) peak_activity = s_calib_activity[i];
        float waist_pitch = fabsf(angle_delta(s_calib_buf[i][0], s_calib_buf[start][0]));
        float waist_roll = fabsf(angle_delta(s_calib_buf[i][1], s_calib_buf[start][1]));
        float wrist_pitch = fabsf(angle_delta(s_calib_buf[i][3], s_calib_buf[start][3]));
        if (waist_pitch > waist_excursion) waist_excursion = waist_pitch;
        if (waist_roll > waist_excursion) waist_excursion = waist_roll;
        if (wrist_pitch > wrist_excursion) wrist_excursion = wrist_pitch;
    }
    if (active_count < CALIB_MIN_ACTIVE) return false;
    if (is_waist_only_motion(mt)) {
        return waist_excursion >= 0.6f || peak_activity >= 1.3f;
    }
    return wrist_excursion >= 3.0f || peak_activity >= 1.5f;
}

static bool segment_returns_to_start(motion_type_t mt, int start, int end)
{
    int edge = 5;
    if (end - start + 1 < edge * 2) return false;
    float waist_pitch_delta = 0.0f;
    float waist_roll_delta = 0.0f;
    float wrist_pitch_delta = 0.0f;
    float start_acc = 0.0f;
    float end_acc = 0.0f;
    float start_tilt = 0.0f;
    float end_tilt = 0.0f;
    for (int i = 0; i < edge; ++i) {
        int first = start + i;
        int last = end - edge + 1 + i;
        waist_pitch_delta += angle_delta(s_calib_buf[last][0], s_calib_buf[first][0]);
        waist_roll_delta += angle_delta(s_calib_buf[last][1], s_calib_buf[first][1]);
        wrist_pitch_delta += angle_delta(s_calib_buf[last][3], s_calib_buf[first][3]);
        start_acc += s_calib_buf[first][2];
        end_acc += s_calib_buf[last][2];
        start_tilt += s_calib_waist_tilt[first];
        end_tilt += s_calib_waist_tilt[last];
    }
    waist_pitch_delta = fabsf(waist_pitch_delta / edge);
    waist_roll_delta = fabsf(waist_roll_delta / edge);
    wrist_pitch_delta = fabsf(wrist_pitch_delta / edge);
    start_acc /= edge;
    end_acc /= edge;
    start_tilt /= edge;
    end_tilt /= edge;

    /* 腰部板竖戴时欧拉角接近奇异点，不能用 roll/pitch 判断回正。
     * 相对重力倾角在任意安装方向下都连续稳定。 */
    if (is_waist_only_motion(mt)) {
        float allowed_tilt = start_tilt + 4.0f;
        if (allowed_tilt < 5.0f) allowed_tilt = 5.0f;
        return end_tilt <= allowed_tilt && fabsf(end_acc - start_acc) <= 0.30f;
    }

    bool waist_returned = waist_pitch_delta <= 12.0f &&
                          waist_roll_delta <= 12.0f &&
                          fabsf(end_acc - start_acc) <= 0.30f;
    return waist_returned && wrist_pitch_delta <= 18.0f;
}

static bool calibration_fail(calib_error_t error, const char *reason)
{
    s_calib.state = CALIB_FAILED;
    s_calib.error = error;
    ESP_LOGW(TAG, "Calibration rejected: %s", reason);
    release_calibration_buffers();
    return false;
}

bool motion_template_calib_finish(void)
{
    if (s_calib.state != CALIB_RECORDING) return false;
    if (s_calib_overflow) {
        return calibration_fail(CALIB_ERR_BUFFER_FULL, "recording window too long");
    }
    if (s_calib_sample_cnt > CALIB_MIN_SAMPLES + CALIB_END_BUTTON_GUARD) {
        s_calib_sample_cnt -= CALIB_END_BUTTON_GUARD;
    }
    if (s_calib_sample_cnt < CALIB_MIN_SAMPLES) {
        return calibration_fail(CALIB_ERR_TOO_SHORT, "recording window too short");
    }
    if (!is_waist_only_motion(s_calib.motion_type) && s_wrist_update_count < 5) {
        return calibration_fail(CALIB_ERR_WRIST_MISSING,
                                "wrist node is required for this motion");
    }
    if (s_complete_cycles > 1) {
        return calibration_fail(CALIB_ERR_MULTIPLE_MOTIONS, "more than one motion cycle");
    }

    int start = -1;
    int end = -1;
    bool state_confirmed_cycle = s_complete_cycles == 1 &&
                                 s_saved_cycle_start >= 0 && s_cycle_end >= 0;
    if (state_confirmed_cycle) {
        start = s_saved_cycle_start - CALIB_EDGE_PADDING;
        end = s_cycle_end + CALIB_EDGE_PADDING;
        if (start < 0) start = 0;
        if (end >= s_calib_sample_cnt) end = s_calib_sample_cnt - 1;
    } else {
        activity_segment_t segment;
        bool multiple = false;
        if (!find_activity_segment(&segment, &multiple)) {
            return calibration_fail(CALIB_ERR_NO_MOTION, "no main motion found");
        }
        if (multiple) {
            return calibration_fail(CALIB_ERR_MULTIPLE_MOTIONS,
                                    "multiple main motion clusters found");
        }
        start = segment.start;
        end = segment.end;
    }

    if (start < 0 || end <= start || end - start + 1 < CALIB_MIN_SAMPLES) {
        return calibration_fail(CALIB_ERR_TOO_SHORT, "trimmed motion is too short");
    }
    if (!segment_has_enough_motion(s_calib.motion_type, start, end)) {
        return calibration_fail(CALIB_ERR_NO_MOTION, "motion amplitude is too small");
    }
    if (!state_confirmed_cycle &&
        !segment_returns_to_start(s_calib.motion_type, start, end)) {
        return calibration_fail(CALIB_ERR_NOT_RETURNED,
                                "motion did not return to its start pose");
    }

    static motion_template_t tmpl;
    memset(&tmpl, 0, sizeof(tmpl));
    int count = end - start + 1;
    make_sequence_relative(&s_calib_buf[start], count);
    resample((const float(*)[TMPL_FEATURES])&s_calib_buf[start], count, tmpl.data);
    tmpl.sample_count = 1;
    tmpl.version = TEMPLATE_VERSION;

    esp_err_t err = save_template(s_calib.motion_type, &tmpl);
    if (err != ESP_OK) {
        return calibration_fail(CALIB_ERR_SAVE_FAILED, esp_err_to_name(err));
    }

    s_calib.current_reps = 1;
    s_calib.error = CALIB_ERR_NONE;
    s_calib.state = CALIB_DONE;
    ESP_LOGI(TAG, "Manual calibration complete for %s: samples %d..%d (%d total)",
             motion_template_name(s_calib.motion_type), start, end, count);
    release_calibration_buffers();
    return true;
}

calib_progress_t motion_template_calib_get_progress(void)
{
    return s_calib;
}

void motion_template_calib_cancel(void)
{
    s_calib.state = CALIB_IDLE;
    s_calib_sample_cnt = 0;
    release_calibration_buffers();
    ESP_LOGI(TAG, "Calibration cancelled");
}

/* ── 比对算法 ── */
bool motion_template_compare(motion_type_t mt,
                             const imu_fused_t *waist_samples,
                             const imu_fused_t *wrist_samples,
                             int count,
                             float *out_mse)
{
    if (mt < MOTION_SQUAT || mt >= MAX_EXERCISES || !s_has_template[mt]) {
        *out_mse = -1;
        return true; /* 无模板，视为标准 */
    }

    if (count < 10) {
        *out_mse = -1;
        return true;
    }

    /* 提取特征并重采样 */
    float raw[300][TMPL_FEATURES];
    int n = count < 300 ? count : 300;
    for (int i = 0; i < n; i++) {
        extract_features(&waist_samples[i], &wrist_samples[i], raw[i]);
    }
    make_sequence_relative(raw, n);

    float resampled[TMPL_POINTS][TMPL_FEATURES];
    resample((const float(*)[TMPL_FEATURES])raw, n, resampled);

    /* 归一化特征：除以各维度的典型范围，使 MSE 有意义 */
    static const float feat_scale[TMPL_FEATURES] = {
        45.0f,  /* waist_pitch: ±45度 */
        30.0f,  /* waist_roll: ±30度 */
        1.0f,   /* waist_acc_mag: ±1G */
        45.0f,  /* wrist_pitch: ±45度 */
        1.0f,   /* wrist_acc_mag: ±1G */
    };

    /* 计算归一化 MSE */
    float mse = 0;
    int mse_terms = 0;
    bool waist_only = is_waist_only_motion(mt);
    const motion_template_t *tmpl = &s_templates[mt];
    for (int i = 0; i < TMPL_POINTS; i++) {
        for (int j = 0; j < TMPL_FEATURES; j++) {
            /* 深蹲等腰部动作不依赖 C3；校准和训练时都完全忽略手腕维度。 */
            if (waist_only && j >= 3) continue;
            float diff = (resampled[i][j] - tmpl->data[i][j]) / feat_scale[j];
            mse += diff * diff;
            mse_terms++;
        }
    }
    mse /= mse_terms;

    *out_mse = mse;

    /* 阈值: MSE < 3.0 为标准 */
    return mse < 3.0f;
}

void motion_template_delete(motion_type_t mt)
{
    if (mt < MOTION_SQUAT || mt >= MAX_EXERCISES) return;

    nvs_handle_t handle;
    char key[16];
    nvs_key_for(mt, key, sizeof(key));

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_erase_key(handle, key);
        nvs_commit(handle);
        nvs_close(handle);
    }

    s_has_template[mt] = false;
    memset(&s_templates[mt], 0, sizeof(motion_template_t));
    ESP_LOGI(TAG, "Deleted template for %s", motion_template_name(mt));
}
