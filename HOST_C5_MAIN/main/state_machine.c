#include <string.h>
#include <math.h>
#include "esp_rom_sys.h"
#include "state_machine.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ── Wear-position calibration and common thresholds ── */
#define BASELINE_SAMPLE_COUNT  30      /* 100 Hz 下约 0.3 秒 */
#define START_DYNAMIC_G        0.015f
#define MOTION_GYRO_SCALE      6.0f
#define MOTION_ACC_SCALE       0.030f
#define MOTION_START_ENERGY    0.55f
#define MOTION_QUIET_ENERGY    0.40f
#define VERTICAL_START_G       0.018f
#define VERTICAL_REVERSE_G     0.012f
#define REARM_STABLE_SAMPLES   20
#define MIN_WAIST_CYCLE_SAMPLES 40

/* ── Motion detection window (250ms at 100Hz) ── */
#define DETECT_WINDOW_SIZE     25

/* 腰部动作使用“相对开始姿态的倾角 + 运动强度”，不再使用绝对 pitch。
 * 深蹲/弓步即使躯干只有很小倾斜，也可由陀螺仪和动态加速度补充触发。 */

/* ── Bicep curl thresholds (wrist gy periodic) ── */
#define CURL_GY_THRESHOLD      80.0f
#define CURL_PITCH_UP          30.0f
#define CURL_PITCH_DOWN        10.0f

/* ── Overhead press thresholds (wrist ay) ── */
#define PRESS_AY_SPIKE         1.6f
#define PRESS_AY_RETURN        1.1f

/* ── Arm raise thresholds (wrist pitch sustained) ── */
#define RAISE_PITCH_THRESHOLD  25.0f
#define RAISE_PITCH_RETURN     10.0f

/* ── Detection feature thresholds ── */
#define DETECT_PITCH_DEEP      15.0f
#define DETECT_PITCH_SHALLOW   8.0f
#define DETECT_ROLL_SIGNIFICANT 12.0f
#define DETECT_AZ_VAR_HIGH     0.8f
#define DETECT_WRIST_GY_VAR    500.0f
#define DETECT_WRIST_AY_SPIKE  1.4f
#define DETECT_WRIST_PITCH_RANGE 20.0f

void motion_state_init(motion_state_t *st)
{
    memset(st, 0, sizeof(motion_state_t));
    st->phase = PHASE_IDLE;
    st->motion_type = MOTION_UNKNOWN;
}

void motion_state_start(motion_state_t *st, motion_type_t motion_type)
{
    motion_state_init(st);
    st->motion_type = motion_type;
    st->is_training = true;
}

void motion_state_stop(motion_state_t *st)
{
    st->is_training = false;
    st->phase = PHASE_IDLE;
    st->motion_type = MOTION_UNKNOWN;
    st->baseline_ready = false;
    st->baseline_samples = 0;
}

static float vector_norm(float x, float y, float z)
{
    return sqrtf(x * x + y * y + z * z);
}

static float clamp_unit(float value)
{
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

static float angle_delta(float angle, float reference)
{
    float delta = angle - reference;
    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;
    return delta;
}

/* 记录“用户实际佩戴后的站立姿态”。使用重力向量而非欧拉角，避开板子
 * 竖直时 pitch 接近 ±90° 的万向节奇异点。 */
static bool update_wear_baseline(motion_state_t *st, const imu_fused_t *waist)
{
    float acc_norm = vector_norm(waist->ax, waist->ay, waist->az);
    float gyro_norm = vector_norm(waist->gx, waist->gy, waist->gz);
    if (acc_norm < 0.80f || acc_norm > 1.20f || gyro_norm > 12.0f) {
        return false;
    }

    float pose_norm = vector_norm(waist->grav_x, waist->grav_y, waist->grav_z);
    if (pose_norm < 0.5f) return false;
    st->gravity_x += waist->grav_x / pose_norm;
    st->gravity_y += waist->grav_y / pose_norm;
    st->gravity_z += waist->grav_z / pose_norm;
    st->acc_norm_baseline += acc_norm;
    st->gyro_bias_x += waist->gx;
    st->gyro_bias_y += waist->gy;
    st->gyro_bias_z += waist->gz;
    st->pitch_baseline += waist->pitch;
    st->roll_baseline += waist->roll;
    st->baseline_samples++;

    if (st->baseline_samples < BASELINE_SAMPLE_COUNT) return false;

    float gravity_norm = vector_norm(st->gravity_x, st->gravity_y, st->gravity_z);
    if (gravity_norm < 0.5f) {
        st->baseline_samples = 0;
        st->gravity_x = st->gravity_y = st->gravity_z = 0.0f;
        st->acc_norm_baseline = 0.0f;
        st->gyro_bias_x = st->gyro_bias_y = st->gyro_bias_z = 0.0f;
        st->pitch_baseline = st->roll_baseline = 0.0f;
        return false;
    }

    st->gravity_x /= gravity_norm;
    st->gravity_y /= gravity_norm;
    st->gravity_z /= gravity_norm;
    st->acc_norm_baseline /= st->baseline_samples;
    st->gyro_bias_x /= st->baseline_samples;
    st->gyro_bias_y /= st->baseline_samples;
    st->gyro_bias_z /= st->baseline_samples;
    st->pitch_baseline /= st->baseline_samples;
    st->roll_baseline /= st->baseline_samples;
    st->baseline_ready = true;
    st->rest_energy = 0.08f;
    st->cycle_armed = false;
    st->phase_samples = 0;
    st->cycle_samples = 0;
    st->quiet_samples = 0;
    esp_rom_printf(">>> WEAR ZERO READY: pitch=%.1f roll=%.1f acc=%.4f gyro_bias=(%.2f,%.2f,%.2f) g=(%.2f,%.2f,%.2f) <<<\n",
                   st->pitch_baseline, st->roll_baseline,
                   st->acc_norm_baseline,
                   st->gyro_bias_x, st->gyro_bias_y, st->gyro_bias_z,
                   st->gravity_x, st->gravity_y, st->gravity_z);
    return true;
}

static void update_relative_tilt(motion_state_t *st, const imu_fused_t *waist)
{
    float pose_norm = vector_norm(waist->grav_x, waist->grav_y, waist->grav_z);
    if (pose_norm < 0.5f) return;
    float dot = (waist->grav_x * st->gravity_x +
                 waist->grav_y * st->gravity_y +
                 waist->grav_z * st->gravity_z) / pose_norm;
    st->waist_tilt = acosf(clamp_unit(dot)) * (180.0f / (float)M_PI);
}

static void reset_cycle(motion_state_t *st)
{
    st->phase = PHASE_IDLE;
    st->phase_samples = 0;
    st->cycle_samples = 0;
    st->quiet_samples = 0;
    st->motion_peak = 0.0f;
    st->dynamic_acc_peak = 0.0f;
    st->active_samples = 0;
    st->reverse_samples = 0;
    st->down_direction = 0;
    st->vertical_velocity = 0.0f;
    st->cycle_armed = false;
}

static void finish_rep(motion_state_t *st, const char *name)
{
    st->rep_count++;
    st->rep_event_id++;
    esp_rom_printf(">>> %s +1 : %u (tilt_peak=%.1f) <<<\n",
                   name, (unsigned)st->rep_count, st->motion_peak);
    reset_cycle(st);
}

/* ════════════════════════════════════════════════════════════════
 * Motion type auto-detection using waist + wrist features
 * ════════════════════════════════════════════════════════════════ */
static struct {
    float pitch_min, pitch_max;
    float roll_min, roll_max;
    float az_sum, az_sq_sum;
    float wrist_gy_sq_sum;
    float wrist_ay_max;
    float wrist_pitch_min, wrist_pitch_max;
    int   count;
    bool  wrist_active;
} s_detect;

static void detect_reset(void)
{
    memset(&s_detect, 0, sizeof(s_detect));
}

static motion_type_t detect_classify(void)
{
    int n = s_detect.count;
    if (n == 0) return MOTION_UNKNOWN;

    float pitch_range = s_detect.pitch_max - s_detect.pitch_min;
    float roll_range  = s_detect.roll_max - s_detect.roll_min;
    float az_mean = s_detect.az_sum / n;
    float az_var  = (s_detect.az_sq_sum / n) - (az_mean * az_mean);
    if (az_var < 0) az_var = 0;
    float wrist_gy_var = s_detect.wrist_gy_sq_sum / n;
    float wrist_pitch_range = s_detect.wrist_pitch_max - s_detect.wrist_pitch_min;

    /* 1. Large waist pitch change → squat or situp */
    if (pitch_range > DETECT_PITCH_DEEP) {
        return s_detect.wrist_active ? MOTION_SQUAT : MOTION_SITUP;
    }

    /* 2. Large waist roll change → side bend */
    if (roll_range > DETECT_ROLL_SIGNIFICANT) {
        return MOTION_SIDEBEND;
    }

    /* 3. Moderate waist pitch → lunge or jump */
    if (pitch_range > DETECT_PITCH_SHALLOW) {
        if (az_var > DETECT_AZ_VAR_HIGH)
            return MOTION_JUMP;
        return MOTION_LUNGE;
    }

    /* 4-6. Small waist movement → wrist-dominant exercises */
    if (wrist_gy_var > DETECT_WRIST_GY_VAR)
        return MOTION_BICEP_CURL;

    if (s_detect.wrist_ay_max > DETECT_WRIST_AY_SPIKE)
        return MOTION_OVERHEAD_PRESS;

    if (wrist_pitch_range > DETECT_WRIST_PITCH_RANGE)
        return MOTION_ARM_RAISE;

    return MOTION_UNKNOWN;
}

/* ════════════════════════════════════════════════════════════════
 * Exercise-specific state machines
 * ════════════════════════════════════════════════════════════════ */

static void update_waist_cycle(motion_state_t *st, const imu_fused_t *waist,
                               float start_tilt, float bottom_tilt,
                               float return_tilt, const char *name)
{
    float acc_norm = vector_norm(waist->ax, waist->ay, waist->az);
    float gyro_norm = vector_norm(waist->gx - st->gyro_bias_x,
                                  waist->gy - st->gyro_bias_y,
                                  waist->gz - st->gyro_bias_z);
    float acc_baseline = st->acc_norm_baseline > 0.5f
                       ? st->acc_norm_baseline : 1.0f;
    float dynamic_acc = fabsf(acc_norm - acc_baseline);
    float tilt = st->waist_tilt;
    float raw_energy = gyro_norm / MOTION_GYRO_SCALE;
    float acc_energy = dynamic_acc / MOTION_ACC_SCALE;
    if (acc_energy > raw_energy) raw_energy = acc_energy;
    st->motion_energy = 0.75f * st->motion_energy + 0.25f * raw_energy;

    /* Project acceleration onto the current gravity direction.  This remains
     * valid whether the board is mounted flat or vertically and supplies the
     * direction cue that acceleration magnitude alone cannot provide. */
    float pose_norm = vector_norm(waist->grav_x, waist->grav_y, waist->grav_z);
    float gravity_axis_acc = acc_norm;
    if (pose_norm > 0.5f) {
        gravity_axis_acc = (waist->ax * waist->grav_x +
                            waist->ay * waist->grav_y +
                            waist->az * waist->grav_z) / pose_norm;
    }
    float vertical_raw = gravity_axis_acc - acc_baseline;
    st->vertical_accel = 0.80f * st->vertical_accel + 0.20f * vertical_raw;
    st->vertical_velocity = 0.985f * st->vertical_velocity +
                            st->vertical_accel * 0.0980665f;

    /* Learn the actual idle noise instead of assuming every BMI270 has the
     * same zero level.  The fixed values remain lower bounds. */
    float noise_floor = st->rest_energy > 0.02f ? st->rest_energy : 0.08f;
    float start_energy = noise_floor * 2.5f + 0.15f;
    float quiet_energy = noise_floor * 1.6f + 0.10f;
    if (start_energy < MOTION_START_ENERGY) start_energy = MOTION_START_ENERGY;
    if (start_energy > 1.50f) start_energy = 1.50f;
    if (quiet_energy < MOTION_QUIET_ENERGY) quiet_energy = MOTION_QUIET_ENERGY;
    if (quiet_energy > 0.85f * start_energy) quiet_energy = 0.85f * start_energy;

    /* vertical_accel is useful for the reversal sign, but Mahony orientation
     * lag can leave a small DC offset after the body stops.  Do not let that
     * offset keep the state machine permanently "moving". */
    bool moving = st->motion_energy > start_energy;
    bool raw_still = gyro_norm < 3.0f && dynamic_acc < 0.020f;
    bool quiet = st->motion_energy < quiet_energy || raw_still;
    bool start_signal = tilt > start_tilt || moving;

    if (tilt > st->motion_peak) st->motion_peak = tilt;
    if (dynamic_acc > st->dynamic_acc_peak) st->dynamic_acc_peak = dynamic_acc;
    if (st->phase != PHASE_IDLE && st->cycle_samples < UINT16_MAX) {
        st->cycle_samples++;
    }

    switch (st->phase) {
        case PHASE_IDLE: {
            /* After start, completion, or timeout, wait briefly for a stable
             * pose before allowing the next cycle. */
            if (!st->cycle_armed) {
                /* A fixed angle-to-old-baseline gate deadlocks after AHRS
                 * drift.  Detect a physically stable pose, then make that
                 * pose the new standing zero before arming the next cycle. */
                bool rearm_still = gyro_norm < 12.0f && dynamic_acc < 0.080f;
                if (rearm_still) {
                    st->rest_energy = 0.98f * st->rest_energy +
                                      0.02f * raw_energy;
                }
                if (rearm_still) {
                    if (++st->quiet_samples >= REARM_STABLE_SAMPLES) {
                        if (pose_norm > 0.5f) {
                            st->gravity_x = waist->grav_x / pose_norm;
                            st->gravity_y = waist->grav_y / pose_norm;
                            st->gravity_z = waist->grav_z / pose_norm;
                        }
                        st->acc_norm_baseline = acc_norm;
                        st->gyro_bias_x = waist->gx;
                        st->gyro_bias_y = waist->gy;
                        st->gyro_bias_z = waist->gz;
                        st->waist_tilt = 0.0f;
                        st->cycle_armed = true;
                        st->quiet_samples = 0;
                        st->motion_energy = st->rest_energy;
                    }
                } else {
                    st->quiet_samples = 0;
                }
                st->motion_peak = 0.0f;
                st->dynamic_acc_peak = 0.0f;
                st->vertical_velocity = 0.0f;
                break;
            }

            if (start_signal) {
                if (++st->quiet_samples >= 3) {
                    st->phase = PHASE_DOWN;
                    st->phase_samples = 0;
                    st->cycle_samples = 0;
                    st->quiet_samples = 0;
                    st->active_samples = 0;
                    st->reverse_samples = 0;
                    st->down_direction = fabsf(st->vertical_accel) >= VERTICAL_REVERSE_G
                                       ? (st->vertical_accel > 0.0f ? 1 : -1) : 0;
                    st->vertical_velocity = 0.0f;
                    st->motion_peak = tilt;
                    st->dynamic_acc_peak = dynamic_acc;
                }
            } else {
                st->quiet_samples = 0;
                st->motion_peak = 0.0f;
                st->dynamic_acc_peak = 0.0f;
                if (st->rest_energy <= 0.0f) {
                    st->rest_energy = raw_energy;
                } else if (raw_energy < start_energy) {
                    st->rest_energy = 0.98f * st->rest_energy + 0.02f * raw_energy;
                }
                st->vertical_velocity = 0.0f;
            }
            break;
        }

        case PHASE_DOWN:
            st->phase_samples++;
            if (moving) st->active_samples++;
            st->quiet_samples = quiet ? st->quiet_samples + 1 : 0;
            if (st->down_direction == 0 &&
                fabsf(st->vertical_accel) >= VERTICAL_REVERSE_G) {
                st->down_direction = st->vertical_accel > 0.0f ? 1 : -1;
            }
            bool vertical_reversal = st->down_direction != 0 &&
                st->vertical_accel * st->down_direction < -VERTICAL_REVERSE_G;
            st->reverse_samples = vertical_reversal ? st->reverse_samples + 1 : 0;
            float tilt_drop = st->motion_peak - tilt;
            float required_drop = fmaxf(0.35f, st->motion_peak * 0.20f);
            bool tilt_reversal = st->motion_peak >= fmaxf(start_tilt, 0.8f) &&
                                 tilt_drop >= required_drop;
            /* A normal squat need not pause at the bottom.  Accept either a
             * short pause, a gravity-axis direction reversal, or the torso
             * tilt turning back toward its starting pose. */
            bool reached_bottom =
                (st->phase_samples >= 15 && st->quiet_samples >= 5) ||
                (st->phase_samples >= 12 && st->reverse_samples >= 3) ||
                (st->phase_samples >= 12 && tilt_reversal);
            if (reached_bottom &&
                (st->active_samples >= 3 || st->motion_peak >= start_tilt ||
                 st->dynamic_acc_peak >= START_DYNAMIC_G)) {
                st->phase = PHASE_BOTTOM;
                st->phase_samples = 0;
                st->quiet_samples = 0;
                st->active_samples = 0;
                st->reverse_samples = 0;
            } else if (st->phase_samples > 250) {
                reset_cycle(st);
            }
            break;

        case PHASE_BOTTOM:
            st->phase_samples++;
            st->active_samples = moving ? st->active_samples + 1 : 0;
            /* 最低点停住后再次持续运动，即进入起身阶段。 */
            if (st->phase_samples >= 3 && st->active_samples >= 2) {
                st->phase = PHASE_UP;
                st->phase_samples = 0;
                st->quiet_samples = 0;
                st->active_samples = 0;
            } else if (st->phase_samples > 120) {
                reset_cycle(st);
            }
            break;

        case PHASE_UP: {
            st->phase_samples++;
            if (moving) st->active_samples++;
            st->quiet_samples = quiet ? st->quiet_samples + 1 : 0;
            float adaptive_return = st->motion_peak * 0.40f;
            if (adaptive_return < return_tilt) adaptive_return = return_tilt;
            bool returned = tilt <= adaptive_return || st->motion_peak < bottom_tilt;
            /* Reaching UP already proves that a descent and a reversal were
             * observed.  At that point a stable stop completes the rep even
             * when the AHRS relative angle retains a small mounting drift. */
            bool ascent_seen = st->active_samples >= 2 || returned;
            if (st->cycle_samples >= MIN_WAIST_CYCLE_SAMPLES &&
                st->phase_samples >= 15 && st->quiet_samples >= 6 &&
                ascent_seen) {
                finish_rep(st, name);
            } else if (st->phase_samples > 250) {
                /* Last-resort completion for a noisy sensor: accept a cycle
                 * that returned to the start pose after a detected ascent. */
                if (st->cycle_samples >= MIN_WAIST_CYCLE_SAMPLES &&
                    st->active_samples >= 3 && returned) {
                    finish_rep(st, name);
                } else {
                    reset_cycle(st);
                }
            }
            break;
        }
    }

    st->last_motion_value = tilt;

    /* 仅训练/校准深蹲时每0.5秒输出一次，便于实机按数值定位阈值问题。 */
    static uint16_t squat_debug_div = 0;
    if (st->motion_type == MOTION_SQUAT && ++squat_debug_div >= 50) {
        squat_debug_div = 0;
        esp_rom_printf("SQDBG phase=%d tilt=%.2f energy=%.2f rest=%.2f gyro=%.2f dyn=%.3f vacc=%.3f vel=%.2f dir=%d rev=%u quiet=%u\n",
                       (int)st->phase, tilt, st->motion_energy,
                       st->rest_energy, gyro_norm, dynamic_acc, st->vertical_accel,
                       st->vertical_velocity, (int)st->down_direction,
                       (unsigned)st->reverse_samples,
                       (unsigned)st->quiet_samples);
    }
}

static void update_squat(motion_state_t *st, const imu_fused_t *waist)
{
    update_waist_cycle(st, waist, 0.7f, 2.0f, 1.0f, "SQUAT");
}

static void update_lunge(motion_state_t *st, const imu_fused_t *waist)
{
    update_waist_cycle(st, waist, 1.2f, 3.0f, 1.5f, "LUNGE");
}

static void update_situp(motion_state_t *st, const imu_fused_t *waist)
{
    update_waist_cycle(st, waist, 3.0f, 10.0f, 3.0f, "SITUP");
}

static void update_jump(motion_state_t *st, const imu_fused_t *waist)
{
    /* 加速度模长与板子朝向无关，竖戴时不再假设 Z 轴垂直地面。 */
    float acc_mag = vector_norm(waist->ax, waist->ay, waist->az);
    switch (st->phase) {
        case PHASE_IDLE:
            if (acc_mag > 1.35f) {
                st->phase = PHASE_UP;
                st->az_peak = acc_mag;
            }
            break;
        case PHASE_UP:
            if (acc_mag > st->az_peak) st->az_peak = acc_mag;
            if (acc_mag < 0.85f) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (acc_mag > 1.20f) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (acc_mag > 0.85f && acc_mag < 1.15f) {
                st->rep_count++;
                st->rep_event_id++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> JUMP +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}

static void update_sidebend(motion_state_t *st, const imu_fused_t *waist)
{
    update_waist_cycle(st, waist, 2.0f, 6.0f, 2.5f, "SIDEBEND");
}

static void update_bicep_curl(motion_state_t *st, const imu_fused_t *wrist)
{
    float gy = fabsf(wrist->gy);
    switch (st->phase) {
        case PHASE_IDLE:
            if (gy > CURL_GY_THRESHOLD) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (wrist->pitch > CURL_PITCH_UP) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (wrist->pitch < CURL_PITCH_DOWN) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (gy < 20.0f) {
                st->rep_count++;
                st->rep_event_id++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> CURL +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}

static void update_overhead_press(motion_state_t *st, const imu_fused_t *wrist)
{
    float ay = wrist->ay;
    switch (st->phase) {
        case PHASE_IDLE:
            if (ay > PRESS_AY_SPIKE) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (ay < PRESS_AY_RETURN) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (ay > 0.8f && ay < 1.2f) {
                st->rep_count++;
                st->rep_event_id++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> PRESS +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
        default: break;
    }
}

static void update_arm_raise(motion_state_t *st, const imu_fused_t *wrist)
{
    float pitch = fabsf(wrist->pitch);
    switch (st->phase) {
        case PHASE_IDLE:
            if (pitch > RAISE_PITCH_THRESHOLD) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (pitch < RAISE_PITCH_RETURN) {
                st->rep_count++;
                st->rep_event_id++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> RAISE +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
        default: break;
    }
}

/* ════════════════════════════════════════════════════════════════
 * Main update
 * ════════════════════════════════════════════════════════════════ */
void motion_state_update(motion_state_t *st,
                         const imu_fused_t *waist,
                         const imu_fused_t *wrist)
{
    if (!st->is_training) return;

    /* 每次训练/校准开始先站稳约 0.3 秒，自动记录板子当前佩戴方向。 */
    if (!st->baseline_ready) {
        update_wear_baseline(st, waist);
        return;
    }
    update_relative_tilt(st, waist);

    /* ── Detection phase ── */
    if (st->motion_type == MOTION_UNKNOWN) {
        float relative_roll = angle_delta(waist->roll, st->roll_baseline);
        if (s_detect.count == 0) {
            detect_reset();
            s_detect.pitch_min = s_detect.pitch_max = st->waist_tilt;
            s_detect.roll_min  = s_detect.roll_max  = relative_roll;
            s_detect.wrist_pitch_min = s_detect.wrist_pitch_max = wrist->pitch;
        }

        if (st->waist_tilt < s_detect.pitch_min) s_detect.pitch_min = st->waist_tilt;
        if (st->waist_tilt > s_detect.pitch_max) s_detect.pitch_max = st->waist_tilt;
        if (relative_roll < s_detect.roll_min) s_detect.roll_min = relative_roll;
        if (relative_roll > s_detect.roll_max) s_detect.roll_max = relative_roll;
        float acc_mag = vector_norm(waist->ax, waist->ay, waist->az);
        s_detect.az_sum    += acc_mag;
        s_detect.az_sq_sum += acc_mag * acc_mag;

        float gy2 = wrist->gy * wrist->gy;
        s_detect.wrist_gy_sq_sum += gy2;
        if (fabsf(wrist->ay) > s_detect.wrist_ay_max)
            s_detect.wrist_ay_max = fabsf(wrist->ay);
        if (wrist->pitch < s_detect.wrist_pitch_min) s_detect.wrist_pitch_min = wrist->pitch;
        if (wrist->pitch > s_detect.wrist_pitch_max) s_detect.wrist_pitch_max = wrist->pitch;

        if (fabsf(wrist->gx) > 30.0f || fabsf(wrist->gy) > 30.0f)
            s_detect.wrist_active = true;
        s_detect.count++;

        if (s_detect.count >= DETECT_WINDOW_SIZE) {
            st->motion_type = detect_classify();
            st->phase = PHASE_IDLE;
            esp_rom_printf(">>> DETECTED type=%d <<<\n", (int)st->motion_type);
        }
        return;
    }

    /* ── Dispatch to exercise-specific state machine ── */
    switch (st->motion_type) {
        case MOTION_SQUAT:          update_squat(st, waist);        break;
        case MOTION_LUNGE:          update_lunge(st, waist);        break;
        case MOTION_SITUP:          update_situp(st, waist);        break;
        case MOTION_JUMP:           update_jump(st, waist);         break;
        case MOTION_SIDEBEND:       update_sidebend(st, waist);     break;
        case MOTION_BICEP_CURL:     update_bicep_curl(st, wrist);   break;
        case MOTION_OVERHEAD_PRESS: update_overhead_press(st, wrist); break;
        case MOTION_ARM_RAISE:      update_arm_raise(st, wrist);    break;
        default: break;
    }

    /* Track peaks for scoring */
    if (st->waist_tilt > st->waist_pitch_peak)
        st->waist_pitch_peak = st->waist_tilt;
}
