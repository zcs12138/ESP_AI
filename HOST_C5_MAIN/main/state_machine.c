#include <string.h>
#include <math.h>
#include "esp_rom_sys.h"
#include "state_machine.h"

/* ── Common thresholds ── */
#define TRAIN_START_ACC_TH     0.35f
#define TRAIN_STOP_COUNT       20

/* ── Motion detection window (600ms at 100Hz) ── */
#define DETECT_WINDOW_SIZE     60

/* ── Squat thresholds (waist pitch) ── */
#define SQUAT_DOWN_PITCH       -8.0f
#define SQUAT_BOTTOM_PITCH     -18.0f
#define SQUAT_UP_PITCH         -5.0f

/* ── Lunge thresholds (shallower pitch) ── */
#define LUNGE_DOWN_PITCH       -6.0f
#define LUNGE_BOTTOM_PITCH     -12.0f
#define LUNGE_UP_PITCH         -3.0f

/* ── Sit-up thresholds ── */
#define SITUP_DOWN_PITCH       -10.0f
#define SITUP_BOTTOM_PITCH     -25.0f
#define SITUP_UP_PITCH         -5.0f

/* ── Jump thresholds (vertical acceleration) ── */
#define JUMP_AZ_SPIKE          1.8f
#define JUMP_AZ_LAND           0.5f

/* ── Side bend thresholds (waist roll) ── */
#define SIDEBEND_DOWN_ROLL     12.0f
#define SIDEBEND_BOTTOM_ROLL   20.0f
#define SIDEBEND_UP_ROLL       6.0f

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

static void update_squat(motion_state_t *st, const imu_fused_t *waist)
{
    float pitch = waist->pitch;
    switch (st->phase) {
        case PHASE_IDLE:
            if (pitch < SQUAT_DOWN_PITCH) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (pitch < SQUAT_BOTTOM_PITCH) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (pitch > SQUAT_UP_PITCH) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (pitch > -2.0f) {
                st->rep_count++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> SQUAT +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}

static void update_lunge(motion_state_t *st, const imu_fused_t *waist)
{
    float pitch = waist->pitch;
    switch (st->phase) {
        case PHASE_IDLE:
            if (pitch < LUNGE_DOWN_PITCH) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (pitch < LUNGE_BOTTOM_PITCH) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (pitch > LUNGE_UP_PITCH) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (pitch > -1.0f) {
                st->rep_count++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> LUNGE +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}

static void update_situp(motion_state_t *st, const imu_fused_t *waist)
{
    float pitch = waist->pitch;
    switch (st->phase) {
        case PHASE_IDLE:
            if (pitch < SITUP_DOWN_PITCH) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (pitch < SITUP_BOTTOM_PITCH) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (pitch > SITUP_UP_PITCH) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (pitch > -1.0f) {
                st->rep_count++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> SITUP +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}

static void update_jump(motion_state_t *st, const imu_fused_t *waist)
{
    float az = waist->az;
    switch (st->phase) {
        case PHASE_IDLE:
            if (az > JUMP_AZ_SPIKE) {
                st->phase = PHASE_UP;
                st->az_peak = az;
            }
            break;
        case PHASE_UP:
            if (az > st->az_peak) st->az_peak = az;
            if (az < 1.0f) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (az < JUMP_AZ_LAND) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (az > 0.8f && az < 1.2f) {
                st->rep_count++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> JUMP +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}

static void update_sidebend(motion_state_t *st, const imu_fused_t *waist)
{
    float roll = fabsf(waist->roll);
    switch (st->phase) {
        case PHASE_IDLE:
            if (roll > SIDEBEND_DOWN_ROLL) st->phase = PHASE_DOWN;
            break;
        case PHASE_DOWN:
            if (roll > SIDEBEND_BOTTOM_ROLL) st->phase = PHASE_BOTTOM;
            break;
        case PHASE_BOTTOM:
            if (roll < SIDEBEND_UP_ROLL) st->phase = PHASE_UP;
            break;
        case PHASE_UP:
            if (roll < 3.0f) {
                st->rep_count++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> SIDEBEND +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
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
    static int idle_cnt = 0;

    /* Check if both sensors show movement */
    bool waist_move = fabsf(waist->ax) > TRAIN_START_ACC_TH ||
                      fabsf(waist->ay) > TRAIN_START_ACC_TH ||
                      fabsf(waist->az - 1.0f) > TRAIN_START_ACC_TH;

    bool wrist_move = fabsf(wrist->ax) > 0.3f ||
                      fabsf(wrist->ay - 1.0f) > 0.3f ||
                      fabsf(wrist->gx) > 30.0f ||
                      fabsf(wrist->gy) > 30.0f;

    if (waist_move || wrist_move) {
        st->is_training = true;
        idle_cnt = 0;
    } else {
        idle_cnt++;
        if (idle_cnt > TRAIN_STOP_COUNT) {
            st->is_training = false;
            st->phase = PHASE_IDLE;
            if (st->motion_type != MOTION_UNKNOWN) {
                st->motion_type = MOTION_UNKNOWN;
                detect_reset();
            }
        }
    }

    if (!st->is_training) return;

    /* ── Detection phase ── */
    if (st->motion_type == MOTION_UNKNOWN) {
        if (s_detect.count == 0) {
            detect_reset();
            s_detect.pitch_min = s_detect.pitch_max = waist->pitch;
            s_detect.roll_min  = s_detect.roll_max  = waist->roll;
            s_detect.wrist_pitch_min = s_detect.wrist_pitch_max = wrist->pitch;
        }

        if (waist->pitch < s_detect.pitch_min) s_detect.pitch_min = waist->pitch;
        if (waist->pitch > s_detect.pitch_max) s_detect.pitch_max = waist->pitch;
        if (waist->roll  < s_detect.roll_min)  s_detect.roll_min  = waist->roll;
        if (waist->roll  > s_detect.roll_max)  s_detect.roll_max  = waist->roll;
        s_detect.az_sum    += waist->az;
        s_detect.az_sq_sum += waist->az * waist->az;

        float gy2 = wrist->gy * wrist->gy;
        s_detect.wrist_gy_sq_sum += gy2;
        if (fabsf(wrist->ay) > s_detect.wrist_ay_max)
            s_detect.wrist_ay_max = fabsf(wrist->ay);
        if (wrist->pitch < s_detect.wrist_pitch_min) s_detect.wrist_pitch_min = wrist->pitch;
        if (wrist->pitch > s_detect.wrist_pitch_max) s_detect.wrist_pitch_max = wrist->pitch;

        if (wrist_move) s_detect.wrist_active = true;
        s_detect.count++;

        if (s_detect.count >= DETECT_WINDOW_SIZE) {
            st->motion_type = detect_classify();
            st->pitch_baseline = (s_detect.pitch_min + s_detect.pitch_max) / 2.0f;
            st->roll_baseline  = (s_detect.roll_min  + s_detect.roll_max)  / 2.0f;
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
    if (fabsf(waist->pitch) > fabsf(st->waist_pitch_peak))
        st->waist_pitch_peak = waist->pitch;
}
