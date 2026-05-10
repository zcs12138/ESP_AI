#include <string.h>
#include <math.h>
#include "esp_rom_sys.h"
#include "state_machine.h"

#define TRAIN_START_ACC_TH     0.35f
#define TRAIN_STOP_COUNT       20

#define DOWN_PITCH_TH          -8.0f
#define BOTTOM_PITCH_TH        -18.0f
#define UP_PITCH_TH            -5.0f

static bool wrist_is_active(const imu_packet_t *w)
{
    float sum = fabsf(w->ax) + fabsf(w->ay) + fabsf(w->az)
              + fabsf(w->gx) + fabsf(w->gy) + fabsf(w->gz);

    return (sum > 0.5f);
}

void motion_state_init(motion_state_t *st)
{
    memset(st, 0, sizeof(motion_state_t));
    st->phase = PHASE_IDLE;
}

void motion_state_update(motion_state_t *st,
                         const imu_fused_t *waist,
                         const imu_packet_t *wrist)
{
    static int idle_cnt = 0;

    bool waist_move = fabsf(waist->ax) > TRAIN_START_ACC_TH ||
                      fabsf(waist->ay) > TRAIN_START_ACC_TH ||
                      fabsf(waist->az - 1.0f) > TRAIN_START_ACC_TH;

    bool wrist_move = wrist_is_active(wrist);

    if (waist_move && wrist_move)
    {
        st->is_training = true;
        idle_cnt = 0;
    }
    else
    {
        idle_cnt++;
        if (idle_cnt > TRAIN_STOP_COUNT)
        {
            st->is_training = false;
            st->phase = PHASE_IDLE;
        }
    }

    if (!st->is_training) return;

    float pitch = waist->pitch;

    switch(st->phase)
    {
        case PHASE_IDLE:
            if (pitch < DOWN_PITCH_TH)
            {
                st->phase = PHASE_DOWN;
            }
            break;

        case PHASE_DOWN:
            if (pitch < BOTTOM_PITCH_TH)
            {
                st->phase = PHASE_BOTTOM;
            }
            break;

        case PHASE_BOTTOM:
            if (pitch > UP_PITCH_TH)
            {
                st->phase = PHASE_UP;
            }
            break;

        case PHASE_UP:
            if (pitch > -2.0f)
            {
                st->rep_count++;
                st->phase = PHASE_IDLE;
                esp_rom_printf(">>> REP +1 : %u <<<\n", (unsigned)st->rep_count);
            }
            break;
    }
}