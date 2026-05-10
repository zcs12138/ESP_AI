#include "mahony.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

void mahony_init(mahony_t *m, float kp, float ki)
{
    m->q0 = 1.0f;
    m->q1 = m->q2 = m->q3 = 0.0f;
    m->twoKp = 2.0f * kp;
    m->twoKi = 2.0f * ki;
    m->integralFBx = m->integralFBy = m->integralFBz = 0.0f;
}

void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt)
{
    float recipNorm;
    float q0, q1, q2, q3;

    /* dps → rad/s */
    gx *= (float)(M_PI / 180.0);
    gy *= (float)(M_PI / 180.0);
    gz *= (float)(M_PI / 180.0);

    q0 = m->q0; q1 = m->q1; q2 = m->q2; q3 = m->q3;

    /* 仅在加速度计有效时做修正 */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        /* 归一化加速度计 */
        recipNorm = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        /* 估计重力方向 */
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 误差 = 加速度计 × 估计重力 */
        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        /* PI 控制器 */
        if (m->twoKi > 0.0f) {
            m->integralFBx += m->twoKi * ex * dt;
            m->integralFBy += m->twoKi * ey * dt;
            m->integralFBz += m->twoKi * ez * dt;
            gx += m->integralFBx;
            gy += m->integralFBy;
            gz += m->integralFBz;
        } else {
            m->integralFBx = m->integralFBy = m->integralFBz = 0.0f;
        }

        gx += m->twoKp * ex;
        gy += m->twoKp * ey;
        gz += m->twoKp * ez;
    }

    /* 四元数积分 */
    gx *= (0.5f * dt);
    gy *= (0.5f * dt);
    gz *= (0.5f * dt);

    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += (qa * gx + qc * gz - q3 * gy);
    q2 += (qa * gy - qb * gz + q3 * gx);
    q3 += (qa * gz + qb * gy - qc * gx);

    /* 归一化四元数 */
    recipNorm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    m->q0 = q0 * recipNorm;
    m->q1 = q1 * recipNorm;
    m->q2 = q2 * recipNorm;
    m->q3 = q3 * recipNorm;
}

void mahony_get_euler(const mahony_t *m,
                      float *roll, float *pitch, float *yaw)
{
    *roll = atan2f(2.0f * (m->q0 * m->q1 + m->q2 * m->q3),
                   1.0f - 2.0f * (m->q1 * m->q1 + m->q2 * m->q2))
            * (180.0f / (float)M_PI);

    float sp = 2.0f * (m->q0 * m->q2 - m->q3 * m->q1);
    if (fabsf(sp) >= 1.0f)
        *pitch = copysignf(90.0f, sp);
    else
        *pitch = asinf(sp) * (180.0f / (float)M_PI);

    *yaw = atan2f(2.0f * (m->q0 * m->q3 + m->q1 * m->q2),
                   1.0f - 2.0f * (m->q2 * m->q2 + m->q3 * m->q3))
            * (180.0f / (float)M_PI);
}
