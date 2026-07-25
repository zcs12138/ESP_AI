#ifndef _MAHONY_H_
#define _MAHONY_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float q0, q1, q2, q3;
    float twoKp, twoKi;
    float integralFBx, integralFBy, integralFBz;
} mahony_t;

void mahony_init(mahony_t *m, float kp, float ki);
bool mahony_set_from_accel(mahony_t *m, float ax, float ay, float az);
void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt);
void mahony_get_euler(const mahony_t *m,
                      float *roll, float *pitch, float *yaw);
void mahony_get_gravity(const mahony_t *m,
                        float *gx, float *gy, float *gz);

#ifdef __cplusplus
}
#endif

#endif
