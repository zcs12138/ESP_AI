#ifndef _MAHONY_H_
#define _MAHONY_H_

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float q0, q1, q2, q3;
    float twoKp, twoKi;
    float integralFBx, integralFBy, integralFBz;
} mahony_t;

void mahony_init(mahony_t *m, float kp, float ki);
void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt);
void mahony_get_euler(const mahony_t *m,
                      float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif
