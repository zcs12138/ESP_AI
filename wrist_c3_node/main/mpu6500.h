#ifndef MPU6500_H
#define MPU6500_H

#include "esp_err.h"

esp_err_t mpu6500_init(void);
esp_err_t mpu6500_read(float *ax,float *ay,float *az,float *gx,float *gy,float *gz);

#endif
