#ifndef _IMU_HOST_H_
#define _IMU_HOST_H_

#include "data_type.h"
#include <stdbool.h>
#include "i2c_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

bool imu_host_init(void);
bool imu_host_read(imu_fused_t *out);
i2c_bus_handle_t imu_host_get_i2c_bus(void);

#ifdef __cplusplus
}
#endif

#endif