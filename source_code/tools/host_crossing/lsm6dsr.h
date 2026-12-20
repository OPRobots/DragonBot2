#ifndef HOST_CROSSING_LSM6DSR_H
#define HOST_CROSSING_LSM6DSR_H

#include <stdbool.h>

float lsm6dsr_get_gyro_z_radps(void);
bool lsm6dsr_gyro_sample_ready(void);

#endif
