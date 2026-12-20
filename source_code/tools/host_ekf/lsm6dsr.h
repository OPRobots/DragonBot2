#ifndef HOST_EKF_LSM6DSR_H
#define HOST_EKF_LSM6DSR_H

#include <stdbool.h>

bool lsm6dsr_gyro_sample_ready(void);
float lsm6dsr_get_gyro_z_radps(void);

#endif /* HOST_EKF_LSM6DSR_H */
