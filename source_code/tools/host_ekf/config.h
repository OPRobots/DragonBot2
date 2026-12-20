#ifndef HOST_EKF_CONFIG_H
#define HOST_EKF_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

float get_micrometers_per_tick(void);
float get_wheels_separation(void);
void config_set_micrometers_per_tick(float value);
void config_set_wheels_separation(float value);
bool is_log_debug_enabled(void);
int32_t get_log_distance_mm(void);

#endif /* HOST_EKF_CONFIG_H */
