#ifndef HOST_CROSSING_CONFIG_H
#define HOST_CROSSING_CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <stdio.h>

#include "sensors.h"

#define LOG_DEBUG_ENABLED 0
#define MICROMETERS_PER_TICK 69.490f
#define WHEELS_SEPARATION 125.640f
#define LINE_CALIBRATION_MS 5000
#define LINE_SENSOR_MAX_VALUE 4096
#define LINE_SENSOR_MIN_VALUE 0
#define SENSORS_ANALOG_MIN_PERCENT 0.20
#define SENSORS_ANALOG_MAX_PERCENT 0.80
#define OFFTRACK_MS 150

/* API usada por sensors.c/odometry.c que en firmware vive en config/control/utils. */
float get_micrometers_per_tick(void);
float get_wheels_separation(void);
void config_set_micrometers_per_tick(float value);
void config_set_wheels_separation(float value);
uint16_t get_offtrack_time(void);
bool is_race_started(void);
void emergency_stop(void);
float map(float x, float in_min, float in_max, float out_min, float out_max);
bool get_menu_mode_btn(void);
bool get_menu_select_btn(void);

#endif
