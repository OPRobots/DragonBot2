#ifndef __UTILS_H
#define __UTILS_H

#include <math.h>
#include <stdint.h>

float map(float x, float in_min, float in_max, float out_min, float out_max);
float constrain(float x, float min, float max);
int16_t clamp_i16(long value);
uint16_t clamp_u16(float value);

#endif