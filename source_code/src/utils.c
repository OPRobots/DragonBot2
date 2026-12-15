#include <utils.h>

float map(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float constrain(float x, float min, float max) {
  if (x > max) {
    return max;
  } else if (x < min) {
    return min;
  } else {
    return x;
  }
}

int16_t clamp_i16(long value) {
  if (value > INT16_MAX) {
    return INT16_MAX;
  }
  if (value < INT16_MIN) {
    return INT16_MIN;
  }
  return (int16_t)value;
}

uint16_t clamp_u16(float value) {
  if (value <= 0.0f) {
    return 0;
  }
  if (value >= 65535.0f) {
    return UINT16_MAX;
  }
  return (uint16_t)lroundf(value);
}
