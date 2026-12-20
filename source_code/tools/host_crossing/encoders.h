#ifndef HOST_CROSSING_ENCODERS_H
#define HOST_CROSSING_ENCODERS_H

#include <stdint.h>

int32_t get_encoder_left_diff_ticks(void);
int32_t get_encoder_right_diff_ticks(void);
int32_t get_encoder_avg_millimeters(void);
void reset_encoders(void);

#endif
