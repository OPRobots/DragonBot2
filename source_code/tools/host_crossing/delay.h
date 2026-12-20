#ifndef HOST_CROSSING_DELAY_H
#define HOST_CROSSING_DELAY_H

#include <stdint.h>

uint32_t get_clock_ticks(void);
void delay(uint32_t ms);
void delay_us(uint32_t us);
uint32_t read_cycle_counter(void);

#endif
