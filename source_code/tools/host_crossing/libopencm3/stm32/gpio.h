#ifndef HOST_CROSSING_GPIO_H
#define HOST_CROSSING_GPIO_H
#include <stdint.h>
#define GPIO13 13
#define GPIO14 14
#define GPIO15 15
#define GPIOC 2
void gpio_clear(uint32_t port, uint16_t pins);
void gpio_set(uint32_t port, uint16_t pins);
#endif
