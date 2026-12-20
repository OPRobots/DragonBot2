#ifndef HOST_CROSSING_LEDS_H
#define HOST_CROSSING_LEDS_H

#include <stdbool.h>
#include <stdint.h>

enum info_led {
  INFO_LED_1 = 0,
  INFO_LED_2 = 1,
  INFO_LED_3 = 2,
  INFO_LED_4 = 3,
  INFO_LED_5 = 4,
  INFO_LED_A = 5,
  INFO_LED_B = 6,
  INFO_LED_C = 7,
  INFO_LED_D = 8,
  INFO_LED_E = 9,
};

void set_status_led(bool state);
void set_RGB_color(uint32_t r, uint32_t g, uint32_t b);
void set_RGB_rainbow(void);
void set_info_led(enum info_led index, bool state);
void clear_info_leds(void);
void set_info_leds(void);

#endif
