#ifndef HOST_CROSSING_SENSORS_H
#define HOST_CROSSING_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/gpio.h>

#include "config.h"
#include "delay.h"
#include "eeprom.h"
#include "encoders.h"
#include "leds.h"
#include "menu_run.h"
#include "motors.h"

#define ADC1_CHANNEL_COUNT 3
#define LINE_SENSOR_COUNT 24
#define MUX_CHANNEL_COUNT (LINE_SENSOR_COUNT / ADC1_CHANNEL_COUNT)
#define ADC2_CHANNEL_COUNT 7
#define MARK_SENSOR_COUNT 4
#define LINE_SENSORS_DATA_LENGTH LINE_SENSOR_COUNT
#define MARK_SENSORS_DATA_LENGTH MARK_SENSOR_COUNT

uint8_t *get_adc1_channels(void);
uint8_t get_adc1_channel_count(void);
volatile uint16_t *get_adc1_raw(void);
uint8_t *get_adc2_channels(void);
uint8_t get_adc2_channel_count(void);
volatile uint16_t *get_adc2_raw(void);

void check_line_color(void);
uint8_t get_line_sensor_count(void);
uint16_t get_line_sensor_raw(uint8_t index);
uint16_t get_line_sensor_calibrated(uint8_t index);
int32_t get_line_sensor_position(void);
uint32_t get_line_sensor_active_mask(void);
bool is_line_crossing(void);

uint8_t get_mark_sensor_count(void);
uint16_t get_mark_sensor_raw(uint8_t index);
int16_t get_mark_sensor_thr(uint8_t index);
uint16_t get_mark_sensor_calibrated(uint8_t index);
bool is_mark_sensor_left(void);
bool is_mark_sensor_right(void);
uint32_t get_mark_sensor_left_edges(void);
uint32_t get_mark_sensor_right_edges(void);
void mark_sensors_reset_status(void);

void sensors_calibration(bool force);
void sensors_load_eeprom(void);
void sensors_print_calibration(void);
void line_sensors_update_mux_readings(void);
void line_sensors_update_position(void);
void line_sensors_reset_position(void);
void mark_sensors_update_readings(uint8_t index, uint16_t value);
void mark_sensors_update_status(void);

#endif
