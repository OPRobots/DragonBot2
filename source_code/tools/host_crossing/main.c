/*
 * Host harness para validar la selección de índice tras cruce de
 * `line_sensors_update_position()` (src/sensors.c) con bias del EKF.
 *
 * Compila sensors.c + odometry.c reales con -Dstatic= y stubs de hardware.
 * Inyecta X[S_BG]=bias y lsm6dsr_get_gyro_z_radps()=raw:
 *   corregido = raw - bias decide el hemisferio (sensor 7 = izquierda,
 *   sensor 17 = derecha) al salir de un cruce.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "delay.h"
#include "encoders.h"
#include "eeprom.h"
#include "leds.h"
#include "lsm6dsr.h"
#include "menu_run.h"
#include "odometry.h"
#include "sensors.h"

/* Símbolos de fichero expuestos por -Dstatic= en sensors.c/odometry.c. */
extern float X[6];
extern volatile uint16_t line_sensors_raw[24];
extern int16_t line_sensors_thr[24];
extern volatile int32_t line_position;
extern int8_t sensor_reference_index;
extern bool is_crossing_intersection;

static float gyro_raw_radps;
static bool race_started = true;
static enum filter_mode filter_mode = FILTER_BIGGER;
static enum sensors_mode sensors_mode = SENSORS_DIGITAL;
static uint32_t clock_ticks = 100000u;
static int32_t encoder_avg_mm = 500;
static int16_t eeprom_data[128];

float lsm6dsr_get_gyro_z_radps(void) { return gyro_raw_radps; }
bool lsm6dsr_gyro_sample_ready(void) { return false; }

float get_micrometers_per_tick(void) { return 69.490f; }
float get_wheels_separation(void) { return 125.640f; }
void config_set_micrometers_per_tick(float value) { (void)value; }
void config_set_wheels_separation(float value) { (void)value; }

uint16_t get_offtrack_time(void) { return 150u; }
bool is_race_started(void) { return race_started; }
void emergency_stop(void) {}

float map(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

bool get_menu_mode_btn(void) { return false; }
bool get_menu_select_btn(void) { return false; }
enum filter_mode menu_run_get_filter_mode(void) { return filter_mode; }
enum sensors_mode menu_run_get_sensors_mode(void) { return sensors_mode; }

uint32_t get_clock_ticks(void) { return clock_ticks; }
void delay(uint32_t ms) { (void)ms; }
void delay_us(uint32_t us) { (void)us; }
uint32_t read_cycle_counter(void) { return clock_ticks * 1000u; }

int32_t get_encoder_left_diff_ticks(void) { return 0; }
int32_t get_encoder_right_diff_ticks(void) { return 0; }
int32_t get_encoder_avg_millimeters(void) { return encoder_avg_mm; }
void reset_encoders(void) {}

int16_t *eeprom_get_data(void) { return eeprom_data; }
void eeprom_set_data(uint16_t index, int16_t *data, uint16_t length) {
  (void)index;
  (void)data;
  (void)length;
}

void set_status_led(bool state) { (void)state; }
void set_RGB_color(uint32_t r, uint32_t g, uint32_t b) {
  (void)r;
  (void)g;
  (void)b;
}
void set_RGB_rainbow(void) {}
void set_info_led(enum info_led index, bool state) {
  (void)index;
  (void)state;
}
void clear_info_leds(void) {}
void set_info_leds(void) {}

void gpio_clear(uint32_t port, uint16_t pins) {
  (void)port;
  (void)pins;
}
void gpio_set(uint32_t port, uint16_t pins) {
  (void)port;
  (void)pins;
}

static void setup_case(float bias_radps, float raw_radps) {
  memset((void *)line_sensors_raw, 0, sizeof(line_sensors_raw));
  for (int i = 0; i < 24; i++) {
    line_sensors_thr[i] = 1;
  }
  /* Dos sensores activos, uno por hemisferio (7 izquierda, 17 derecha). */
  line_sensors_raw[7] = 4096;
  line_sensors_raw[17] = 4096;
  line_position = 0;
  sensor_reference_index = -1;
  is_crossing_intersection = true; /* fuerza la rama de salida de cruce */
  gyro_raw_radps = raw_radps;
  X[5] = bias_radps; /* S_BG */
  race_started = true;
  filter_mode = FILTER_BIGGER;
  sensors_mode = SENSORS_DIGITAL;
  clock_ticks = 100000u;
  encoder_avg_mm = 500;
}

static void run_case(const char *name, float bias_radps, float raw_radps) {
  setup_case(bias_radps, raw_radps);
  line_sensors_update_position();
  printf("case=%s bias=%.5f raw=%.5f corrected=%.5f ref=%d pos=%ld crossing=%d\n",
         name, bias_radps, raw_radps, odometry_get_gyro_rate_corrected(),
         (int)sensor_reference_index, (long)line_position,
         is_crossing_intersection ? 1 : 0);
}

int main(void) {
  run_case("bias_flips_sign", 0.09470f, 0.05000f);
  run_case("no_bias_right", 0.00000f, 0.05000f);
  run_case("bias_but_right", 0.09470f, 0.12000f);
  run_case("negative_corrected", 0.02000f, -0.05000f);
  return 0;
}
