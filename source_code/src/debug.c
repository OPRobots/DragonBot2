#include <debug.h>

#include <math.h>

#include "bmp280.h"
#include "robotracer.h"

static bool debug_enabled = false;
static uint32_t debug_last_print_ms = 0;

static bool fans_demo_active = false;
static uint32_t fans_demo_start_ms = 0;
static uint8_t fans_demo_fan = 0;

static bool pressure_zero_active = false;
static bool pressure_zero_done = false;
static uint32_t pressure_zero_start_ms = 0;

static const uint8_t pressure_sweep_levels[] = {0, 5, 10, 15, 20};
#define PRESSURE_SWEEP_LEVEL_COUNT 5
#define PRESSURE_SWEEP_LEVEL_MS 10000u
static bool pressure_sweep_active = false;
static bool pressure_sweep_done = false;
static uint32_t pressure_sweep_start_ms = 0;
static uint8_t pressure_sweep_level = 0;

/**
 * @brief Imprime los valores de los sensores sin aplicar ninguna corrección
 *
 */
static void debug_sensors_raw(void) {
  if (get_clock_ticks() > debug_last_print_ms + 50) {
    for (uint8_t sensor = 0; sensor < get_line_sensor_count(); sensor++) {
      printf("%4d ", get_line_sensor_raw(sensor));
    }
    printf("| ");
    for (uint8_t sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
      printf("%4d ", get_mark_sensor_raw(sensor));
    }
    printf("\n");
    debug_last_print_ms = get_clock_ticks();
  }
}

static void debug_sensors_calibrated(void) {
  if (get_clock_ticks() > debug_last_print_ms + 50) {
    for (uint8_t sensor = 0; sensor < get_line_sensor_count(); sensor++) {
      printf("%4d ", get_line_sensor_calibrated(sensor));
    }
    printf("| ");
    for (uint8_t sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
      printf("%4d ", get_mark_sensor_calibrated(sensor));
    }

    printf("| ");
    line_sensors_update_position();
    printf("%ld", get_line_sensor_position());

    printf("\n");
    debug_last_print_ms = get_clock_ticks();
  }
}

static void debug_all_leds(void) {
  set_RGB_rainbow();
  warning_status_led(125);
  set_leds_mpu(50);
}

static void debug_posicion_correccion(void) {
  if (get_clock_ticks() > debug_last_print_ms + 50) {
    line_sensors_update_position();
    printf("%ld\n", get_line_sensor_position());
    debug_last_print_ms = get_clock_ticks();
  }
}

static void debug_line_position(void) {
  if (get_clock_ticks() > debug_last_print_ms + 50) {
    line_sensors_update_position();
    printf("%d\t%ld\t%d\n", -1200, get_line_sensor_position(), 1200);
    debug_last_print_ms = get_clock_ticks();
  }
}

static void debug_encoders(void) {
  if (get_clock_ticks() > debug_last_print_ms + 50) {
    printf("%ld (%ld)\t%ld (%ld)\n", get_encoder_left_ticks(), get_encoder_left_micrometers(), get_encoder_right_ticks(), get_encoder_right_micrometers());
    debug_last_print_ms = get_clock_ticks();
  }
}

static void debug_motors(void) {
  set_motors_speed(150, 150);
  if (get_clock_ticks() > debug_last_print_ms + 50) {
    printf("L: %4d mA ", get_motor_current_raw(0));
    printf("R: %4d mA ", get_motor_current_raw(1));
    printf(" | ");
    printf("L: %5.2f m/s ", get_encoder_left_speed());
    printf("R: %5.2f m/s ", get_encoder_right_speed());
    printf("\n");
    debug_last_print_ms = get_clock_ticks();
  }
}

static void debug_fans_demo_stop(void) {
  if (!fans_demo_active) {
    return;
  }
  fans_demo_active = false;
  fans_demo_fan = 0;
  set_fan_speed(0);
  printf("BMP OFF\n");
}

static void debug_pressure_zero_stop(void) {
  if (!pressure_zero_active) {
    return;
  }
  pressure_zero_active = false;
  pressure_zero_done = false;
  set_fan_speed(0);
  printf("BMP OFF\n");
}

static void debug_pressure_sweep_stop(void) {
  bool was_active = pressure_sweep_active;
  pressure_sweep_active = false;
  pressure_sweep_done = false;
  pressure_sweep_level = 0;
  if (!was_active) {
    return;
  }
  set_fan_speed(0);
  printf("BMP OFF\n");
}

static void debug_pressure_print_sample(uint32_t now, uint8_t fan) {
  if (!bmp280_has_sample()) {
    printf("BMP WAIT id=0x%02X\n", bmp280_get_chip_id());
    return;
  }
  float cycles_per_us = (float)SYSCLK_FREQUENCY_HZ / (float)MICROSECONDS_PER_SECOND;
  printf("BMP t=%lu id=0x%02X t_c=%.2f p_pa=%.2f p_hpa=%.3f dp_pa=%.2f "
         "mmh2o=%.3f g=%.2f base=%u adc_t=%ld adc_p=%ld fan=%u spi_us=%.1f upd_us=%.1f\n",
         (unsigned long)now, bmp280_get_chip_id(),
         (double)bmp280_get_temperature_c(),
         (double)bmp280_get_pressure_pa(),
         (double)bmp280_get_pressure_hpa(),
         (double)bmp280_get_delta_pa(),
         (double)bmp280_get_delta_mmh2o(),
         (double)bmp280_get_suction_grams(),
         (unsigned int)(bmp280_has_baseline() ? 1 : 0),
         (long)bmp280_get_raw_temperature(), (long)bmp280_get_raw_pressure(),
         fan,
         (double)((float)bmp280_get_spi_cycles() / cycles_per_us),
         (double)((float)bmp280_get_update_cycles() / cycles_per_us));
}

static void debug_fans_demo(void) {
  uint32_t now = get_clock_ticks();

  if (!fans_demo_active) {
    fans_demo_active = true;
    fans_demo_start_ms = now;
    fans_demo_fan = 0;
    set_fan_speed(0);
    debug_last_print_ms = now;
    printf("BMP DEMO t=%lu fan=0\n", (unsigned long)now);
  }

  if (fans_demo_fan == 0 && (now - fans_demo_start_ms) >= 2000u) {
    bmp280_zero();
    printf("BMP ZERO src=demo t=%lu p_pa=%.2f base=%u\n", (unsigned long)now,
           (double)bmp280_get_pressure_pa(),
           (unsigned int)(bmp280_has_baseline() ? 1 : 0));
    fans_demo_fan = 20;
    set_fan_speed(fans_demo_fan);
    printf("BMP DEMO t=%lu fan=%u\n", (unsigned long)now, fans_demo_fan);
  }

  if (now > debug_last_print_ms + 50) {
    debug_pressure_print_sample(now, fans_demo_fan);
    debug_last_print_ms = now;
  }
}

static void debug_pressure_zero(void) {
  uint32_t now = get_clock_ticks();

  if (!pressure_zero_active) {
    pressure_zero_active = true;
    pressure_zero_done = false;
    pressure_zero_start_ms = now;
    set_fan_speed(0);
    debug_last_print_ms = now;
  }

  if (!pressure_zero_done && (now - pressure_zero_start_ms) >= 1000u &&
      bmp280_has_sample()) {
    bmp280_zero();
    pressure_zero_done = true;
    printf("BMP ZERO src=manual t=%lu p_pa=%.2f base=%u\n", (unsigned long)now,
           (double)bmp280_get_pressure_pa(),
           (unsigned int)(bmp280_has_baseline() ? 1 : 0));
  }
}

static void debug_pressure_sweep(void) {
  uint32_t now = get_clock_ticks();

  if (!pressure_sweep_active) {
    if (pressure_sweep_done) {
      return;
    }
    pressure_sweep_active = true;
    pressure_sweep_done = false;
    pressure_sweep_start_ms = now;
    pressure_sweep_level = 0;
    set_fan_speed(0);
    debug_last_print_ms = now;
    printf("BMP STEP fan=0\n");
  }

  uint32_t elapsed = now - pressure_sweep_start_ms;
  while (pressure_sweep_active) {
    uint32_t level_end = ((uint32_t)pressure_sweep_level + 1u) * PRESSURE_SWEEP_LEVEL_MS;
    if (elapsed < level_end) {
      break;
    }
    if (pressure_sweep_level == 0) {
      bmp280_zero();
      printf("BMP ZERO src=sweep t=%lu p_pa=%.2f base=%u\n", (unsigned long)now,
             (double)bmp280_get_pressure_pa(),
             (unsigned int)(bmp280_has_baseline() ? 1 : 0));
    }
    pressure_sweep_level++;
    if (pressure_sweep_level >= PRESSURE_SWEEP_LEVEL_COUNT) {
      printf("BMP STEP END\n");
      set_fan_speed(0);
      printf("BMP OFF\n");
      pressure_sweep_active = false;
      pressure_sweep_done = true;
      break;
    }
    set_fan_speed(pressure_sweep_levels[pressure_sweep_level]);
    printf("BMP STEP fan=%u\n", pressure_sweep_levels[pressure_sweep_level]);
  }

  if (pressure_sweep_active && now > debug_last_print_ms + 50) {
    debug_pressure_print_sample(now, pressure_sweep_levels[pressure_sweep_level]);
    debug_last_print_ms = now;
  }
}

static void check_debug_active(void) {
  if (get_menu_select_btn()) {
    while (get_menu_select_btn()) {
    }
    debug_enabled = !debug_enabled;
    if (!debug_enabled) {
      menu_config_reset_values();
    }
    reset_encoders();
  }
}

bool is_debug_enabled(void) {
  return debug_enabled;
}

void debug_from_config(uint8_t type) {
  if (type != DEBUG_NONE) {
    check_debug_active();
  } else {
    debug_enabled = false;
  }
  if (!(debug_enabled && type == DEBUG_TYPE_FANS_DEMO)) {
    debug_fans_demo_stop();
  }
  if (!(debug_enabled && type == DEBUG_TYPE_PRESSURE_ZERO)) {
    debug_pressure_zero_stop();
  }
  if (!(debug_enabled && type == DEBUG_TYPE_PRESSURE_SWEEP)) {
    debug_pressure_sweep_stop();
  }
  if (debug_enabled) {
    set_RGB_color(0, 50, 0);
    switch (type) {
      case DEBUG_SRAM: {
#if LOG_DEBUG_ENABLED
        bool dump_was_paused = sram_log_is_paused();
        sram_flush_pending();
        sram_log_set_paused(true);
#endif
        bool flush_ok = (sram_log_pending() == 0u);
        printf("# dump,begin,format=1,source=debug_sram,log_debug=%d,records=%u,dropped=%u,flush_ok=%d,wheel_scale_x100=%ld,wheel_sep_x100=%ld\n",
               is_log_debug_enabled() ? 1 : 0,
               (unsigned)sram_get_total_records(),
               (unsigned)sram_log_dropped(),
               flush_ok ? 1 : 0,
               (long)lroundf(get_micrometers_per_tick() * 100.0f),
               (long)lroundf(get_wheels_separation() * 100.0f));
        robotracer_print_lap_metadata();
        sram_print_logs(SRAM_TYPE_CONTROL);
        sram_print_logs(SRAM_TYPE_CONTROL_DEBUG);
        sram_print_logs(SRAM_TYPE_ODOMETRY);
        sram_print_logs(SRAM_TYPE_ODOMETRY_DEBUG);
#if LOG_DEBUG_ENABLED
        sram_print_logs(SRAM_TYPE_EKF_INPUT_DEBUG);
#endif
        sram_print_logs(SRAM_TYPE_BAROMETER);
        sram_print_logs(SRAM_TYPE_BAROMETER_DEBUG);
        sram_print_logs(SRAM_TYPE_LOG_MACROARRAY);
        rt_map_print();
        printf("# dump,end,format=1,source=debug_sram\n");
#if LOG_DEBUG_ENABLED
        sram_log_set_paused(dump_was_paused);
#endif
        debug_enabled = false;
        menu_config_reset_values();
        break;
      }
      case DEBUG_TYPE_SENSORS_RAW:
        debug_sensors_raw();
        break;
      case DEBUG_TYPE_SENSORS_CALIBRATED:
        debug_sensors_calibrated();
        break;
      case DEBUG_TYPE_LINE_POSITION:
        debug_line_position();
        break;
      case DEBUG_TYPE_MOTORS:
        debug_motors();
        break;
      case DEBUG_TYPE_ENCODERS:
        debug_encoders();
        break;
      case DEBUG_TYPE_CORRECCION_POSICION:
        debug_posicion_correccion();
        break;
      case DEBUG_TYPE_LEDS_PARTY:
        debug_all_leds();
        break;
      case DEBUG_TYPE_FANS_DEMO:
        debug_fans_demo();
        break;
      case DEBUG_TYPE_PRESSURE_ZERO:
        debug_pressure_zero();
        break;
      case DEBUG_TYPE_PRESSURE_SWEEP:
        debug_pressure_sweep();
        break;
      case DEBUG_TYPE_ROBOTRACER_MAP:
        rt_map_print();
        debug_enabled = false;
        menu_config_reset_values();
        break;
    }
  } else {
    set_RGB_color(0, 0, 0);
  }
}

void debug_from_main(uint8_t type) {
  debug_enabled = true;
  debug_from_config(type);
}