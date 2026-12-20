#include "robotracer.h"

#include <math.h>
#include <stdio.h>

#include "config.h"
#include "encoders.h"

/* D21: el sensor de marcas esta 47 mm por delante del eje; al detectar la
 * marca START el eje queda x=-47 mm en el marco fisico de la marca
 * (y=0, theta=0 sobre la tangente de START). Solo se aplica en
 * robotracer_start_map(); odometry_reset() generico queda intacto. */
#define ROBOTRACER_START_X_MM (-47.0f)
#define ROBOTRACER_START_Y_MM (0.0f)
#define ROBOTRACER_START_THETA_RAD (0.0f)

static volatile enum robotracer_phase current_phase = RT_IDLE;

static uint32_t last_mark_left_edges = 0;
static uint32_t last_mark_right_edges = 0;

static int32_t last_robotracer_map_mm = 0;
static int32_t start_map_mm = 0;

static bool lap_metadata_valid = false;
static int32_t lap_start_distance_mm = 0;
static int32_t lap_end_distance_mm = 0;
static float lap_end_x_mm = 0.0f;
static float lap_end_y_mm = 0.0f;

static bool robotracer_mark_left_rising(void) {
  uint32_t edges = get_mark_sensor_left_edges();
  if (edges == last_mark_left_edges) {
    return false;
  }
  last_mark_left_edges = edges;
  return true;
}

static bool robotracer_mark_right_rising(void) {
  uint32_t edges = get_mark_sensor_right_edges();
  if (edges == last_mark_right_edges) {
    return false;
  }
  last_mark_right_edges = edges;
  return true;
}

static void robotracer_set_phase(enum robotracer_phase phase) {
  current_phase = phase;
}

enum robotracer_phase robotracer_get_phase(void) {
  return current_phase;
}

static uint32_t robotracer_distance_mm(void) {
  int32_t distance = get_encoder_avg_millimeters() - start_map_mm;
  return distance > 0 ? (uint32_t)distance : 0u;
}

static void robotracer_open_sector(void) {
  rt_map_open_sector(odometry_get_x(), odometry_get_y(), odometry_get_theta_rad(), robotracer_distance_mm(), get_clock_ticks());
}

static void robotracer_close_sector(bool force_straight) {
  rt_map_close_sector(odometry_get_x(), odometry_get_y(), odometry_get_theta_rad(), robotracer_distance_mm(), get_clock_ticks(), force_straight);
}

static void robotracer_start_map(void) {
  set_RGB_color(0, 0, 100);
  odometry_reset();
  odometry_set_pose(ROBOTRACER_START_X_MM, ROBOTRACER_START_Y_MM, ROBOTRACER_START_THETA_RAD);
  rt_map_begin();
  start_map_mm = get_encoder_avg_millimeters();
  last_robotracer_map_mm = get_encoder_avg_millimeters();
  lap_metadata_valid = false;
  lap_start_distance_mm = start_map_mm;
  lap_end_distance_mm = start_map_mm;
  lap_end_x_mm = 0.0f;
  lap_end_y_mm = 0.0f;
  rt_map_add_sample(odometry_get_x(), odometry_get_y(), odometry_get_theta_rad(), odometry_get_angular_speed());
  robotracer_open_sector();
  sram_format(); // TODO: check if this is safe to call here
}

static void robotracer_end_map(void) {
  set_RGB_color(0, 0, 100);
  rt_map_add_sample(odometry_get_x(), odometry_get_y(), odometry_get_theta_rad(), odometry_get_angular_speed());
  robotracer_close_sector(true);
  lap_end_distance_mm = get_encoder_avg_millimeters();
  lap_end_x_mm = odometry_get_x();
  lap_end_y_mm = odometry_get_y();
  lap_metadata_valid = true;
}

static void robotracer_map(void) {
  int32_t now_mm = get_encoder_avg_millimeters();
  if (now_mm - last_robotracer_map_mm >= (int32_t)RT_MAP_SAMPLE_INTERVAL_MM) {
    rt_map_add_sample(odometry_get_x(), odometry_get_y(), odometry_get_theta_rad(), odometry_get_angular_speed());
    last_robotracer_map_mm = now_mm;
  }
  if (is_mark_sensor_left()) {
    set_RGB_color(100, 0, 0);
    if (robotracer_mark_left_rising()) {
      robotracer_close_sector(rt_map_get_sector_count() == 0);
      robotracer_open_sector();
    }
  } else {
    set_RGB_color(0, 0, 0);
  }
}

static void robotracer_save_map(void) {
  delay(50);
  set_RGB_color(100, 100, 0);
  bool saved = rt_map_save();
  set_RGB_color(saved ? 0 : 100, saved ? 100 : 0, 0);
  delay(500);
}

void robotracer_start(void) {
  uint32_t start_ms = get_clock_ticks();
  uint16_t elapsed_ms = 5;
  while (get_clock_ticks() < (start_ms + get_start_millis())) {
    elapsed_ms = get_clock_ticks() - start_ms;
    uint8_t r = 0, g = 0;
    r = map(elapsed_ms, 0, get_start_millis(), 255, 0);
    g = map(elapsed_ms, 0, 1000, 0, 255);
    set_RGB_color(r, g, 0);
    if ((elapsed_ms > get_start_millis() * 0.75 || get_start_millis() == 0) && get_kinematics().fan_speed > 0) {
      set_target_fan_speed(get_kinematics().fan_speed, 500);
      set_line_sensors_correction_enabled(true);
    }
  }
  while (get_ideal_fan_speed() < get_kinematics().fan_speed) {
    set_RGB_rainbow();
  }
  set_RGB_color(0, 0, 0);
  delay(100);

  mark_sensors_reset_status();
  last_mark_right_edges = get_mark_sensor_right_edges();
  last_mark_left_edges = get_mark_sensor_left_edges();
  reset_encoders();
  odometry_reset();

  robotracer_set_phase(RT_STARTING);
}

void robotracer_loop(void) {
  switch (robotracer_get_phase()) {
    case RT_STARTING:
      set_target_linear_speed(500);
      while (get_encoder_avg_millimeters() < 100) {
        if (robotracer_mark_right_rising()) {
          robotracer_start_map();
          robotracer_set_phase(RT_EXPLORE);
          set_target_linear_speed(get_kinematics().linear_speed);
          return;
        }
      }

      set_target_linear_speed(get_kinematics().linear_speed);
      robotracer_set_phase(RT_STARTED);
      break;
    case RT_STARTED:
      if (robotracer_mark_right_rising()) {
        robotracer_start_map();
        robotracer_set_phase(RT_EXPLORE);
      }
      break;
    case RT_EXPLORE:
      if (robotracer_mark_right_rising()) {
        robotracer_end_map();
        robotracer_set_phase(RT_ENDING);
        return;
      }
      robotracer_map();
      break;
    case RT_ENDING: {
      uint32_t ending_mm = get_encoder_avg_millimeters();
      set_target_linear_speed(500);
      while (get_encoder_avg_millimeters() - ending_mm < 250) {
      }
      force_target_linear_speed(0);
      robotracer_set_phase(RT_ENDED);
    } break;
    case RT_ENDED:
      delay(500);
      set_target_fan_speed(0, 0);
      robotracer_save_map();
      set_race_started(false);
      break;
    default:
      // None
      break;
  }
}

void robotracer_print_lap_metadata(void) {
  if (!lap_metadata_valid) {
    return;
  }
  long wheel_scale_centi = lroundf(get_micrometers_per_tick() * 100.0f);
  long wheel_separation_centi = lroundf(get_wheels_separation() * 100.0f);
  printf("# map,begin,format=1,source=robotracer,valid=1,frame=start_mark,start_distance_mm=%ld,end_distance_mm=%ld,start_x_mm=%.2f,start_y_mm=%.2f,start_theta_deg=%.2f,end_x_mm=%.2f,end_y_mm=%.2f,wheel_scale_centi=%ld,wheel_separation_centi=%ld\n",
         (long)lap_start_distance_mm, (long)lap_end_distance_mm,
         (double)ROBOTRACER_START_X_MM, (double)ROBOTRACER_START_Y_MM,
         (double)(ROBOTRACER_START_THETA_RAD * 180.0f / PI),
         (double)lap_end_x_mm, (double)lap_end_y_mm,
         wheel_scale_centi, wheel_separation_centi);
}

void robotracer_log_mark_sample(void) {
  static uint8_t divider = 0;
  if (current_phase == RT_IDLE || !is_race_started()) {
    return;
  }
  if (++divider < 2) {
    return;
  }
  divider = 0;

  // 500 Hz: 51 B/registro (48 de payload + 3 de cabecera) en 512 KB dan ~20,5 s; la marca de 19 mm a 2000 mm/s dura 9,5 ms (~5 muestras).
  log_macroarray_t log = {0};
  log.field[0] = get_mark_sensor_raw(0);
  log.field[1] = get_mark_sensor_raw(1);
  log.field[2] = get_mark_sensor_raw(2);
  log.field[3] = get_mark_sensor_raw(3);
  log.field[4] = is_mark_sensor_left();
  log.field[5] = is_mark_sensor_right();
  log.field[6] = current_phase;
  log.field[7] = get_encoder_avg_millimeters();
  log.field[8] = (int32_t)(get_battery_voltage() * 1000.0f);
  log.field[9] = get_mark_sensor_thr(2);
  log.field[10] = get_mark_sensor_thr(3);
  sram_log(SRAM_TYPE_LOG_MACROARRAY, &log, sizeof(log));
}
