#include "robotracer.h"

static enum robotracer_phase current_phase = RT_IDLE;

static bool last_mark_sensor_right = false;
static bool last_mark_sensor_left = false;

static int32_t last_robotracer_map_mm = 0;

static void robotracer_set_phase(enum robotracer_phase phase) {
  current_phase = phase;
}

static enum robotracer_phase robotracer_get_phase(void) {
  return current_phase;
}

static void robotracer_start_map(void) {
  // reset all odometry and whatnot
  // start first sector
  set_RGB_color(0, 100, 0);
}

static void robotracer_end_map(void) {
  // close last sector

  set_RGB_color(100, 0, 0);
}

static void robotracer_map(void) {
  if (get_encoder_avg_millimeters() - last_robotracer_map_mm >= RT_MAP_STEP_MM) {

    // if (is_mark_sensor_left()) {
    //   set_RGB_color(100, 0, 0);
    // } else {
    //   set_RGB_color(0, 0, 0);
    // }

    // TODO: map
    last_robotracer_map_mm = get_encoder_avg_millimeters();
  }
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

  reset_encoders();
  odometry_reset();

  robotracer_set_phase(RT_STARTING);
}

void robotracer_loop(void) {
  switch (robotracer_get_phase()) {
    case RT_STARTING:
      set_target_linear_speed(500);
      while (get_encoder_avg_millimeters() < 100) {
        if (!last_mark_sensor_right && is_mark_sensor_right()) {
          robotracer_start_map();
          robotracer_set_phase(RT_EXPLORE);
          set_target_linear_speed(get_kinematics().linear_speed);

          last_mark_sensor_left = is_mark_sensor_left();
          last_mark_sensor_right = is_mark_sensor_right();
          return;
        }
      }

      set_target_linear_speed(get_kinematics().linear_speed);
      robotracer_set_phase(RT_STARTED);
      break;
    case RT_STARTED:
      if (!last_mark_sensor_right && is_mark_sensor_right()) {
        robotracer_start_map();
        robotracer_set_phase(RT_EXPLORE);
      }
      break;
    case RT_EXPLORE:
      if (!last_mark_sensor_right && is_mark_sensor_right()) {
        robotracer_end_map();
        robotracer_set_phase(RT_ENDING);
        last_mark_sensor_left = is_mark_sensor_left();
        last_mark_sensor_right = is_mark_sensor_right();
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
      // TODO: process map
      set_race_started(false);
      break;
    default:
      // None
      break;
  }
  last_mark_sensor_left = is_mark_sensor_left();
  last_mark_sensor_right = is_mark_sensor_right();
}