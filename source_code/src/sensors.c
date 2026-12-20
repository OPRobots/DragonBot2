#include "sensors.h"

#include "odometry.h"

// ADC de derecha a izquierda
static uint8_t adc1_channels[ADC1_CHANNEL_COUNT] = {ADC_CHANNEL10, ADC_CHANNEL11, ADC_CHANNEL12};
static volatile uint16_t adc1_raw[ADC1_CHANNEL_COUNT];

static uint8_t adc2_channels[ADC2_CHANNEL_COUNT] = {ADC_CHANNEL0, ADC_CHANNEL1, ADC_CHANNEL2, ADC_CHANNEL3, ADC_CHANNEL4, ADC_CHANNEL5, ADC_CHANNEL13};
static volatile uint16_t adc2_raw[ADC2_CHANNEL_COUNT];

static volatile uint16_t line_sensors_raw[LINE_SENSOR_COUNT];
static volatile uint16_t mux_index = 0;

static int16_t line_sensors_max[LINE_SENSOR_COUNT];
static int16_t line_sensors_min[LINE_SENSOR_COUNT];
static int16_t line_sensors_thr[LINE_SENSOR_COUNT];

static volatile int32_t line_position = 0;
static uint32_t line_last_position = 0;
static volatile uint32_t line_sensor_active_mask = 0;

static volatile uint16_t mark_sensors_raw[MARK_SENSOR_COUNT];

static int16_t mark_sensors_max[MARK_SENSOR_COUNT];
static int16_t mark_sensors_min[MARK_SENSOR_COUNT];
static int16_t mark_sensors_thr[MARK_SENSOR_COUNT];

static bool is_white_line = false;

static int8_t sensor_first_line_index = -1;
static int8_t sensor_last_line_index = -1;
static int8_t sensor_reference_index = -1;
static bool is_crossing_intersection = false;
static int32_t crossing_intersection_avg_mm = 0;

#define MARK_SENSOR_DEBOUNCE_CYCLES 2
#define MARK_SENSOR_HOLDOFF_MM 50

static volatile uint32_t mark_sensor_left_edges = 0;
static volatile uint32_t mark_sensor_right_edges = 0;
static volatile bool mark_sensor_left = false;
static volatile bool mark_sensor_right = false;
static volatile uint8_t mark_sensor_left_debounce = 0;
static volatile uint8_t mark_sensor_right_debounce = 0;
static volatile int32_t last_mark_sensor_left_mm = -MARK_SENSOR_HOLDOFF_MM;
static volatile int32_t last_mark_sensor_right_mm = -MARK_SENSOR_HOLDOFF_MM;

uint8_t *get_adc1_channels(void) {
  return adc1_channels;
}

uint8_t get_adc1_channel_count(void) {
  return ADC1_CHANNEL_COUNT;
}

volatile uint16_t *get_adc1_raw(void) {
  return adc1_raw;
}

uint8_t *get_adc2_channels(void) {
  return adc2_channels;
}

uint8_t get_adc2_channel_count(void) {
  return ADC2_CHANNEL_COUNT;
}

volatile uint16_t *get_adc2_raw(void) {
  return adc2_raw;
}

void check_line_color(void) {
  uint8_t sensors_on_black_count = 0;
  for (uint8_t sensor = 0; sensor <= get_line_sensor_count(); sensor++) {
    if (get_line_sensor_raw(sensor) >= LINE_SENSOR_MAX_VALUE / 2) {
      sensors_on_black_count++;
    }
  }

  if (!(sensors_on_black_count == 0 || sensors_on_black_count == get_line_sensor_count())) {
    is_white_line = sensors_on_black_count >= get_line_sensor_count() / 2;
  }
}

uint8_t get_line_sensor_count(void) {
  return LINE_SENSOR_COUNT;
}

uint16_t get_line_sensor_raw(uint8_t index) {
  if (index < LINE_SENSOR_COUNT) {
    return line_sensors_raw[index];
  } else {
    return 0;
  }
}

uint16_t get_line_sensor_calibrated(uint8_t index) {
  if (index < LINE_SENSOR_COUNT) {
    uint16_t sensor_value = get_line_sensor_raw(index);

    switch (menu_run_get_sensors_mode()) {
      case SENSORS_ANALOG:
        if (sensor_value < (line_sensors_min[index] + (line_sensors_max[index] - line_sensors_min[index]) * SENSORS_ANALOG_MIN_PERCENT)) {
          sensor_value = LINE_SENSOR_MIN_VALUE;
        } else if (sensor_value > (line_sensors_min[index] + (line_sensors_max[index] - line_sensors_min[index]) * SENSORS_ANALOG_MAX_PERCENT)) {
          sensor_value = LINE_SENSOR_MAX_VALUE;
        }
        break;
      case SENSORS_DIGITAL:
      default:
        if (sensor_value >= line_sensors_thr[index]) {
          sensor_value = LINE_SENSOR_MAX_VALUE;
        } else {
          sensor_value = LINE_SENSOR_MIN_VALUE;
        }
        break;
    }

    if (is_white_line) {
      return LINE_SENSOR_MAX_VALUE - sensor_value;
    } else {
      return sensor_value;
    }
  } else {
    return 0;
  }
}

int32_t get_line_sensor_position(void) {
  return line_position;
}

uint32_t get_line_sensor_active_mask(void) {
  return line_sensor_active_mask;
}

bool is_line_crossing(void) {
  return is_crossing_intersection;
}

uint8_t get_mark_sensor_count(void) {
  return MARK_SENSOR_COUNT;
}

uint16_t get_mark_sensor_raw(uint8_t index) {
  if (index < MARK_SENSOR_COUNT) {
    return mark_sensors_raw[index];
  } else {
    return 0;
  }
}

int16_t get_mark_sensor_thr(uint8_t index) {
  if (index < MARK_SENSOR_COUNT) {
    return mark_sensors_thr[index];
  } else {
    return 0;
  }
}

uint16_t get_mark_sensor_calibrated(uint8_t index) {
  if (index < MARK_SENSOR_COUNT) {
    uint16_t sensor_value = get_mark_sensor_raw(index);

    switch (menu_run_get_sensors_mode()) {
      case SENSORS_ANALOG:
        if (sensor_value < (mark_sensors_min[index] + (mark_sensors_max[index] - mark_sensors_min[index]) * SENSORS_ANALOG_MIN_PERCENT)) {
          sensor_value = LINE_SENSOR_MIN_VALUE;
        } else if (sensor_value > (mark_sensors_min[index] + (mark_sensors_max[index] - mark_sensors_min[index]) * SENSORS_ANALOG_MAX_PERCENT)) {
          sensor_value = LINE_SENSOR_MAX_VALUE;
        }
        break;
      case SENSORS_DIGITAL:
      default:
        if (sensor_value >= mark_sensors_thr[index]) {
          sensor_value = LINE_SENSOR_MAX_VALUE;
        } else {
          sensor_value = LINE_SENSOR_MIN_VALUE;
        }
        break;
    }

    if (is_white_line) {
      return LINE_SENSOR_MAX_VALUE - sensor_value;
    } else {
      return sensor_value;
    }

  } else {
    return 0;
  }
}

void sensors_calibration(bool force) {
  bool use_eeprom_calibration = true;
  if (!force) {
    while (!get_menu_mode_btn()) {
      if (get_menu_select_btn()) {
        use_eeprom_calibration = !use_eeprom_calibration;
        set_status_led(use_eeprom_calibration);
        while (get_menu_select_btn()) {
        }
      }
      set_status_led(use_eeprom_calibration);
    }
    while (get_menu_mode_btn()) {
    }
  }

  if (use_eeprom_calibration && !force) {
    set_status_led(true);
    bool line_sensors_min_checked[get_line_sensor_count()];
    bool line_sensors_max_checked[get_line_sensor_count()];
    for (uint8_t sensor = 0; sensor < get_line_sensor_count(); sensor++) {
      line_sensors_min_checked[sensor] = false;
      line_sensors_max_checked[sensor] = false;
    }

    bool mark_sensors_min_checked[get_mark_sensor_count()];
    bool mark_sensors_max_checked[get_mark_sensor_count()];
    for (uint8_t sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
      mark_sensors_min_checked[sensor] = false;
      mark_sensors_max_checked[sensor] = false;
    }

    uint32_t sensors_checked_last_ms = 0;
    uint8_t line_sensors_checked_count = 0;
    uint8_t mark_sensors_checked_count = 0;

    uint32_t ms_inicio = get_clock_ticks();
    while (ms_inicio + LINE_CALIBRATION_MS >= get_clock_ticks()) {
      if (get_clock_ticks() - sensors_checked_last_ms < 50) {
        continue;
      }
      for (uint8_t sensor = 0; sensor < get_line_sensor_count(); sensor++) {
        if (abs(get_line_sensor_raw(sensor) - line_sensors_min[sensor]) < 250) {
          line_sensors_min_checked[sensor] = true;
        }
        if (abs(get_line_sensor_raw(sensor) - line_sensors_max[sensor]) < 250 && line_sensors_min_checked[sensor]) {
          line_sensors_max_checked[sensor] = true;
        }
      }
      line_sensors_checked_count = 0;
      for (uint8_t sensor = 0; sensor < get_line_sensor_count(); sensor++) {
        if (line_sensors_min_checked[sensor] && line_sensors_max_checked[sensor]) {
          line_sensors_checked_count++;
        }
      }

      for (uint8_t sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
        if (abs(get_mark_sensor_raw(sensor) - mark_sensors_min[sensor]) < 250) {
          mark_sensors_min_checked[sensor] = true;
        }
        if (abs(get_mark_sensor_raw(sensor) - mark_sensors_max[sensor]) < 250 && mark_sensors_min_checked[sensor]) {
          mark_sensors_max_checked[sensor] = true;
        }
      }

      if (line_sensors_checked_count == 0) {
        set_RGB_color(125, 0, 0);
      } else if (line_sensors_checked_count < get_line_sensor_count()) {
        set_RGB_color(125, 125, 0);
      } else {
        set_RGB_color(0, 125, 0);
      }

      mark_sensors_checked_count = 0;
      for (uint8_t sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
        bool sensor_ok = mark_sensors_min_checked[sensor] && mark_sensors_max_checked[sensor];
        if (sensor_ok) {
          mark_sensors_checked_count++;
        }
        switch (sensor) {
          case 0:
            set_info_led(INFO_LED_4, sensor_ok);
            break;
          case 1:
            set_info_led(INFO_LED_5, sensor_ok);
            break;
          case 2:
            set_info_led(INFO_LED_D, sensor_ok);
            break;
          case 3:
            set_info_led(INFO_LED_E, sensor_ok);
            break;
        }
      }

      if (line_sensors_checked_count == get_line_sensor_count() && mark_sensors_checked_count == get_mark_sensor_count()) {
        break;
      }
      if (get_menu_mode_btn()) {
        break;
      }
      sensors_checked_last_ms = get_clock_ticks();
    }

    if (line_sensors_checked_count == get_line_sensor_count() && mark_sensors_checked_count == get_mark_sensor_count()) {
      set_RGB_color(0, 125, 0);
      set_info_led(INFO_LED_4, true);
      set_info_led(INFO_LED_5, true);
      set_info_led(INFO_LED_D, true);
      set_info_led(INFO_LED_E, true);
      delay(500);
      set_RGB_color(0, 0, 0);
      clear_info_leds();
    } else {
      while (!get_menu_mode_btn()) {
      }
    }

  } else {
    set_status_led(false);
    delay(1000);

    for (uint8_t sensor = 0; sensor < LINE_SENSOR_COUNT; sensor++) {
      line_sensors_max[sensor] = LINE_SENSOR_MIN_VALUE;
      line_sensors_min[sensor] = LINE_SENSOR_MAX_VALUE;
      line_sensors_thr[sensor] = LINE_SENSOR_MIN_VALUE;
    }
    for (uint8_t sensor = 0; sensor < MARK_SENSOR_COUNT; sensor++) {
      mark_sensors_max[sensor] = LINE_SENSOR_MIN_VALUE;
      mark_sensors_min[sensor] = LINE_SENSOR_MAX_VALUE;
      mark_sensors_thr[sensor] = LINE_SENSOR_MIN_VALUE;
    }

    uint32_t ms_inicio = get_clock_ticks();
    while (ms_inicio + LINE_CALIBRATION_MS >= get_clock_ticks()) {
      for (int sensor = 0; sensor < get_line_sensor_count(); sensor++) {
        if (line_sensors_raw[sensor] < line_sensors_min[sensor]) {
          line_sensors_min[sensor] = line_sensors_raw[sensor];
        }
        if (line_sensors_raw[sensor] > line_sensors_max[sensor]) {
          line_sensors_max[sensor] = line_sensors_raw[sensor];
        }
      }
      for (int sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
        if (mark_sensors_raw[sensor] < mark_sensors_min[sensor]) {
          mark_sensors_min[sensor] = mark_sensors_raw[sensor];
        }
        if (mark_sensors_raw[sensor] > mark_sensors_max[sensor]) {
          mark_sensors_max[sensor] = mark_sensors_raw[sensor];
        }
      }

      set_RGB_rainbow();
    }

    bool line_calibration_ok = true;
    for (int sensor = 0; sensor < get_line_sensor_count(); sensor++) {
      if (abs(line_sensors_max[sensor] - line_sensors_min[sensor]) < 1000) {
        line_calibration_ok = false;
      }
      line_sensors_thr[sensor] = line_sensors_min[sensor] + ((line_sensors_max[sensor] - line_sensors_min[sensor]) * 2 / 3);
    }
    bool mark_calibration_ok = true;
    for (int sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
      bool sensor_ok = true;
      if (abs(mark_sensors_max[sensor] - mark_sensors_min[sensor]) < 1000) {
        sensor_ok = false;
        mark_calibration_ok = false;
      }
      mark_sensors_thr[sensor] = mark_sensors_min[sensor] + ((mark_sensors_max[sensor] - mark_sensors_min[sensor]) / 2);

      switch (sensor) {
        case 0:
          set_info_led(INFO_LED_5, sensor_ok);
          break;
        case 1:
          set_info_led(INFO_LED_4, sensor_ok);
          break;
        case 2:
          set_info_led(INFO_LED_E, sensor_ok);
          break;
        case 3:
          set_info_led(INFO_LED_D, sensor_ok);
          break;
      }
    }

    eeprom_set_data(DATA_INDEX_LINE_SENSORS_MAX, line_sensors_max, LINE_SENSORS_DATA_LENGTH);
    eeprom_set_data(DATA_INDEX_LINE_SENSORS_MIM, line_sensors_min, LINE_SENSORS_DATA_LENGTH);
    eeprom_set_data(DATA_INDEX_LINE_SENSORS_THR, line_sensors_thr, LINE_SENSORS_DATA_LENGTH);

    eeprom_set_data(DATA_INDEX_MARK_SENSORS_MAX, mark_sensors_max, MARK_SENSORS_DATA_LENGTH);
    eeprom_set_data(DATA_INDEX_MARK_SENSORS_MIM, mark_sensors_min, MARK_SENSORS_DATA_LENGTH);
    eeprom_set_data(DATA_INDEX_MARK_SENSORS_THR, mark_sensors_thr, MARK_SENSORS_DATA_LENGTH);

    if (line_calibration_ok && mark_calibration_ok) {
      set_RGB_color(0, 100, 0);
      delay(500);
      set_RGB_color(0, 0, 0);
      clear_info_leds();
    } else {
      if (!line_calibration_ok) {
        set_RGB_color(100, 0, 0);
      } else {
        set_RGB_color(100, 100, 0);
      }
      while (!get_menu_mode_btn()) {
        // waiting
      }
    }
  }
  set_RGB_color(0, 0, 0);
  sensors_print_calibration();
  delay(250);
  reset_encoders();
}

void sensors_load_eeprom(void) {
  int16_t *eeprom_data = eeprom_get_data();
  for (uint16_t i = DATA_INDEX_LINE_SENSORS_MAX; i < DATA_INDEX_LINE_SENSORS_MAX + LINE_SENSOR_COUNT; i++) {
    line_sensors_max[i - DATA_INDEX_LINE_SENSORS_MAX] = eeprom_data[i];
  }
  for (uint16_t i = DATA_INDEX_LINE_SENSORS_MIM; i < DATA_INDEX_LINE_SENSORS_MIM + LINE_SENSOR_COUNT; i++) {
    line_sensors_min[i - DATA_INDEX_LINE_SENSORS_MIM] = eeprom_data[i];
  }
  for (uint16_t i = DATA_INDEX_LINE_SENSORS_THR; i < DATA_INDEX_LINE_SENSORS_THR + LINE_SENSOR_COUNT; i++) {
    line_sensors_thr[i - DATA_INDEX_LINE_SENSORS_THR] = eeprom_data[i];
  }
  for (uint16_t i = DATA_INDEX_MARK_SENSORS_MAX; i < DATA_INDEX_MARK_SENSORS_MAX + MARK_SENSOR_COUNT; i++) {
    mark_sensors_max[i - DATA_INDEX_MARK_SENSORS_MAX] = eeprom_data[i];
  }
  for (uint16_t i = DATA_INDEX_MARK_SENSORS_MIM; i < DATA_INDEX_MARK_SENSORS_MIM + MARK_SENSOR_COUNT; i++) {
    mark_sensors_min[i - DATA_INDEX_MARK_SENSORS_MIM] = eeprom_data[i];
  }
  for (uint16_t i = DATA_INDEX_MARK_SENSORS_THR; i < DATA_INDEX_MARK_SENSORS_THR + MARK_SENSOR_COUNT; i++) {
    mark_sensors_thr[i - DATA_INDEX_MARK_SENSORS_THR] = eeprom_data[i];
  }
  sensors_print_calibration();
}

void sensors_print_calibration(void) {
  for (int sensor = 0; sensor < get_line_sensor_count(); sensor++) {
    printf("Sensor %2d: %4d <> %4d <> %4d\n", sensor + 1, line_sensors_min[sensor], line_sensors_thr[sensor], line_sensors_max[sensor]);
  }
  printf("\n");
  for (int sensor = 0; sensor < get_mark_sensor_count(); sensor++) {
    printf("Mark %2d: %4d <> %4d <> %4d\n", sensor + 1, mark_sensors_min[sensor], mark_sensors_thr[sensor], mark_sensors_max[sensor]);
  }
}

void line_sensors_update_mux_readings(void) {
  // mux_index = 7;
  line_sensors_raw[(MUX_CHANNEL_COUNT) + mux_index] = adc1_raw[1];
  line_sensors_raw[mux_index] = adc1_raw[2];
  line_sensors_raw[2 * (MUX_CHANNEL_COUNT) + mux_index] = adc1_raw[0];

  mux_index = (mux_index + 1) % MUX_CHANNEL_COUNT;
  int c = GPIO13;
  int b = GPIO14;
  int a = GPIO15;
  switch (mux_index) {
    case 0: // 000
      gpio_clear(GPIOC, a | b | c);
      break;
    case 1: // 001
      gpio_set(GPIOC, a);
      gpio_clear(GPIOC, c | b);
      break;
    case 2: // 010
      gpio_set(GPIOC, b);
      gpio_clear(GPIOC, c | a);
      break;
    case 3: // 011
      gpio_set(GPIOC, b | a);
      gpio_clear(GPIOC, c);
      break;
    case 4: // 100
      gpio_set(GPIOC, c);
      gpio_clear(GPIOC, b | a);
      break;
    case 5: // 101
      gpio_set(GPIOC, c | a);
      gpio_clear(GPIOC, b);
      break;
    case 6: // 110
      gpio_set(GPIOC, c | b);
      gpio_clear(GPIOC, a);
      break;
    case 7: // 111
      gpio_set(GPIOC, a | b | c);
      break;
  }
  delay_us(3);
}

void line_sensors_update_position(void) {
  /* F2-A: la decisión de índice tras cruce usa la tasa corregida por bias del
   * EKF (el signo del giro crudo con +0.095 rad/s en B1 sesgaba a la derecha). */
  const float gyro_rate = odometry_get_gyro_rate_corrected();
  line_sensor_active_mask = 0;
  uint8_t sensors_unfiltered_line_count = 0;
  uint8_t sensor_middle_unfiltered_first_index = 0;
  // Excluye 4 extremos por lado: la cinta de marca no debe contar como cruce.
  for (uint8_t sensor = 4; sensor < get_line_sensor_count() - 4; sensor++) {
    if (get_line_sensor_calibrated(sensor) >= line_sensors_thr[sensor]) {
      sensors_unfiltered_line_count++;
      line_sensor_active_mask |= (1u << sensor);

      if (gyro_rate > 0.0f) {
        // Right Turn
        if (sensor >= (get_line_sensor_count() / 2)) {
          if (abs(sensor - ((get_line_sensor_count() / 2))) < abs(sensor_middle_unfiltered_first_index - ((get_line_sensor_count() / 2)))) {
            sensor_middle_unfiltered_first_index = sensor;
          }
        }
      } else if (gyro_rate < 0.0f) {
        // Left Turn
        if (sensor <= (get_line_sensor_count() / 2) - 1) {
          if (abs(sensor - ((get_line_sensor_count() / 2) - 1)) < abs(sensor_middle_unfiltered_first_index - ((get_line_sensor_count() / 2) - 1))) {
            sensor_middle_unfiltered_first_index = sensor;
          }
        }
      } else {
        // Straight
        if (abs(sensor - ((get_line_sensor_count() / 2) - 1)) < abs(sensor_middle_unfiltered_first_index - ((get_line_sensor_count() / 2) - 1))) {
          sensor_middle_unfiltered_first_index = sensor;
        }
      }
    }
  }

  sensor_reference_index = round(map(line_position, -1000, 1000, -1, get_line_sensor_count()));

  if (is_race_started()) {
    if (sensors_unfiltered_line_count >= 8 && sensors_unfiltered_line_count < get_line_sensor_count() / 2) {
      if (!is_crossing_intersection) {
        crossing_intersection_avg_mm = get_encoder_avg_millimeters() + 20;
      }
      is_crossing_intersection = true;
      line_last_position = get_clock_ticks();
      set_RGB_color(100, 100, 100);
      return;
    } else if (is_crossing_intersection) {
      is_crossing_intersection = false;
      sensor_reference_index = sensor_middle_unfiltered_first_index - 1;
      set_RGB_color(0, 0, 0);
    }
  } else {
    is_crossing_intersection = false;
    crossing_intersection_avg_mm = 0;
  }

  sensor_first_line_index = sensor_reference_index - 4;
  sensor_last_line_index = sensor_reference_index + 2;
  if (sensor_first_line_index < 0) {
    sensor_first_line_index = 0;
    sensor_last_line_index = 5;
  } else if (sensor_last_line_index >= get_line_sensor_count()) {
    sensor_first_line_index = get_line_sensor_count() - 6;
    sensor_last_line_index = get_line_sensor_count() - 1;
  }

  // printf("pos: %ld unf_ref: %d, ref: %d first: %d last: %d\n", line_position, sensor_middle_unfiltered_first_index - 1, sensor_reference_index, sensor_first_line_index, sensor_last_line_index);

  uint32_t sum_wheigted_sensor_values = 0;
  uint32_t sum_sensor_values = 0;
  uint8_t sensors_line_count = 0;
  for (uint8_t sensor = 0; sensor < get_line_sensor_count(); sensor++) {
    uint16_t sensor_value = get_line_sensor_calibrated(sensor);

    if (menu_run_get_filter_mode() == FILTER_BIGGER) {
      if (sensor < sensor_first_line_index || sensor > sensor_last_line_index) {
        sensor_value = LINE_SENSOR_MIN_VALUE;
      }
    }

    if (sensor_value >= line_sensors_thr[sensor]) {
      sensors_line_count++;
    }
    sum_wheigted_sensor_values += (sensor + 1) * sensor_value * 1000;
    sum_sensor_values += sensor_value;
  }

  if (sensors_line_count > 0 && sensors_unfiltered_line_count < get_line_sensor_count() / 2) {
    line_last_position = get_clock_ticks();
  } else if (is_race_started()) {
    if (get_clock_ticks() > (line_last_position + get_offtrack_time())) {
      emergency_stop();
    }
    if (abs(line_position) < 800) {
      return;
    }
  }

  int32_t max_position = ((1000 * (get_line_sensor_count() + 1)) / 2);

  int32_t position;
  if (sensors_line_count > 0) {
    position = (sum_wheigted_sensor_values / sum_sensor_values) - max_position;
  } else {
    position = (line_position >= 0) ? max_position : -max_position;
  }
  line_position = map(position, -max_position, max_position, -1000, 1000);
}

void line_sensors_reset_position(void) {
  line_position = 0;
  line_last_position = 0;
}

void mark_sensors_update_readings(uint8_t index, uint16_t value) {
  mark_sensors_raw[index] = value;
}

void mark_sensors_reset_status(void) {
  mark_sensor_left_edges = 0;
  mark_sensor_right_edges = 0;
  mark_sensor_left = false;
  mark_sensor_right = false;
  mark_sensor_left_debounce = 0;
  mark_sensor_right_debounce = 0;
  last_mark_sensor_left_mm = -MARK_SENSOR_HOLDOFF_MM;
  last_mark_sensor_right_mm = -MARK_SENSOR_HOLDOFF_MM;
}

uint32_t get_mark_sensor_left_edges(void) {
  return mark_sensor_left_edges;
}

uint32_t get_mark_sensor_right_edges(void) {
  return mark_sensor_right_edges;
}

void mark_sensors_update_status(void) {
  if (get_encoder_avg_millimeters() >= crossing_intersection_avg_mm && get_encoder_avg_millimeters() - crossing_intersection_avg_mm < 125 && crossing_intersection_avg_mm != 0) {
    mark_sensor_left = false;
    mark_sensor_right = false;
    mark_sensor_left_debounce = 0;
    mark_sensor_right_debounce = 0;
    return;
  }

  int32_t now_mm = get_encoder_avg_millimeters();

  bool current_mark_left = get_mark_sensor_calibrated(0) >= mark_sensors_thr[0] || get_mark_sensor_calibrated(1) >= mark_sensors_thr[1];
  if (current_mark_left) {
    if (mark_sensor_left_debounce < MARK_SENSOR_DEBOUNCE_CYCLES) {
      mark_sensor_left_debounce++;
    }
  } else {
    mark_sensor_left_debounce = 0;
  }
  bool stable_left = mark_sensor_left_debounce >= MARK_SENSOR_DEBOUNCE_CYCLES;
  if (stable_left && !mark_sensor_left && (now_mm - last_mark_sensor_left_mm) >= MARK_SENSOR_HOLDOFF_MM) {
    mark_sensor_left_edges++;
    last_mark_sensor_left_mm = now_mm;
  }
  mark_sensor_left = stable_left;

  bool current_mark_right = get_mark_sensor_calibrated(2) >= mark_sensors_thr[2] || get_mark_sensor_calibrated(3) >= mark_sensors_thr[3];
  if (current_mark_right) {
    if (mark_sensor_right_debounce < MARK_SENSOR_DEBOUNCE_CYCLES) {
      mark_sensor_right_debounce++;
    }
  } else {
    mark_sensor_right_debounce = 0;
  }
  bool stable_right = mark_sensor_right_debounce >= MARK_SENSOR_DEBOUNCE_CYCLES;
  if (stable_right && !mark_sensor_right && (now_mm - last_mark_sensor_right_mm) >= MARK_SENSOR_HOLDOFF_MM) {
    mark_sensor_right_edges++;
    last_mark_sensor_right_mm = now_mm;
  }
  mark_sensor_right = stable_right;
}

bool is_mark_sensor_left(void) {
  return mark_sensor_left;
}
bool is_mark_sensor_right(void) {
  return mark_sensor_right;
}