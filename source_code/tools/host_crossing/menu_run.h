#ifndef HOST_CROSSING_MENU_RUN_H
#define HOST_CROSSING_MENU_RUN_H

enum filter_mode {
  FILTER_NONE = 0,
  FILTER_BIGGER = 1,
};

enum sensors_mode {
  SENSORS_ANALOG = 0,
  SENSORS_DIGITAL = 1,
};

enum filter_mode menu_run_get_filter_mode(void);
enum sensors_mode menu_run_get_sensors_mode(void);

#endif
