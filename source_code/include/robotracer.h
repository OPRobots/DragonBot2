#ifndef ROBOTRACER_H
#define ROBOTRACER_H

#include <stdint.h>

#include "odometry.h"
#include "robotracer_map.h"
#include "setup.h"

enum robotracer_phase {
  RT_IDLE,
  RT_STARTING,
  RT_STARTED,
  RT_EXPLORE,
  RT_ENDING,
  RT_ENDED,
};

void robotracer_start(void);
void robotracer_loop(void);
void robotracer_log_mark_sample(void);
void robotracer_print_lap_metadata(void);
enum robotracer_phase robotracer_get_phase(void);

#endif