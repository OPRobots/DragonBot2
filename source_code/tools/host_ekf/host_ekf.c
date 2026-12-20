/*
 * Host harness del replay offline del EKF real (F0/H4).
 *
 * Compila con el `src/odometry.c` real (con `-Dstatic=` solo para poder
 * sembrar el bias inicial en X[S_BG] sin tocar el firmware). Protocolo por
 * stdin:
 *   C <micrometers_per_tick> <wheels_separation_mm> <initial_gyro_bias>
 *   S <dt_s> <left_ticks> <right_ticks> <gyro_radps> <gyro_ready>
 * Salida CSV por stdout: una fila por llamada a odometry_update().
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "constants.h"
#include "odometry.h"

/* `X` y `P` son static en odometry.c; el build host usa -Dstatic= para exponerlas. */
extern float X[];
extern float P[6][6];

static float host_micrometers_per_tick = 69.490f;
static float host_wheels_separation = 125.640f;
static int32_t host_left_diff_ticks = 0;
static int32_t host_right_diff_ticks = 0;
static float host_gyro_radps = 0.0f;
static bool host_gyro_ready = false;
static uint32_t host_cycles = 0;

float get_micrometers_per_tick(void) { return host_micrometers_per_tick; }
float get_wheels_separation(void) { return host_wheels_separation; }
void config_set_micrometers_per_tick(float value) {
  if (value > 1.0f && value < 1000.0f) host_micrometers_per_tick = value;
}
void config_set_wheels_separation(float value) {
  if (value > 1.0f && value < 10000.0f) host_wheels_separation = value;
}
bool is_log_debug_enabled(void) { return true; }
int32_t get_log_distance_mm(void) { return 5; }

int32_t get_encoder_left_diff_ticks(void) { return host_left_diff_ticks; }
int32_t get_encoder_right_diff_ticks(void) { return host_right_diff_ticks; }

bool lsm6dsr_gyro_sample_ready(void) {
  if (host_gyro_ready) {
    host_gyro_ready = false;
    return true;
  }
  return false;
}
float lsm6dsr_get_gyro_z_radps(void) { return host_gyro_radps; }
uint32_t read_cycle_counter(void) { return host_cycles; }

int main(void) {
  char line[512];
  if (fgets(line, sizeof(line), stdin) == NULL) {
    return 2;
  }
  double um_per_tick = 0.0, separation = 0.0, bias = 0.0;
  if (sscanf(line, "C %lf %lf %lf", &um_per_tick, &separation, &bias) != 3) {
    fprintf(stderr, "host_ekf: falta linea de configuracion C\n");
    return 2;
  }
  host_micrometers_per_tick = (float)um_per_tick;
  host_wheels_separation = (float)separation;

  odometry_init();
  X[5] = (float)bias; /* S_BG en src/odometry.c */
  odometry_reset();
  /*
   * F2-A/D9: el firmware conserva P[S_BG][S_BG] de antes del reset de START
   * (tras el reposo/ZUPT previo queda ~2e-7, no P0_BG=1e-4). Aunque
   * `ekf_update` congela K[S_BG] en gyro/encoders, S incluye P_BG; sembrar
   * 1e-4 sesga la ganancia del giro y el replay diverge. El log de entrada no
   * captura P_BG; se reproduce el estado preservado con varianza despreciable.
   */
  P[5][5] = 0.0f;

  printf("index,x_mm,y_mm,theta_deg,gyro_bias_rads,slip,slip_fast,dt_s,encoder_v,encoder_omega,linear_speed,angular_speed\n");
  int index = 0;
  while (fgets(line, sizeof(line), stdin) != NULL) {
    double dt_s = 0.0, left = 0.0, right = 0.0, gyro = 0.0;
    int ready = 0;
    if (sscanf(line, "S %lf %lf %lf %lf %d", &dt_s, &left, &right, &gyro, &ready) != 5) {
      continue;
    }
    if (index > 0) {
      double cycles = dt_s * (double)SYSCLK_FREQUENCY_HZ;
      if (cycles < 0.0) cycles = 0.0;
      host_cycles += (uint32_t)llround(cycles);
    }
    host_left_diff_ticks = (int32_t)llround(left);
    host_right_diff_ticks = (int32_t)llround(right);
    host_gyro_radps = (float)gyro;
    host_gyro_ready = ready != 0;
    odometry_update();
    int slip_fast_value = 0;
#ifdef HOST_HAS_SLIP_FAST
    slip_fast_value = odometry_get_slip_fast() ? 1 : 0;
#endif
    printf("%d,%.9g,%.9g,%.9g,%.9g,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g\n",
           index,
           (double)odometry_get_x(),
           (double)odometry_get_y(),
           (double)odometry_get_theta_deg(),
           (double)odometry_get_gyro_bias(),
           odometry_get_slip() ? 1 : 0,
           slip_fast_value,
           (double)odometry_get_dt(),
           (double)odometry_get_encoder_v(),
           (double)odometry_get_encoder_omega(),
           (double)odometry_get_linear_speed(),
           (double)odometry_get_angular_speed());
    index++;
  }
  return 0;
}
