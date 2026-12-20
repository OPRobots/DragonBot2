/*
 * Host test determinista de odometry_set_pose() (D21).
 *
 * Compila `src/odometry.c` real con `-Dstatic=` para inspeccionar el estado
 * interno (X/P y filtros). Comprueba:
 *  - odometry_set_pose() fija solo X/Y/THETA (pose exacta);
 *  - bias, covarianza P, velocidades, dt y filtros internos quedan intactos;
 *  - odometry_reset() generico conserva su comportamiento (pose/velocidades a
 *    cero, bias y P_BG preservados, covarianza/config filtros reseteados);
 *  - secuencia D21 reset() + set_pose(-47,0,0) deja la pose en -47/0/0.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "constants.h"
#include "odometry.h"

extern float X[];
extern float P[6][6];
extern volatile float last_dt;
extern volatile float encoder_omega;
extern volatile float encoder_v;
extern volatile bool slip;
extern volatile bool slip_fast;
extern float slip_fast_residual;
extern uint16_t slip_fast_enter_cycles;
extern uint16_t slip_fast_release_cycles;
extern uint16_t stationary_cycles;
extern float slip_gyro_accum;
extern float slip_encoder_accum;
extern uint16_t slip_window_cycles;
extern uint32_t last_cycles;
extern bool dt_initialized;

static int failures = 0;
static int cases = 0;

static void check(const char *name, bool ok, const char *detail) {
  cases++;
  printf("check %s: %s (%s)\n", name, ok ? "PASS" : "FAIL", detail);
  if (!ok) {
    failures++;
  }
}

float get_micrometers_per_tick(void) { return 69.490f; }
float get_wheels_separation(void) { return 125.640f; }
void config_set_micrometers_per_tick(float value) { (void)value; }
void config_set_wheels_separation(float value) { (void)value; }
bool is_log_debug_enabled(void) { return false; }
int32_t get_log_distance_mm(void) { return 5; }
int32_t get_encoder_left_diff_ticks(void) { return 0; }
int32_t get_encoder_right_diff_ticks(void) { return 0; }
bool lsm6dsr_gyro_sample_ready(void) { return false; }
float lsm6dsr_get_gyro_z_radps(void) { return 0.0f; }
uint32_t read_cycle_counter(void) { return 0u; }

static bool near(float a, float b) { return fabsf(a - b) <= 1e-6f; }

static bool p_equal(const float ref[6][6]) {
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      if (!near(P[i][j], ref[i][j])) {
        return false;
      }
    }
  }
  return true;
}

static void snapshot_p(float out[6][6]) {
  memcpy(out, P, sizeof(float) * 36u);
}

static void seed_state(void) {
  X[0] = 12.5f;
  X[1] = -3.25f;
  X[2] = 0.4f;
  X[3] = 111.0f;
  X[4] = 0.25f;
  X[5] = 0.0123f;
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      P[i][j] = 0.0001f * (float)(i * 6 + j + 1);
    }
  }
  P[2][2] = 0.0042f;
  P[5][5] = 0.00037f;
  last_dt = 0.002f;
  encoder_omega = 1.5f;
  encoder_v = 222.0f;
  slip = true;
  slip_fast = true;
  slip_fast_residual = 0.123f;
  slip_fast_enter_cycles = 4u;
  slip_fast_release_cycles = 5u;
  stationary_cycles = 7u;
  slip_gyro_accum = 0.05f;
  slip_encoder_accum = -0.02f;
  slip_window_cycles = 3u;
  last_cycles = 999u;
  dt_initialized = true;
}

static void seed_reset_state(void) {
  X[0] = 12.5f;
  X[1] = -3.25f;
  X[2] = 0.4f;
  X[3] = 111.0f;
  X[4] = 0.25f;
  X[5] = 0.021f;
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      P[i][j] = 0.0002f * (float)(i * 6 + j + 1);
    }
  }
  P[5][5] = 0.00037f;
  last_dt = 0.002f;
  encoder_omega = 1.5f;
  encoder_v = 222.0f;
  slip = true;
  slip_fast = true;
  slip_fast_residual = 0.123f;
  slip_fast_enter_cycles = 4u;
  slip_fast_release_cycles = 5u;
  stationary_cycles = 7u;
  slip_gyro_accum = 0.05f;
  slip_encoder_accum = -0.02f;
  slip_window_cycles = 3u;
  last_cycles = 999u;
  dt_initialized = true;
}

int main(void) {
  odometry_init();

  /* 1) odometry_set_pose: solo fija X/Y/THETA; resto intacto. */
  seed_state();
  float p_ref[6][6];
  snapshot_p(p_ref);
  float X_ref[6];
  memcpy(X_ref, X, sizeof(X_ref));
  float residual_ref = slip_fast_residual;
  float accum_g_ref = slip_gyro_accum;
  float accum_e_ref = slip_encoder_accum;

  odometry_set_pose(-47.0f, 0.0f, 0.0f);
  check(
      "set_pose.exact",
      near(odometry_get_x(), -47.0f) && near(odometry_get_y(), 0.0f) &&
          near(odometry_get_theta_rad(), 0.0f),
      "pose -47,0,0");
  check(
      "set_pose.velocity_bias_intact",
      near(X[3], X_ref[3]) && near(X[4], X_ref[4]) && near(X[5], X_ref[5]) &&
          near(odometry_get_gyro_bias(), X_ref[5]),
      "v/w/bias conservados");
  check("set_pose.covariance_intact", p_equal(p_ref), "P 6x6 identica");
  check(
      "set_pose.filters_intact",
      slip == true && slip_fast == true &&
          near(slip_fast_residual, residual_ref) &&
          slip_fast_enter_cycles == 4u && slip_fast_release_cycles == 5u &&
          stationary_cycles == 7u && near(slip_gyro_accum, accum_g_ref) &&
          near(slip_encoder_accum, accum_e_ref) && slip_window_cycles == 3u &&
          near(last_dt, 0.002f) && last_cycles == 999u && dt_initialized == true &&
          near(encoder_omega, 1.5f) && near(encoder_v, 222.0f),
      "filtros/encoder/dt conservados");

  odometry_set_pose(12.5f, -8.25f, 0.75f);
  check(
      "set_pose.exact_custom",
      near(odometry_get_x(), 12.5f) && near(odometry_get_y(), -8.25f) &&
          near(odometry_get_theta_rad(), 0.75f),
      "pose 12.5,-8.25,0.75");
  check("set_pose.covariance_intact_2", p_equal(p_ref), "P 6x6 identica");

  /* 2) odometry_reset() generico intacto. */
  seed_reset_state();
  float bias_seed = X[5];
  float bias_var_seed = P[5][5];
  odometry_reset();
  check(
      "reset.pose_zero",
      near(odometry_get_x(), 0.0f) && near(odometry_get_y(), 0.0f) &&
          near(odometry_get_theta_rad(), 0.0f) && near(X[3], 0.0f) &&
          near(X[4], 0.0f),
      "x,y,theta,v,w a cero");
  check(
      "reset.bias_preserved",
      near(X[5], bias_seed) && near(odometry_get_gyro_bias(), bias_seed),
      "bias conservado");
  bool cov_ok = near(P[0][0], 1.0f) && near(P[1][1], 1.0f) &&
                near(P[2][2], 1e-4f) && near(P[3][3], 100.0f) &&
                near(P[4][4], 0.01f) && near(P[5][5], bias_var_seed);
  for (int i = 0; i < 6 && cov_ok; i++) {
    for (int j = 0; j < 6; j++) {
      if (i == j) {
        continue;
      }
      if (!near(P[i][j], 0.0f)) {
        cov_ok = false;
        break;
      }
    }
  }
  check("reset.covariance", cov_ok, "P0 diag + P_BG preservada, offdiag=0");
  check(
      "reset.filters",
      encoder_omega == 0.0f && slip == false && slip_fast == false &&
          near(slip_fast_residual, 0.0f) && slip_fast_enter_cycles == 0u &&
          slip_fast_release_cycles == 0u && stationary_cycles == 0u &&
          near(slip_gyro_accum, 0.0f) && near(slip_encoder_accum, 0.0f) &&
          slip_window_cycles == 0u && dt_initialized == false,
      "filtros reseteados");
  check(
      "reset.generic_does_not_apply_offset",
      near(odometry_get_x(), 0.0f),
      "reset sin set_pose deja x=0");
  odometry_set_pose(-47.0f, 0.0f, 0.0f);
  check(
      "reset_then_set_pose",
      near(odometry_get_x(), -47.0f) && near(odometry_get_y(), 0.0f) &&
          near(odometry_get_theta_rad(), 0.0f) && near(X[5], bias_seed) &&
          near(P[5][5], bias_var_seed) && near(P[0][0], 1.0f),
      "secuencia D21 reset+set_pose");

  if (failures) {
    printf("odometry_pose host tests (D21): FAIL (%d/%d)\n", cases - failures, cases);
    return 1;
  }
  printf("odometry_pose host tests (D21): %d/%d PASS\n", cases, cases);
  return 0;
}
