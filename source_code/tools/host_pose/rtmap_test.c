/*
 * Host test determinista de RTMAP (D21): la primera muestra en el marco de la
 * marca START llega con x=-47 mm y las siguientes son deltas relativos
 * normales (sin duplicar offset en robotracer_map.c).
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "robotracer_map.h"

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
void flash_unlock(void) {}
void flash_lock(void) {}
void flash_program_word(uint32_t address, uint32_t data) {
  (void)address;
  (void)data;
}
void flash_erase_sector(uint8_t sector, uint8_t program_size) {
  (void)sector;
  (void)program_size;
}

int main(void) {
  rt_map_begin();
  check("rtmap.begin_empty", rt_map_get_sample_count() == 0u, "0 muestras");

  bool ok0 = rt_map_add_sample(-47.0f, 0.0f, 0.0f, 0.0f);
  bool ok1 = rt_map_add_sample(-37.0f, 0.0f, 0.0f, 0.0f);
  bool ok2 = rt_map_add_sample(-27.0f, 1.0f, 0.01f, 0.0f);
  check("rtmap.add", ok0 && ok1 && ok2 && rt_map_get_sample_count() == 3u, "3 muestras");

  const rt_odometry_sample_t *samples = rt_map_get_samples();
  check(
      "rtmap.first_sample_neg47",
      samples[0].dx_c001mm == -4700 && samples[0].dy_c001mm == 0 &&
          samples[0].dtheta_e4rad == 0,
      "primera muestra dx=-4700 c001mm (x=-47 mm)");
  check(
      "rtmap.subsequent_relative",
      samples[1].dx_c001mm == 1000 && samples[1].dy_c001mm == 0 &&
          samples[2].dx_c001mm == 1000 && samples[2].dy_c001mm == 100 &&
          samples[2].dtheta_e4rad == 100,
      "siguientes deltas relativos normales (sin offset duplicado)");

  float x = 0.0f, y = 0.0f;
  for (uint32_t i = 0; i < rt_map_get_sample_count(); i++) {
    x += (float)samples[i].dx_c001mm * 0.01f;
    y += (float)samples[i].dy_c001mm * 0.01f;
  }
  check(
      "rtmap.accumulated_pose",
      fabsf(x - (-27.0f)) < 1e-3f && fabsf(y - 1.0f) < 1e-3f,
      "acumulado 0+(-47)+10+10=-27 mm, y=1 mm");

  if (failures) {
    printf("rtmap_offset host tests (D21): FAIL (%d/%d)\n", cases - failures, cases);
    return 1;
  }
  printf("rtmap_offset host tests (D21): %d/%d PASS\n", cases, cases);
  return 0;
}
